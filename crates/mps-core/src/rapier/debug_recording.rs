//! Debug recording (Jolt-Viewer-style capture & replay) — FFI ring buffer of
//! per-frame body snapshots.
//!
//! Frame layout (little-endian, matches the export blob):
//! `MPSDR01` (8B) | body_count u32 | dt f64 | then per body:
//! packed handle u64 + 13 f64 (pos3 + quat4 + linvel3 + angvel3) — the same
//! 13-lane layout as `world_body_snapshot`.
//!
//! **v2 event section（可选，向后兼容）**：`debug_recording_capture_events`
//! 在 capture 之前收集本步的碰撞/接触力事件，帧尾追加一段
//! `event_count u32 | per event: kind u32 + handleA u64 + handleB u64`
//! （每事件 5 个 f64 槽，kind: 1=collision-start, 2=collision-stop,
//! 3=contact-force）。v1 解码器按 `magic` 槽低 32 位识别版本：v1 magic
//! `...3131`、v2 magic `...3231`（"MPSDR02"）——读到 v1 magic 的解码器
//! 停在 body 表尾，不会误读事件段；v2 解码器读到 v1 magic 时知道帧尾
//! 无事件段。两类旧/新查看器互不误读。

//! **v3 frame-scope section（可选，向后兼容）**：cosmos 侧从
//! [ADR-0050](../../../../docs/adr/0050-frame-scoped-bodies.md) /
//! [ADR-0051](../../../../docs/adr/0051-rotating-frame-dynamics.md) 起有了
//! 「参考系 + 帧内权威坐标 + 帧转动姿态」，这些状态不在刚体的 13 lane 里，
//! 而重演必须复现它们（否则「同一帧内坐标 + 不同帧姿态」会给出不同轨迹）。
//!
//! 本文件属于 `mps-core`，按 [BOUNDARY.md](../../../BOUNDARY.md) 的依赖方向
//! **不能**依赖 `mps-cosmos`。所以这里只提供**通用附加段**的容器与编解码
//! （不 import 任何 cosmos 类型），由宇宙侧按 [ADR-0053] 的布局把帧状态序列化
//! 成 `f64` 槽喂进来。
//!
//! ```text
//! scope_count  1 槽
//! 每 scope（12 槽，[ADR-0053] 起加了 parent）：
//!   scope_id+1   帧 id（0 保留给「无」）
//!   parent_id+1  父帧 id（0 = 根）
//!   origin_x/y/z 帧原点在根帧里的位置
//!   quat_i/j/k/w 帧相对父帧的姿态（静止帧写 0,0,0,1）
//!   omega_x/y/z  帧角速度（本帧度量）
//! attach_count 1 槽
//! 每 attach（8 槽）：
//!   handle_bits  刚体 packed 句柄（`f64::from_bits`）
//!   frame_id+1   所属帧（0 = 不带帧）
//!   local_x/y/z  **帧内权威坐标**（不是 `translation` 的根帧缓存视图！）
//!   vel_x/y/z    帧内速度
//! ```
//!
//! 为什么 attach 段必须存在：13 lane 里的 `pos` 是根帧缓存视图，在 `1e26 m`
//! 处连 `7e6` 的偏移都存不下（ulp 是 `2.2e10 m`）。只有帧内坐标能无损重演。
//!
//! 旧解码器按 magic 版本号停在 body 表尾（v1/v2 的解读路径不变），新解码器在
//! 读到 `MPSDR03` 时才去找 scope / attach 段——三种版本两两互不误读。
//!
//! [ADR-0053]: ../../../../docs/adr/0053-frame-replay-driver.md

use crate::rapier::error::{
    ERR_CAPACITY, ERR_INTERNAL, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK,
    ERR_UNSUPPORTED, ffi_guard, set_error,
};
use crate::rapier::ffi::{Bool, MAX_OUTPUT_CAPACITY, WorldHandle, pack_rigid_body_handle};

/// v1 frame magic: `MPSDR01`（版本号在低 16 位：`..01`）。
const RECORDING_MAGIC_V1: u64 = 0x4d50534452303131;
/// v2 frame magic: `MPSDR02`（帧尾带 event section）。
const RECORDING_MAGIC_V2: u64 = 0x4d50534452303231;
/// v3 frame magic: `MPSDR03`（帧尾带 event section + frame-scope / attach 段）。
const RECORDING_MAGIC_V3: u64 = 0x4d50534452303331;
/// v4 frame magic: `MPSDR04`（scope 段扩到 16 槽，尾部 4 槽是**星域区块**元数据）。
///
/// 单独一个版本号而不是复用 v3：[ADR-0055] 的区块索引是**权威元数据**（回放后
/// `Frame::sector()` 必须还在），而 v3 的解码器不认识那 4 个槽——它会按 12 槽
/// 步进，然后从第 13 个槽开始把区块数据误读成下一个 scope 的 id。版本号是唯一能
/// 让旧解码器「明确停手」的东西。
///
/// [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md
const RECORDING_MAGIC_V4: u64 = 0x4d50534452303431;
/// v5 frame magic: `MPSDR05`（帧尾追加**宇宙域**段）。
///
/// 为什么必须换版本号：v5 帧比 v4 多一整段，v4 解码器读完 attach 段就以为帧结束，
/// 多出来的槽会被当成**下一帧的 magic**。版本号是唯一能让旧解码器明确停手的东西。
///
/// 为什么域索引**不能**塞进 f64 槽（v4 的星域走的是槽 13..16 的 `as f64`）：星域是
/// `i128` 且限定在 `2^52` 内，`as f64` 逐位精确；而宇宙域索引是 **256 位**
/// （96 字节补码），`as f64` 会直接丢高位。用 `f64::from_bits` 打包原始字节更糟：
/// 负索引的补码以 `0xFF` 开头，位模式 `0xFFF8...` 正是 **NaN**，而 Java 的
/// `double` 往返可能把它 quiet 成另一个 NaN——索引就悄悄变了。
///
/// 所以 v5 用 8 个槽装一个域项，索引按 **4 个 uint64 分肢**存（转成精确可表示的
/// 小整数，绝不产生 NaN/Inf），拼回去再解释成 96 字节大端补码。
const RECORDING_MAGIC_V5: u64 = 0x4d50534452303531;

/// v5 宇宙域段每项槽数。
///
/// 布局：`[0] frame_id+1, [1] edge_exp+1, [2] 是否有索引, [3..27] 24×32 位半肢`。
///
/// 24 个半肢 = 96 字节（3 个分量 × 32 字节大端补码，见 `mps-cosmos::domain`）。
/// 槽 2 单独标「有没有索引」：`DomainIndex(0,0,0)` 是**合法**的域（原点所在域），
/// 不能和「非域帧」混成一个全零项。
const DOMAIN_SLOTS: usize = 27;

/// 96 字节索引 → 24 个 32 位半肢（大端，按分量顺序）。
///
/// 为什么不用 `f64::from_bits` 直接打包字节：负索引的 32 字节补码以 `0xFF` 开头，
/// 位模式 `0xFFF8...` 正是 **NaN**，Java 的 `double` 往返可能把它 quiet 成另一个
/// NaN——索引会悄悄改变。
///
/// 为什么是 32 位而不是 64 位半肢：`f64` 只能精确表示 ≤ `2^53` 的整数，64 位分肢
/// 会丢位。4 字节一组后每个值 < `2^32`，`f64` 精确，往返无损。
fn index_halves(bytes: &[u8; 96]) -> [f64; 24] {
    let mut out = [0.0f64; 24];
    for (i, half) in out.iter_mut().enumerate() {
        let start = i * 4;
        let mut buf = [0u8; 4];
        buf.copy_from_slice(&bytes[start..start + 4]);
        *half = u32::from_be_bytes(buf) as f64;
    }
    out
}

/// Per-frame per-body payload: handle + 13 f64 lanes.
const LANES_PER_BODY: usize = 13;

/// Per-event payload in f64 slots: kind + handleA + handleB.
const SLOTS_PER_EVENT: usize = 5;

/// 每个 frame-scope 条目的 f64 槽数（v4）：
///
/// ```text
/// 0      scope_id + 1
/// 1      parent_id + 1（0 = 根）
/// 2..5   origin_x/y/z（父相对）
/// 5..9   quat_i/j/k/w（父相对）
/// 9..12  omega_x/y/z
/// 12     sector_edge_exp + 1（0 = **不是星域区块**）
/// 13..16 sector_x/y/z（i128 格点索引；非区块时写 0）
/// ```
///
/// # 为什么 i128 能安全地放进 f64 槽
///
/// 录制的槽是 f64。看起来 `i128` 塞不进去，但 [ADR-0055] 已经规定：索引的**精确
/// 半径**是 `2^52`（不是 `i128` 的类型范围）。`2^52` 以内的整数在 f64 里**逐位
/// 精确**，所以合法索引 ↔ f64 是无损的。
///
/// 越界索引在 `add_sector` 就被拒了（`SectorIndexOutOfRange`），不可能进到录制。
/// 因此这里不需要 16 字节编码——那是 ABI/arena 的事（[`SECTOR_INDEX_BYTES`]），
/// 录制是**槽格式**，用 f64 更紧凑。
///
/// [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md
const SCOPE_SLOTS: usize = 16;

/// 每个「带帧体绑定」条目的 f64 槽数：
/// `handle` + `frame_id` + 帧内坐标(3) + 帧内速度(3)。
const ATTACH_SLOTS: usize = 8;

/// 事件种类（写入 kind 槽）。
pub(crate) const EVENT_COLLISION_STARTED: u32 = 1;
pub(crate) const EVENT_COLLISION_STOPPED: u32 = 2;
pub(crate) const EVENT_CONTACT_FORCE: u32 = 3;
/// **跨帧重挂**（彗星捕获 / 逃逸，[ADR-0054] §5）。
///
/// 槽布局复用事件段的三个语义位：`kind = 4`、`handleA` = 刚体 packed 句柄、
/// `handleB` = **重挂后的帧 id**（`+1` 编码，与 scope 段一致）。
///
/// 为什么值得单独记一种事件：捕获是**离散的状态变更**，不是连续演化的产物。
/// 只靠逐帧位姿，查看器能看出「轨迹形状变了」，但看不出「这一刻它换了参考系」。
/// 而回放需要后者才能解释前者。
///
/// [ADR-0054]: ../../../../docs/adr/0054-cosmos-frame-hierarchy.md
pub(crate) const EVENT_FRAME_CHANGE: u32 = 4;

/// 一帧的捕获内容。
///
/// 用具名结构体而不是元组：v1→v3 每加一段就多一个元组元素，
/// `VecDeque<(f64, Vec<..>, Vec<..>, Vec<..>)>` 已经读不懂了（clippy 也会拒绝）。
struct CapturedFrame {
    dt: f64,
    /// 每体 `(packed_handle, 13 lanes)`。
    bodies: Vec<(u64, [f64; LANES_PER_BODY])>,
    /// v2 事件段；空 = 无（帧 magic 退回 v1/v3 视 scope 而定）。
    events: Vec<[f64; SLOTS_PER_EVENT]>,
    /// v3 frame-scope 段；空 = 无。
    scopes: Vec<[f64; SCOPE_SLOTS]>,
    /// v3 带帧体绑定段；空 = 无。
    attaches: Vec<[f64; ATTACH_SLOTS]>,
    /// v5 宇宙域段；空 = 无。
    ///
    /// 与 scope 段分开：域索引是 96 字节，塞进 16 槽的 scope 会把 `SCOPE_SLOTS`
    /// 从 ABI 上改掉（那是已经发布给宿主的常量）。独立段只让**含域帧**的录制变长。
    domains: Vec<[f64; DOMAIN_SLOTS]>,
}

impl CapturedFrame {
    /// 本帧是否是 v3+（带 frame-scope 段的版本）。
    ///
    /// 这个判定决定**事件段有没有计数字段**：v3+ 帧总是写事件计数（`0` 也写），
    /// v1/v2 帧则按「空段整体省略」的旧约定。见 [`Self::event_section_slots`]。
    fn is_v3_plus(&self) -> bool {
        !self.scopes.is_empty() || !self.attaches.is_empty()
    }

    /// 事件段占的槽数。
    ///
    /// **这是 v3+ 格式的一个关键澄清**：v1/v2 的空段会被整体省略（v2 靠 magic 表示
    /// 「有事件」），但 v3+ 帧多了两段，解码器没法从槽本身反推「事件计数在不在」——
    /// `0` 既可能是「空事件段」也可能是「scope 计数」。所以 v3+ 帧**总是**写事件
    /// 计数字段（`0` 也写），把段边界变成可解释的。
    fn event_section_slots(&self) -> usize {
        if self.is_v3_plus() {
            1 + self.events.len() * SLOTS_PER_EVENT
        } else {
            event_section_len(self.events.len())
        }
    }

    /// 本帧导出需要的 f64 槽数（含 magic/count/dt 三槽）。
    fn f64_len(&self) -> usize {
        frame_f64_len(self.bodies.len())
            + self.event_section_slots()
            + scope_section_len(self.scopes.len())
            + attach_section_len(self.attaches.len())
            + domain_section_len(self.domains.len())
    }

    /// 本帧的 magic。
    ///
    /// 判据不是「有没有区段」，而是**哪一版解码器能读懂这段槽**：
    ///
    /// - 有宇宙域段 → v5（v4 解码器读完 attach 就以为帧结束，会把域槽当下一帧 magic）；
    /// - 只要有一个 scope 带区块元数据（槽 12 非零）→ v4（v3 解码器会错位）；
    /// - 否则有 scope/attach 段 → v3；
    /// - 否则有事件段 → v2；
    /// - 否则 v1。
    ///
    /// 用内容而不是另存一个 bool 作判据：标记和内容同源，不会出现「标记说 v5 但段是
    /// 空的」这种自相矛盾。
    fn magic(&self) -> u64 {
        if !self.domains.is_empty() {
            return RECORDING_MAGIC_V5;
        }
        let has_sector = self.scopes.iter().any(|s| s[12] != 0.0);
        if has_sector {
            RECORDING_MAGIC_V4
        } else if self.is_v3_plus() {
            RECORDING_MAGIC_V3
        } else if !self.events.is_empty() {
            RECORDING_MAGIC_V2
        } else {
            RECORDING_MAGIC_V1
        }
    }
}

/// 环形录制缓冲。容量按帧数计，溢出覆盖最旧帧（Jolt Viewer 语义：永远保留
/// 最近 N 帧）。`frames` 里每帧是已序列化的 blob 尾部（不含 magic），避免
/// 导出时二次拷贝。
#[derive(Default)]
pub(crate) struct RecordingBuffer {
    /// 保留的帧（`VecDeque` 便于环形丢弃最旧帧）。
    frames: std::collections::VecDeque<CapturedFrame>,
    max_frames: usize,
    /// 累计丢弃的旧帧数（导出时写进头部，供回放器对齐）。
    dropped: u64,
    /// v2 模式：调用过 `enable_events` 后置位，后续帧带 event section。
    events_enabled: bool,
    /// v3 模式：调用过 `set_frame_scopes` 后置位，后续帧带 frame-scope section。
    /// 每帧捕获时由世界侧重新喂入（帧状态逐步变化，不能只设一次）。
    scopes_enabled: bool,
    /// 下一次 `capture` 要挂到帧尾的 frame-scope 条目（由
    /// `debug_recording_push_frame_scope` 填）。
    pending_scopes: Vec<[f64; SCOPE_SLOTS]>,
    /// 下一次 `capture` 要挂到帧尾的带帧体绑定（由
    /// `debug_recording_push_frame_attach` 填）。
    pending_attaches: Vec<[f64; ATTACH_SLOTS]>,
    /// 下一次 `capture` 要挂到帧尾的宇宙域条目（v5，由
    /// `debug_recording_push_frame_domain` 填）。
    pending_domains: Vec<[f64; DOMAIN_SLOTS]>,
    /// 宿主主动推入的**离散事件**（当前只有跨帧重挂），捕获时并进事件段。
    ///
    /// 与 `pending_scopes` 分开是因为语义不同：scope/attach 是**状态快照**，
    /// 这里是**变更记录**。混在一起会让「这一帧有没有状态」和「这一帧发生过
    /// 什么」两个问题纠缠。
    pending_events: Vec<[f64; SLOTS_PER_EVENT]>,
    active: bool,
}

impl RecordingBuffer {
    fn start(&mut self, max_frames: u32) {
        self.frames.clear();
        self.dropped = 0;
        self.max_frames = (max_frames as usize).max(1);
        self.pending_scopes.clear();
        self.pending_attaches.clear();
        self.pending_domains.clear();
        self.pending_events.clear();
        self.active = true;
    }

    fn capture(
        &mut self,
        bodies_set: &rapier3d::dynamics::RigidBodySet,
        dt: f64,
        events: Vec<[f64; SLOTS_PER_EVENT]>,
        scopes: Vec<[f64; SCOPE_SLOTS]>,
        attaches: Vec<[f64; ATTACH_SLOTS]>,
        domains: Vec<[f64; DOMAIN_SLOTS]>,
    ) {
        if !self.active {
            return;
        }
        // Reuse the shared 13-lane snapshot helper (pos3 + quat4 + linvel3 +
        // angvel3), which also handles the parallel path for large worlds.
        let handles: Vec<_> = bodies_set
            .iter()
            .filter(|(_, b)| b.is_enabled())
            .map(|(h, _)| h)
            .collect();
        let snaps = crate::rapier::parallel::body_pose_snapshots(&handles, bodies_set, true);
        let bodies: Vec<(u64, [f64; LANES_PER_BODY])> = handles
            .iter()
            .zip(snaps)
            .map(|(h, snap)| (pack_rigid_body_handle(*h), snap))
            .collect();
        if self.frames.len() == self.max_frames {
            self.frames.pop_front();
            self.dropped += 1;
        }
        self.frames.push_back(CapturedFrame {
            dt,
            bodies,
            events,
            scopes,
            attaches,
            domains,
        });
    }

    fn stop(&mut self) -> usize {
        self.active = false;
        self.frames.len()
    }
}

/// Start capturing. Replaces any previous recording. `max_frames` is the ring
/// capacity; once full, the oldest frame is dropped.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_start(world: *mut WorldHandle, max_frames: u32) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if max_frames == 0 || max_frames > MAX_OUTPUT_CAPACITY {
            set_error(ERR_INVALID_ARGUMENT, "max_frames out of range");
            return 0;
        }
        let buf = world
            .inner
            .debug_recording
            .get_or_insert_with(Default::default);
        buf.start(max_frames);
        ERR_OK
    })
}

/// Capture one frame of the current world state. No-op (returns ERR_OK) when
/// recording is not active — a hot caller can capture unconditionally after
/// every step without branching on the Java side.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_capture(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let dt = world.inner.integration_parameters.dt;
        let events_enabled = world
            .inner
            .debug_recording
            .as_ref()
            .is_some_and(|b| b.active && b.events_enabled);
        // Pre-collect events before taking the &mut on the buffer (the event
        // queue lives on the same world struct — split borrows won't work
        // through Option::as_mut on the same field chain).
        let events = if events_enabled {
            collect_frame_events(&world.inner)
        } else {
            Vec::new()
        };
        // v3 段：由**世界侧**在捕获前喂入（帧状态每步变），
        // 这里只取缓冲里暂存的那一份并消费掉（不跨帧泄漏）。
        let (scopes, attaches, domains) = world
            .inner
            .debug_recording
            .as_mut()
            .map(|b| {
                (
                    std::mem::take(&mut b.pending_scopes),
                    std::mem::take(&mut b.pending_attaches),
                    std::mem::take(&mut b.pending_domains),
                )
            })
            .unwrap_or_default();
        // 宿主推入的离散事件（跨帧重挂）并进事件段：它们描述「这一帧发生了什么」。
        // 顺序取「碰撞事件在前、重挂在后」——重挂改变了坐标系，理应排在碰撞之后。
        //
        // **只在 `events_enabled` 时并**：没开事件段的宿主不该因为一次捕获而
        // 悄悄拿到 v2/v3 格式。丢弃它们是刻意的取舍（要记捕获就先开事件段）。
        let mut events = events;
        if events_enabled {
            let extra = world
                .inner
                .debug_recording
                .as_mut()
                .map(|b| std::mem::take(&mut b.pending_events))
                .unwrap_or_default();
            events.extend(extra);
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                buf.capture(&world.inner.bodies, dt, events, scopes, attaches, domains);
                ERR_OK
            }
            _ => ERR_OK, // inactive: silent no-op by contract
        }
    })
}

/// Collect this step's collision / contact-force events as v2 event slots.
/// Handles are the raw packed collider handles from the event records
/// (`CollisionEventRecord.collider1/2` are already packed u64s).
/// Errors are silent: a recording must never turn event collection into a
/// capture failure.
fn collect_frame_events(world: &crate::rapier::world::PhysicsWorld) -> Vec<[f64; SLOTS_PER_EVENT]> {
    const CAP: usize = 256;
    let mut events = Vec::new();
    let mut collisions = [crate::rapier::ffi::CollisionEventRecord::default(); CAP];
    let n = world.events.collision_events(&mut collisions) as usize;
    for c in &collisions[..n] {
        let kind = if c.started.0 != 0 {
            EVENT_COLLISION_STARTED
        } else {
            EVENT_COLLISION_STOPPED
        };
        events.push([
            kind as f64,
            f64::from_bits(c.collider1),
            f64::from_bits(c.collider2),
            0.0,
            0.0,
        ]);
    }
    let mut forces = [crate::rapier::ffi::ContactForceEventRecord::default(); CAP];
    let n = world.events.contact_force_events(&mut forces) as usize;
    for f in &forces[..n] {
        events.push([
            EVENT_CONTACT_FORCE as f64,
            f64::from_bits(f.collider1),
            f64::from_bits(f.collider2),
            f.total_force_magnitude,
            f.max_force_magnitude,
        ]);
    }
    world.events.clear();
    events
}

/// Stop capturing. Returns the retained frame count (oldest-dropped frames
/// are NOT counted).
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_stop(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => buf.stop() as u32,
            _ => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                0
            }
        }
    })
}

/// Drop the retained recording (frees memory). Returns ERR_OK.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_drop(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        world.inner.debug_recording = None;
        ERR_OK
    })
}

/// Size of one exported frame in f64 slots: magic(1) + count(1) + dt(1) +
/// per-body (handle 1 + 13 lanes).
fn frame_f64_len(body_count: usize) -> usize {
    3 + body_count * (1 + LANES_PER_BODY)
}

/// Export the retained recording into `out` (capacity `out_len` f64 slots).
/// Returns the number of f64 slots written. Blob layout: per frame,
/// `MPSDR01`-magic slot + body_count + dt + per body (packed handle + 13
/// lanes). A leading slot carries the frame count so a replay viewer can
/// allocate: `[frame_count, f64_per_frame_max, ...frames]`.
///
/// # Safety
/// `world` must be a valid world pointer (or null); `out` must point to
/// `out_len` writable f64s.
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_export(
    world: *mut WorldHandle,
    out: *mut f64,
    out_len: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let Some(buf) = world.inner.debug_recording.as_ref() else {
            set_error(ERR_UNSUPPORTED, "no recording");
            return 0;
        };
        if buf.active {
            set_error(ERR_UNSUPPORTED, "recording still active; call stop first");
            return 0;
        }
        let total: usize = buf.frames.iter().map(CapturedFrame::f64_len).sum();
        let header = 2usize; // [frame_count, dropped]
        if out.is_null() {
            // Size query.
            return (total + header).min(u32::MAX as usize) as u32;
        }
        if (out_len as usize) < total + header {
            set_error(ERR_CAPACITY, "export buffer too small");
            return 0;
        }
        let out = unsafe { std::slice::from_raw_parts_mut(out, out_len as usize) };
        out[0] = buf.frames.len() as f64;
        out[1] = buf.dropped as f64;
        let mut i = header;
        for frame in &buf.frames {
            out[i] = f64::from_bits(frame.magic());
            out[i + 1] = frame.bodies.len() as f64;
            out[i + 2] = frame.dt;
            i += 3;
            for &(h, lanes) in &frame.bodies {
                out[i] = f64::from_bits(h);
                out[i + 1..i + 1 + LANES_PER_BODY].copy_from_slice(&lanes);
                i += 1 + LANES_PER_BODY;
            }
            // v3+ 帧总是写事件计数（0 也写）：见 CapturedFrame::event_section_slots。
            if frame.is_v3_plus() || !frame.events.is_empty() {
                out[i] = frame.events.len() as f64;
                i += 1;
                for e in &frame.events {
                    out[i..i + SLOTS_PER_EVENT].copy_from_slice(e);
                    i += SLOTS_PER_EVENT;
                }
            }
            if !frame.scopes.is_empty() {
                out[i] = frame.scopes.len() as f64;
                i += 1;
                for s in &frame.scopes {
                    out[i..i + SCOPE_SLOTS].copy_from_slice(s);
                    i += SCOPE_SLOTS;
                }
            }
            if !frame.attaches.is_empty() {
                out[i] = frame.attaches.len() as f64;
                i += 1;
                for a in &frame.attaches {
                    out[i..i + ATTACH_SLOTS].copy_from_slice(a);
                    i += ATTACH_SLOTS;
                }
            }
            if !frame.domains.is_empty() {
                out[i] = frame.domains.len() as f64;
                i += 1;
                for d in &frame.domains {
                    out[i..i + DOMAIN_SLOTS].copy_from_slice(d);
                    i += DOMAIN_SLOTS;
                }
            }
        }
        (i) as u32
    })
}

/// Read one retained frame (by ring index, 0 = oldest retained) into `out`
/// (capacity `out_len` f64 slots). Layout: `[body_count, dt, then per body
/// handle + 13 lanes]`. Returns lanes written or 0 on error / index OOB.
/// Used by a live viewer to poll frames without exporting the whole blob.
///
/// # Safety
/// `world` must be a valid world pointer (or null); `out` must point to
/// `out_len` writable f64s.
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_frame(
    world: *mut WorldHandle,
    frame_index: u32,
    out: *mut f64,
    out_len: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let Some(buf) = world.inner.debug_recording.as_ref() else {
            set_error(ERR_UNSUPPORTED, "no recording");
            return 0;
        };
        let Some(frame) = buf.frames.get(frame_index as usize) else {
            set_error(ERR_NOT_FOUND, "frame index out of range");
            return 0;
        };
        let need = frame_f64_len(frame.bodies.len()) - 1
            // **必须用 `event_section_slots()` 而不是 `event_section_len()`**：
            // 后者对 0 个事件返回 0，而 v3+ 帧**总是**写一个事件计数槽（`0` 也写，
            // 否则解码器分不清「空事件段」和「scope 计数」）。用 `_len` 会让 `need`
            // 少 1 槽 → v3+ 且零事件的帧（最常见）在下一次写入时越界 1 槽，panic
            // 被 `ffi_guard(0, …)` 吞成「返回 0」，而前半帧数据已经写进宿主缓冲。
            + frame.event_section_slots()
            + scope_section_len(frame.scopes.len())
            + attach_section_len(frame.attaches.len())
            + domain_section_len(frame.domains.len()); // without the magic slot
        if out.is_null() || (out_len as usize) < need {
            set_error(ERR_CAPACITY, "frame buffer too small");
            return 0;
        }
        let out = unsafe { std::slice::from_raw_parts_mut(out, out_len as usize) };
        out[0] = frame.bodies.len() as f64;
        out[1] = frame.dt;
        let mut i = 2;
        for &(h, lanes) in &frame.bodies {
            out[i] = f64::from_bits(h);
            out[i + 1..i + 1 + LANES_PER_BODY].copy_from_slice(&lanes);
            i += 1 + LANES_PER_BODY;
        }
        // 同导出：v3+ 帧总是写事件计数（0 也写）。
        if frame.is_v3_plus() || !frame.events.is_empty() {
            out[i] = frame.events.len() as f64;
            i += 1;
            for e in &frame.events {
                out[i..i + SLOTS_PER_EVENT].copy_from_slice(e);
                i += SLOTS_PER_EVENT;
            }
        }
        if !frame.scopes.is_empty() {
            out[i] = frame.scopes.len() as f64;
            i += 1;
            for s in &frame.scopes {
                out[i..i + SCOPE_SLOTS].copy_from_slice(s);
                i += SCOPE_SLOTS;
            }
        }
        if !frame.attaches.is_empty() {
            out[i] = frame.attaches.len() as f64;
            i += 1;
            for a in &frame.attaches {
                out[i..i + ATTACH_SLOTS].copy_from_slice(a);
                i += ATTACH_SLOTS;
            }
        }
        if !frame.domains.is_empty() {
            out[i] = frame.domains.len() as f64;
            i += 1;
            for d in &frame.domains {
                out[i..i + DOMAIN_SLOTS].copy_from_slice(d);
                i += DOMAIN_SLOTS;
            }
        }
        i as u32
    })
}

/// Event section length in f64 slots (0 when empty; else 1 count slot +
/// 5 slots per event).
fn event_section_len(event_count: usize) -> usize {
    if event_count == 0 {
        0
    } else {
        1 + event_count * SLOTS_PER_EVENT
    }
}

/// frame-scope section length in f64 slots (0 when empty; else 1 count slot +
/// 11 slots per scope)。
fn scope_section_len(scope_count: usize) -> usize {
    if scope_count == 0 {
        0
    } else {
        1 + scope_count * SCOPE_SLOTS
    }
}

/// attach section length in f64 slots (0 when empty; else 1 count slot +
/// 8 slots per attach)。
fn attach_section_len(attach_count: usize) -> usize {
    if attach_count == 0 {
        0
    } else {
        1 + attach_count * ATTACH_SLOTS
    }
}

/// v5 universe-domain section length in f64 slots (0 when empty; else 1 count
/// slot + `DOMAIN_SLOTS` per domain)。
fn domain_section_len(domain_count: usize) -> usize {
    if domain_count == 0 {
        0
    } else {
        1 + domain_count * DOMAIN_SLOTS
    }
}

/// Enable (or disable) the v2 event section: subsequent captures record this
/// step's collision start/stop and contact-force events into the frame tail
/// and stamp frames with the `MPSDR02` magic. Frames captured while disabled
/// carry the `MPSDR01` magic and no event section — both old and new viewers
/// decode either layout via the magic check.
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_enable_events(world: *mut WorldHandle, enable: Bool) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        match world.inner.debug_recording.as_mut() {
            Some(buf) => {
                buf.events_enabled = enable == Bool::TRUE;
                ERR_OK
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                0
            }
        }
    })
}

/// 追加一个 frame-scope 条目到**下一帧**的捕获。
///
/// 布局（每项 16 个 f64 槽，前 12 槽由本入口填，后 4 槽留给
/// [`debug_recording_push_frame_sector`]）：
///
/// ```text
///  0      scope_id + 1
///  1      parent_id + 1（0 = 根）
///  2..5   origin_xyz（父相对）
///  5..9   quat_ijKw（父相对）
///  9..12  omega_xyz
/// 12      sector_edge_exp + 1（0 = 不是星域区块）
/// 13..16 sector_x/y/z（i128 格点，f64 无损）
/// ```
///
/// `parent_id` 是给回放器重建**拓扑**用的：只靠 `origin_in_root` 可以还原动力学，
/// 但还原不了父子关系，那样 `can_interact` / 嵌套转动检查就与原始世界不一致了。
///
/// 典型用法（每步、capture 之前）：
///
/// ```text
/// debug_recording_clear_frame_scopes(world);
/// for each frame: debug_recording_push_frame_scope(world, id, parent, ox,oy,oz, qi,qj,qk,qw, wx,wy,wz);
/// for each sector frame: debug_recording_push_frame_sector(world, id, edge_exp, x, y, z);
/// for each framed body: debug_recording_push_frame_attach(world, handle, frame, lx,ly,lz, vx,vy,vz);
/// debug_recording_capture(world);
/// ```
///
/// 没有区块元数据的帧打 `MPSDR03`；有的话打 `MPSDR04`（v3 解码器按 12 槽步进，
/// 会把区块槽误读成下一个 scope 的 id，所以必须靠版本号让它停手）。
/// 不碰帧作用域的世界仍然是 v1/v2——**格式一位不变**。
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_scope(
    world: *mut WorldHandle,
    scope_id: u32,
    parent_id: u32,
    origin_x: f64,
    origin_y: f64,
    origin_z: f64,
    quat_i: f64,
    quat_j: f64,
    quat_k: f64,
    quat_w: f64,
    omega_x: f64,
    omega_y: f64,
    omega_z: f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        let all = [
            origin_x, origin_y, origin_z, quat_i, quat_j, quat_k, quat_w, omega_x, omega_y, omega_z,
        ];
        if !all.iter().all(|v| v.is_finite()) {
            set_error(ERR_INVALID_ARGUMENT, "frame scope values must be finite");
            return ERR_INVALID_ARGUMENT;
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                let mut slot = [0.0f64; SCOPE_SLOTS];
                slot[0] = scope_id as f64;
                slot[1] = parent_id as f64;
                slot[2] = origin_x;
                slot[3] = origin_y;
                slot[4] = origin_z;
                slot[5] = quat_i;
                slot[6] = quat_j;
                slot[7] = quat_k;
                slot[8] = quat_w;
                slot[9] = omega_x;
                slot[10] = omega_y;
                slot[11] = omega_z;
                buf.pending_scopes.push(slot);
                buf.scopes_enabled = true;
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}

/// 清空本帧待写入的 frame-scope 条目（每步第一步调用）。
///
/// 不清的话条目会跨步累积——帧状态每步都变，累积等于把历史串成一帧。
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_clear_frame_scopes(world: *mut WorldHandle) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        match world.inner.debug_recording.as_mut() {
            Some(buf) => {
                buf.pending_scopes.clear();
                buf.pending_attaches.clear();
                ERR_OK
            }
            None => ERR_OK, // inactive: silent no-op, same contract as capture
        }
    })
}

/// 追加一个**带帧体绑定**到下一帧的捕获（v3）。
///
/// 布局（每项 8 个 f64 槽）：`handle`（packed u64 走 `f64::from_bits`）+
/// `frame_id+1` + 帧内坐标(3) + 帧内速度(3)。
///
/// 这是 v3 里**最容易被略过、又最不能略过**的一段：13 lane 里的 `pos` 是根帧
/// 缓存视图，`1e26 m` 处连 `7e6` 的偏移都存不下（ulp `2.2e10 m`）。回放器只有
/// 拿到帧内坐标才能无损重建。
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_attach(
    world: *mut WorldHandle,
    handle: u64,
    frame_id: u32,
    local_x: f64,
    local_y: f64,
    local_z: f64,
    vel_x: f64,
    vel_y: f64,
    vel_z: f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        let all = [local_x, local_y, local_z, vel_x, vel_y, vel_z];
        if !all.iter().all(|v| v.is_finite()) {
            set_error(ERR_INVALID_ARGUMENT, "frame attach values must be finite");
            return ERR_INVALID_ARGUMENT;
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                let mut slot = [0.0f64; ATTACH_SLOTS];
                slot[0] = f64::from_bits(handle);
                slot[1] = frame_id as f64;
                slot[2] = local_x;
                slot[3] = local_y;
                slot[4] = local_z;
                slot[5] = vel_x;
                slot[6] = vel_y;
                slot[7] = vel_z;
                buf.pending_attaches.push(slot);
                buf.scopes_enabled = true;
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}

/// 追加一个**宇宙域条目**到下一帧的捕获（v5）。
///
/// 布局（每项 `DOMAIN_SLOTS` = 27 个 f64 槽）：`frame_id+1` + `edge_exp+1` +
/// 「是否有索引」+ 24×32 位半肢（96 字节索引，每 4 字节一组，大端）。
///
/// # 为什么索引走 32 位半肢而不是 `f64::from_bits`
///
/// 负索引的 96 字节补码以 `0xFF` 开头，按 8 字节切成 `f64` 位模式时，
/// `0xFFF8...` 正是 **NaN**。Java 的 `double` 往返可能把 signaling NaN quiet 成
/// 另一个 NaN，索引就悄悄变了——而且不会报错。24 个 32 位整数各自 < `2^32`，
/// `f64` 精确表示，往返无损。
///
/// `index_bytes` 为 null 或长度不为 96 → 该帧记为「无域索引」（非域帧）。
///
/// # Safety
/// `index_bytes` must point to 96 readable bytes, or be null.
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_domain(
    world: *mut WorldHandle,
    frame_id: u32,
    edge_exp: u32,
    index_bytes: *const u8,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        if frame_id == 0 {
            // 0 是失败哨兵；域项必须指向真实帧。
            set_error(ERR_INVALID_ARGUMENT, "frame id 0 is the failure sentinel");
            return ERR_INVALID_ARGUMENT;
        }
        let mut slot = [0.0f64; DOMAIN_SLOTS];
        slot[0] = frame_id as f64;
        slot[1] = edge_exp as f64 + 1.0;
        if index_bytes.is_null() {
            slot[2] = 0.0;
        } else {
            // SAFETY: 调用方保证 96 字节可读。
            let mut bytes = [0u8; 96];
            bytes.copy_from_slice(unsafe { std::slice::from_raw_parts(index_bytes, 96) });
            let halves = index_halves(&bytes);
            slot[2] = 1.0;
            slot[3..3 + 24].copy_from_slice(&halves);
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                buf.pending_domains.push(slot);
                // 域段是 v5 的判据，打开它让 capture 知道要写这段。
                buf.scopes_enabled = true;
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}

/// 一个宇宙域条目占多少 f64 槽（`DOMAIN_SLOTS` 的 ABI 形态）。
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_domain_slots() -> u32 {
    ffi_guard(0, || DOMAIN_SLOTS as u32)
}

/// 本帧待写入的带帧体绑定数（诊断用）。
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_frame_attach_count(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        world
            .inner
            .debug_recording
            .as_ref()
            .map_or(0, |b| b.pending_attaches.len() as u32)
    })
}

/// 本帧待写入的 frame-scope 条目数（诊断用：确认宿主确实喂了）。
///
/// # Safety
/// `world` must be a valid world pointer (or null).
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_frame_scope_count(world: *mut WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        world
            .inner
            .debug_recording
            .as_ref()
            .map_or(0, |b| b.pending_scopes.len() as u32)
    })
}

/// 给**已推入**的某个 frame-scope 补上**星域区块**元数据（v4，[ADR-0055]）。
///
/// `scope_id` 必须与刚才 `debug_recording_push_frame_scope` 收到的那个**完全相同**
/// （含它的 `+1` 编码）——本入口按该槽精确查找。刻意不提供「按裸帧 id 查」的变体：
/// 两套编码并存时，`frame_id = 2` 究竟指 2 号帧还是「编码 2」会在每次调用点重新
/// 判断一次，而错一个就是**另一帧拿到区块身份**，静默且难查。
///
/// 找不到对应帧 → 返回 `ERR_NOT_FOUND` 且不改任何槽（不静默丢弃：那会让「明明是
/// 区块却没记下来」变成静默丢数据）。
///
/// `x/y/z` 是 `i128` 格点索引。**这里用 f64 传是安全的**：索引的精确半径是
/// `2^52`（[ADR-0055]），越界索引在 `add_sector` 就被拒了，所以合法索引 ↔ f64
/// 逐位无损。ABI/arena 那边才需要 16 字节编码（那边没有 f64 的概念）。
///
/// # Safety
/// `world` must be a valid world pointer (or null).
///
/// [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_sector(
    world: *mut WorldHandle,
    scope_id: u32,
    edge_exp: u32,
    x: f64,
    y: f64,
    z: f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "sector index must be finite");
            return ERR_INVALID_ARGUMENT;
        }
        if edge_exp > 1023 {
            set_error(ERR_INVALID_ARGUMENT, "edge_exp must be <= 1023");
            return ERR_INVALID_ARGUMENT;
        }
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                let want = scope_id as f64;
                let Some(slot) = buf
                    .pending_scopes
                    .iter_mut()
                    .find(|s| s[0].to_bits() == want.to_bits())
                else {
                    set_error(ERR_NOT_FOUND, "no pending scope with that scope_id");
                    return ERR_NOT_FOUND;
                };
                slot[12] = edge_exp as f64 + 1.0;
                slot[13] = x;
                slot[14] = y;
                slot[15] = z;
                buf.scopes_enabled = true;
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}

/// 一个 frame-scope 条目占多少 f64 槽（宿主用来算导出缓冲大小）。
///
/// 编译期常量 `SCOPE_SLOTS` 的 ABI 形态：头文件里 cbindgen 不会导出 Rust
/// 常量，所以宿主靠本入口问。走 `ffi_guard` 虽然它不可能 panic，但
/// `verify_ffi_guard` 是**静态**扫描（AGENTS.md 的硬规则），白名单只留给
/// 有三段 tail-call 理由的入口——不为一个纯常量破例。
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_scope_slots() -> u32 {
    ffi_guard(0, || SCOPE_SLOTS as u32)
}

/// 一个带帧体绑定条目占多少 f64 槽（`ATTACH_SLOTS` 的 ABI 形态）。
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_attach_slots() -> u32 {
    ffi_guard(0, || ATTACH_SLOTS as u32)
}

/// 推入一条**跨帧重挂**事件（彗星捕获 / 逃逸，[ADR-0054] §5）。
///
/// 它出现在**下一帧**的事件段里：`kind = 4`、`handleA` = 刚体 packed 句柄、
/// `handleB` = 重挂后的帧 id（`+1` 编码，与 scope 段一致）。语义是「这一帧这个
/// 体换了参考系」——逐帧位姿能让查看器看到轨迹形状突变，但只有事件能说明
/// **为什么**变。
///
/// 需要先调 `debug_recording_enable_events`：没开事件段时本调用被**静默丢弃**
/// 且返回成功，以免一次捕获就把宿主推到 v2/v3 格式（格式应由宿主显式选择）。
/// 宿主在 `cosmos` 侧 `reparent_frame` 成功后调用它即可。
///
/// # Safety
/// `world` must be a valid world pointer (or null).
///
/// [ADR-0054]: ../../../../docs/adr/0054-cosmos-frame-hierarchy.md
#[unsafe(no_mangle)]
pub extern "C" fn debug_recording_push_frame_change(
    world: *mut WorldHandle,
    body: u64,
    new_frame: u32,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(world) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return ERR_NULL_POINTER;
        };
        match world.inner.debug_recording.as_mut() {
            Some(buf) if buf.active => {
                if !buf.events_enabled {
                    return ERR_OK;
                }
                buf.pending_events.push([
                    EVENT_FRAME_CHANGE as f64,
                    f64::from_bits(body),
                    f64::from_bits((new_frame as u64).wrapping_add(1)),
                    0.0,
                    0.0,
                ]);
                ERR_OK
            }
            Some(_) => {
                set_error(ERR_UNSUPPORTED, "recording not active");
                ERR_UNSUPPORTED
            }
            None => {
                set_error(ERR_UNSUPPORTED, "no recording; call start first");
                ERR_UNSUPPORTED
            }
        }
    })
}
