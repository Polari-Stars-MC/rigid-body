//! 录制 v3 的**回放器**：把 blob 里的帧作用域状态还原成可继续步进的世界状态
//! （[ADR-0053](../../../docs/adr/0053-frame-replay-driver.md)）。
//!
//! # 它解决什么问题
//!
//! ADR-0052 只把帧状态**写进**了录制。写进去不等于能用：[ADR-0050] 的权威状态是
//! `(frame_id, 帧内坐标)`，而 blob 还是扁平的 `f64` 槽。本模块做三件事：
//!
//! ```text
//! decode  : &[f64]      → FrameRecording      （按 magic 校验版本、按段游标解）
//! restore : FrameRecording → FrameScope        （重建帧图拓扑 + 逐体帧内状态）
//! verify  : FrameRecording ↔ FrameScope        （重演前的自检，防静默错位）
//! ```
//!
//! # 三条不可让步的约束
//!
//! 1. **只认 `MPSDR03`。** v1/v2 帧里没有帧状态，从它们「恢复」帧作用域等于
//!    凭空造数据。`decode` 对 v1/v2 返回 [`ReplayError::NotFrameScopeV3`]，不猜。
//! 2. **帧内坐标是权威值，`translation` 不是。** `restore` 只写帧内坐标与帧内
//!    速度，然后由 `FrameScope` 的既有路径重新推导根帧缓存视图。绝不拿 13 lane
//!    的 `pos` 反推帧内坐标——那在 `1e26 m` 处会把 `7e6` 抹成 0。
//! 3. **拓扑按 `parent_id` 重建，不是拍平。** 拍平（全部挂到根）在动力学上等价，
//!    但 `can_interact` / 嵌套转动检查会与原始世界不一致——「重演结果对，但行为
//!    变了」是最难查的一类 bug，所以拒绝拍平。
//!
//! [ADR-0050]: ../../../docs/adr/0050-frame-scoped-bodies.md
//! [ADR-0052]: ../../../docs/adr/0052-recording-v3-frame-scope.md
//! [ADR-0053]: ../../../docs/adr/0053-frame-replay-driver.md

use crate::frames::{FrameError, FrameId};
use crate::offset::{Offset, Position};
use crate::sector::SectorIndex;
use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};

/// v3 帧 magic（`MPSDR03`）。与 `mps-core` 的 `RECORDING_MAGIC_V3` 逐位相同。
pub const RECORDING_MAGIC_V3: u64 = 0x4d50534452303331;
/// v4 帧 magic（`MPSDR04`）：scope 段尾部 4 槽带**星域区块**元数据（ADR-0055）。
///
/// 不认 v4 会让「场景里只要有区块帧」的真实录制**整段回放失败**——录制端按内容
/// 选版本，不是按调用方意愿。
pub const RECORDING_MAGIC_V4: u64 = 0x4d50534452303431;
/// v5 帧 magic（`MPSDR05`）：帧尾追加**宇宙域**段。
///
/// 为什么域索引单独一段而不是挤进 scope 槽：索引是 96 字节（3 × 32 字节补码），
/// 而 `SCOPE_SLOTS = 16` 是**已发布给宿主的 ABI 常量**，改它等于让所有宿主重编。
/// 独立段只让含域帧的录制变长。
///
/// 为什么不用 `f64::from_bits` 打包：负索引补码以 `0xFF` 开头，位模式 `0xFFF8...`
/// 是 **NaN**，Java 的 `double` 往返可能把它 quiet 掉——索引会悄悄改变且不报错。
/// 所以索引按 32 位半肢存（每个 < `2^32`，`f64` 精确）。
pub const RECORDING_MAGIC_V5: u64 = 0x4d50534452303531;
/// v5 宇宙域段每项槽数（与 `mps-core` 的 `DOMAIN_SLOTS` 一致）。
///
/// `[0] frame+1, [1] edge_exp+1, [2] 有索引?, [3..27] 24×32 位半肢`。
pub const DOMAIN_SLOTS: usize = 27;
/// 索引半肢数（96 字节 ÷ 4）。
const DOMAIN_HALVES: usize = 24;
/// v1 帧 magic（`MPSDR01`）：没有帧段，不能用于回放帧作用域。
pub const RECORDING_MAGIC_V1: u64 = 0x4d50534452303131;
/// v2 帧 magic（`MPSDR02`）：有事件段，仍没有帧段。
pub const RECORDING_MAGIC_V2: u64 = 0x4d50534452303231;

/// 13 lane 的每体 payload（与 `world_body_snapshot` 一致）。
pub const LANES_PER_BODY: usize = 13;
/// v3 scope 段每项槽数（与 `mps-core` 的 `SCOPE_SLOTS` 一致）。
///
/// v4 起是 **16**：尾部 4 槽是星域区块元数据（[ADR-0055]）。
pub const SCOPE_SLOTS: usize = 16;
/// v3 attach 段每项槽数（与 `mps-core` 的 `ATTACH_SLOTS` 一致）。
pub const ATTACH_SLOTS: usize = 8;
/// v2 事件段每项槽数。
pub const EVENT_SLOTS: usize = 5;

/// 回放失败的原因。全部是「不解就会静默错」的分支。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplayError {
    /// 这个 magic 不是 v3：帧段不存在。
    NotFrameScopeV3 { magic: u64 },
    /// blob 太短／段游标越界（截断的录制或版本串了）。
    Truncated { need: usize, have: usize },
    /// 槽里出现了非有限值或非法计数（负数、非整数）。
    CorruptSlot { section: &'static str },
    /// 帧图本身拒绝了重建（未知父帧、深度超限、非有限原点）。
    FrameGraph(FrameError),
}

impl From<FrameError> for ReplayError {
    fn from(e: FrameError) -> Self {
        Self::FrameGraph(e)
    }
}

/// 一个帧的录制状态（从 scope 槽解出来的中间形态）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RecordedFrame {
    /// 帧 id（`0` = 「无」，所以真实 id 是 `slot - 1`）。
    pub frame: FrameId,
    /// 父帧；`None` = 根帧。
    pub parent: Option<FrameId>,
    /// 帧原点**相对父帧**的位移（即 `Frame` 自己的表示，不是根相对量）。
    ///
    /// 存父相对量是刻意的：根相对量要靠「沿链乘/加」重算，而重算不是逐位可逆的
    /// （`inverse() * x` 再 `* inverse()` 会掉 ulp）。父相对量是直接拷贝，
    /// 回放天然逐位精确——这是 ADR-0053 的核心取舍。
    pub origin: Offset,
    /// 帧**相对父帧**的姿态（同上，直接拷贝）。
    pub rotation: Rotation,
    /// 帧角速度（本帧度量，rad/s）。
    pub angular_velocity: Vector,
    /// 该帧是否是**星域区块**（[ADR-0055]）；`None` = 不是。
    ///
    /// 这是 v4 新增的权威元数据：区块索引**不能**从原点反推——「这一帧是不是一个
    /// 区块」这个判断没有别的依据。丢了它，回放后的世界在动力学上仍然逐位一致
    /// （原点被精确拷贝），但 `Frame::sector()` 会消失，宿主按区块加载/卸载就失灵。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    pub sector: Option<(SectorIndex, u32)>,
}

/// 一个带帧体的录制状态。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RecordedAttach {
    /// C ABI 的 **packed 句柄**（含 `+1` 偏移，见 `crate::ffi::pack_handle`）。
    ///
    /// 不在这里解成 `RigidBodyHandle`：回放的目标世界可能还没有那个体，解早了
    /// 只会得到一个悬空句柄；由 [`ReplayTarget::attach`] 自己按需解。
    pub packed_handle: u64,
    /// 所属帧。
    pub frame: FrameId,
    /// **帧内权威坐标**（不是 `translation` 的根帧视图）。
    pub position: Position,
    /// 帧内速度。
    pub velocity: Vector,
}

/// 一次**跨帧重挂**（彗星捕获 / 逃逸，[ADR-0054] §5）。
///
/// 录制里的事件段把它记成 `kind = 4`；回放侧解出来供宿主/查看器使用。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameChange {
    /// C ABI 的 packed 句柄（含 `+1` 偏移）。
    pub packed_handle: u64,
    /// 重挂后的帧。
    pub new_frame: FrameId,
}

/// 解出来的一帧录制内容。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FrameRecording {
    /// 本帧的 `dt`。
    pub dt: f64,
    /// 帧表（根优先，按 id 升序）。
    pub frames: Vec<RecordedFrame>,
    /// 带帧体表。
    pub attaches: Vec<RecordedAttach>,
    /// v5 宇宙域表：帧 id → (索引, edge_exp)。
    ///
    /// **索引是 Option**：录制里「这一帧是域但没有索引」（写入端传 null）与
    /// 「这一帧不是域」（不出现在本表里）是两件不同的事。早期版本把前者也解成
    /// [0u8; 96]，于是「非域帧」在回放后变成真实的原点域 (0,0,0)——动力学
    /// 逐位一致，所以永远不会报错，只会让按域加载/卸载莫名多出一个域。
    ///
    /// 单独一张表而不是挂在 `RecordedFrame` 上：域段是按**帧 id** 索引的，而 scope
    /// 段按出现顺序；两者用 id 关联，避免要求「域项与 scope 项一一对应」（同一帧
    /// 可能只出现在其中一段里）。
    pub domains: Vec<(Option<[u8; 96]>, u32, FrameId)>,
    /// 本帧发生的**跨帧重挂**事件（顺序 = 录制顺序）。
    ///
    /// 注意它不是恢复所必需的：`attaches` 里每个体已经带着「当前在哪一帧」。
    /// 它存在是为了回答**「为什么轨迹在这里拐了」**——捕获是离散状态变更，光看
    /// 位姿看不出原因。
    pub frame_changes: Vec<FrameChange>,
}

/// 事件段里的种类编号（与 `mps-core` 的 `EVENT_*` 逐值一致）。
const EVENT_COLLISION_STARTED: u32 = 1;
const EVENT_COLLISION_STOPPED: u32 = 2;
const EVENT_CONTACT_FORCE: u32 = 3;
const EVENT_FRAME_CHANGE: u32 = 4;

/// 一段录制里的所有帧（`decode_all` 的产物）。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Recording {
    /// 逐帧内容（与 blob 的帧序一致）。
    pub frames: Vec<FrameRecording>,
}

/// 把 blob 的一个槽读成 `usize` 计数：必须是非负整数且有限。
fn count_slot(raw: f64, section: &'static str) -> Result<usize, ReplayError> {
    if !raw.is_finite() || raw < 0.0 || raw.fract() != 0.0 || raw > u32::MAX as f64 {
        return Err(ReplayError::CorruptSlot { section });
    }
    Ok(raw as usize)
}

/// 把 blob 的一个槽读成 `u32` id（同上，另加范围检查）。
fn id_slot(raw: f64, section: &'static str) -> Result<u32, ReplayError> {
    let n = count_slot(raw, section)?;
    u32::try_from(n).map_err(|_| ReplayError::CorruptSlot { section })
}

/// 读一段 `SCOPE_SLOTS` 槽成 `RecordedFrame`。
///
/// 帧 id 槽是 **`+1` 编码**（`0` 保留给「无」），解回来必须减 1；漏减会让整张
/// 帧表整体错位一位，回放会在一个「看起来合理」的错世界上继续跑——比崩溃更糟。
fn decode_scope(slots: &[f64]) -> Result<RecordedFrame, ReplayError> {
    debug_assert_eq!(slots.len(), SCOPE_SLOTS);
    let scope_id = id_slot(slots[0], "scope")?;
    let parent_id = id_slot(slots[1], "scope")?;
    // `scope_id == 0` 在编码里代表「无」，出现即损坏（帧表的每一项都是一个真帧）。
    if scope_id == 0 {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    let nums = &slots[2..];
    if !nums.iter().all(|v| v.is_finite()) {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    let (ox, oy, oz) = (nums[0], nums[1], nums[2]);
    let (qi, qj, qk, qw) = (nums[3], nums[4], nums[5], nums[6]);
    let (wx, wy, wz) = (nums[7], nums[8], nums[9]);
    // **不做归一化**：录制是无损传输，不是校验器。归一化会改掉最后几位，
    // 让「从录制恢复」不再逐位一致——那正是回放最不能容忍的偏差。
    // 退化输入（非有限/零模）按损坏处理，而不是静默退回恒等姿态。
    let rotation = Rotation::from_xyzw(qi, qj, qk, qw);
    let (qx, qy, qz, qw_c) = (rotation.x, rotation.y, rotation.z, rotation.w);
    let norm_sq = qx * qx + qy * qy + qz * qz + qw_c * qw_c;
    if !norm_sq.is_finite() || norm_sq <= f64::MIN_POSITIVE {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    Ok(RecordedFrame {
        frame: FrameId::from_index(scope_id - 1),
        parent: if parent_id == 0 {
            None
        } else {
            Some(FrameId::from_index(parent_id - 1))
        },
        origin: Offset::new(ox, oy, oz),
        rotation,
        angular_velocity: Vector::new(wx, wy, wz),
        sector: decode_sector_fields(slots)?,
    })
}

/// 解 scope 槽 12..16 的**星域区块**元数据（v4，[ADR-0055]）。
///
/// 槽 12 存 `edge_exp + 1`，`0` = 不是区块（v3 帧恒为此值，于是 v3 解出来是
/// `None`——向后兼容不需要额外分支）。槽 13..16 是 `i128` 格点索引，以 f64 存：
/// 索引的精确半径是 `2^52`，合法值在 f64 里逐位精确，所以这一步无损。
///
/// 长度不足 16 槽（v3 帧）直接当「不是区块」——v3 没有那 4 个槽是格式事实，
/// 不是损坏。
///
/// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
fn decode_sector_fields(slots: &[f64]) -> Result<Option<(SectorIndex, u32)>, ReplayError> {
    let Some(flag) = slots.get(12).copied() else {
        return Ok(None);
    };
    if flag == 0.0 {
        return Ok(None);
    }
    let raw_exp = count_slot(flag, "scope")?;
    // 编码是 `edge_exp + 1`，所以 `1..=1024` 对应合法指数 `0..=1023`。
    let edge_exp =
        u32::try_from(raw_exp - 1).map_err(|_| ReplayError::CorruptSlot { section: "scope" })?;
    if edge_exp > crate::sector::MAX_EDGE_EXP {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    // 索引槽必须是**精确整数**：非整数或越界都说明录制坏了（`add_sector` 拦得住，
    // 但录制可能被第三方改写）。
    let step = |raw: f64| -> Result<i128, ReplayError> {
        let bad = ReplayError::CorruptSlot { section: "scope" };
        if !raw.is_finite() || raw.fract() != 0.0 {
            return Err(bad);
        }
        let index = raw as i128;
        if SectorIndex::new(index, 0, 0).is_representable() {
            Ok(index)
        } else {
            Err(bad)
        }
    };
    let index = SectorIndex::new(step(slots[13])?, step(slots[14])?, step(slots[15])?);
    Ok(Some((index, edge_exp)))
}

/// 读一段 `ATTACH_SLOTS` 槽成 `RecordedAttach`。`handle` 走 `f64::from_bits`。
fn decode_attach(slots: &[f64]) -> Result<RecordedAttach, ReplayError> {
    debug_assert_eq!(slots.len(), ATTACH_SLOTS);
    let packed = slots[0].to_bits();
    let frame_id = id_slot(slots[1], "attach")?;
    let nums = &slots[2..];
    if !nums.iter().all(|v| v.is_finite()) {
        return Err(ReplayError::CorruptSlot { section: "attach" });
    }
    Ok(RecordedAttach {
        packed_handle: packed,
        // `frame_id+1` 编码，解回来减 1。
        //
        // **`0` 是硬错误，不是「根帧」**：本表每一项都是一个**带帧体**的绑定，
        // 编码里的 `0` 表示「不带帧」——那种体不该出现在这里。早期版本用
        // `saturating_sub(1)`，于是损坏的 blob 会让刚体静默挂到帧 0（根帧）：
        // 一个本该在 1e26 m 处的体被当成根帧坐标解释，帧内精度全丢，而动力学
        // 照跑、不报错。`decode_scope` 对同款编码早就是硬错误，这里对齐它。
        frame: {
            if frame_id == 0 {
                return Err(ReplayError::CorruptSlot { section: "attach" });
            }
            FrameId::from_index(frame_id - 1)
        },
        position: Position::new(nums[0], nums[1], nums[2]),
        velocity: Vector::new(nums[3], nums[4], nums[5]),
    })
}

/// 解一个 v5 宇宙域条目（`DOMAIN_SLOTS` 槽）。
///
/// 校验点：帧 id 非零、`edge_exp` 是合法整数、24 个半肢都在 `0..=u32::MAX` 且无
/// 小数部分。任何一条不过都是 `CorruptSlot`——损坏的录制不能悄悄变成一个「看起来
/// 合法」的域索引（那种错误只会在几小时后表现为「域归属莫名变了」）。
fn decode_domain(slots: &[f64]) -> Result<(Option<[u8; 96]>, u32, FrameId), ReplayError> {
    debug_assert_eq!(slots.len(), DOMAIN_SLOTS);
    let frame_id = id_slot(slots[0], "domain")?;
    if frame_id == 0 {
        return Err(ReplayError::CorruptSlot { section: "domain" });
    }
    let edge_raw = slots[1];
    if !edge_raw.is_finite() || edge_raw < 1.0 || edge_raw > (u32::MAX as f64) {
        return Err(ReplayError::CorruptSlot { section: "domain" });
    }
    let edge_exp = (edge_raw as u32) - 1;
    let frame = FrameId::from_index(frame_id - 1);

    let has_index = slots[2];
    if has_index == 0.0 {
        // 「域帧但没有索引」（写入端传 null index）。**不是**原点域：全零索引是一个
        // 合法的域号，把它当默认值会让「没有索引」凭空变成「在 (0,0,0) 域」。
        return Ok((None, edge_exp, frame));
    }
    if has_index != 1.0 {
        return Err(ReplayError::CorruptSlot { section: "domain" });
    }
    let halves = &slots[3..3 + DOMAIN_HALVES];
    let mut bytes = [0u8; 96];
    for (i, half) in halves.iter().enumerate() {
        if !half.is_finite() || *half < 0.0 || *half > u32::MAX as f64 || half.fract() != 0.0 {
            return Err(ReplayError::CorruptSlot { section: "domain" });
        }
        bytes[i * 4..i * 4 + 4].copy_from_slice(&(*half as u32).to_be_bytes());
    }
    Ok((Some(bytes), edge_exp, frame))
}

/// 把 96 字节索引切成 24 个 32 位半肢（`decode_domain` 的逆）。
///
/// 与 `mps-core::rapier::debug_recording::index_halves` 同源：两端必须逐位一致，
/// 否则录与放之间会悄悄错位。
pub fn domain_halves(bytes: &[u8; 96]) -> [f64; DOMAIN_HALVES] {
    let mut out = [0.0f64; DOMAIN_HALVES];
    for (i, half) in out.iter_mut().enumerate() {
        let start = i * 4;
        let mut buf = [0u8; 4];
        buf.copy_from_slice(&bytes[start..start + 4]);
        *half = u32::from_be_bytes(buf) as f64;
    }
    out
}

/// `CosmosWorld` 作为回放目标：把 v3 录制还原成可继续步进的世界。
///
/// 放在这里而不是测试里，是因为**宿主**也要能用它做「读档继续跑」。
impl crate::frame_replay::ReplayTarget for crate::world::CosmosWorld {
    fn has_frame(&self, frame: FrameId) -> bool {
        self.frames().graph().frame(frame).is_some()
    }

    fn add_root(&mut self) -> FrameId {
        self.frames_mut().graph_mut().add_root()
    }

    fn add_child(&mut self, parent: FrameId, origin: Offset) -> Result<FrameId, FrameError> {
        // 建帧时先给静态形态；姿态/角速度随后由 `set_frame_state` 统一设成录制值
        // （两处都设同一份值，避免「建的时候漏一个字段」的漂移）。
        self.frames_mut()
            .graph_mut()
            .add_child(parent, origin, None)
    }

    fn set_frame_state(
        &mut self,
        frame: FrameId,
        origin: Offset,
        rotation: Rotation,
        angular_velocity: Vector,
    ) -> Result<(), FrameError> {
        let graph = self.frames_mut().graph_mut();
        if !graph.set_origin(frame, origin) {
            return Err(FrameError::UnknownFrame);
        }
        if !graph.set_rotation(frame, rotation) {
            return Err(FrameError::UnknownFrame);
        }
        if !graph.set_angular_velocity(frame, angular_velocity) {
            return Err(FrameError::UnknownFrame);
        }
        Ok(())
    }

    fn set_sector(
        &mut self,
        frame: FrameId,
        index: SectorIndex,
        edge_exp: u32,
    ) -> Result<(), FrameError> {
        if self
            .frames_mut()
            .graph_mut()
            .set_sector(frame, index, edge_exp)
        {
            Ok(())
        } else {
            Err(FrameError::SectorIndexOutOfRange)
        }
    }

    fn set_domain(
        &mut self,
        frame: FrameId,
        index_bytes: [u8; 96],
        edge_exp: u32,
    ) -> Result<(), FrameError> {
        // 96 字节 → `DomainIndex`。`set_domain` 自己做宽度检查与编码，超出 256 位
        // 就返回 false——回放不猜，也不截断。
        let index = crate::domain::DomainIndex::from_bytes(&index_bytes);
        if self
            .frames_mut()
            .graph_mut()
            .set_domain(frame, index, edge_exp)
        {
            Ok(())
        } else {
            Err(FrameError::DomainIndexOutOfRange)
        }
    }

    fn clear_sector(&mut self, frame: FrameId) -> Result<(), FrameError> {
        if self.frames_mut().graph_mut().clear_sector(frame) {
            Ok(())
        } else {
            Err(FrameError::UnknownFrame)
        }
    }

    fn clear_domain(&mut self, frame: FrameId) -> Result<(), FrameError> {
        if self.frames_mut().graph_mut().clear_domain(frame) {
            Ok(())
        } else {
            Err(FrameError::UnknownFrame)
        }
    }

    fn attach(
        &mut self,
        packed_handle: u64,
        frame: FrameId,
        position: Position,
        velocity: Vector,
    ) -> Result<(), FrameError> {
        // 0 是失败哨兵；解回 u64::MAX 查不到体，自然返回 `UnknownFrame`。
        let raw = packed_handle.checked_sub(1).unwrap_or(u64::MAX);
        let handle = RigidBodyHandle::from_raw_parts(
            ((raw >> 32) & 0xFFFF_FFFF) as u32,
            (raw & 0xFFFF_FFFF) as u32,
        );
        self.replay_attach(handle, frame, position, velocity)
    }
}

impl FrameRecording {
    /// 从**一帧**的 v3 槽解出帧状态，返回 `(内容, 消耗的槽数)`。
    ///
    /// `slots[0]` 必须是 `body_count`（即**不含** magic 槽），与
    /// `debug_recording_frame` 的返回布局一致：
    ///
    /// ```text
    /// body_count | dt | bodies.. | event_count | events..
    ///            | scope_count | scopes.. | attach_count | attaches..
    ///            | [domain_count | domains..]        ← 仅 v5
    /// ```
    ///
    /// 事件段**总是**有计数槽（`0` = 无），这是 v3 相对 v2 的形状变化：v2 靠
    /// magic 判断「有没有事件段」，v3 靠计数槽。这样同一个解码器能吃
    /// `debug_recording_export` 的帧切片和 `debug_recording_frame` 的读回，
    /// 不必为两种来源写两套游标逻辑（写两套就是两处会漂的地方）。
    ///
    /// **域段只在 v5 出现**，所以调用方必须告诉本函数帧是不是 v5：v4 及更早的帧
    /// 在 attach 段之后就结束了，若在这里无条件再读一个计数槽，会把**下一帧的
    /// magic** 当成域计数。
    pub fn decode_frame_slots(
        slots: &[f64],
        has_domain_section: bool,
    ) -> Result<(Self, usize), ReplayError> {
        let mut cursor = 0usize;
        let take = |cursor: &mut usize, section: &'static str| -> Result<usize, ReplayError> {
            let raw = *slots.get(*cursor).ok_or(ReplayError::Truncated {
                need: *cursor + 1,
                have: slots.len(),
            })?;
            let n = count_slot(raw, section)?;
            *cursor += 1;
            Ok(n)
        };

        let body_count = take(&mut cursor, "body")?;
        let dt = *slots.get(cursor).ok_or(ReplayError::Truncated {
            need: cursor + 1,
            have: slots.len(),
        })?;
        cursor += 1;
        cursor = cursor
            .checked_add(body_count * (1 + LANES_PER_BODY))
            .ok_or(ReplayError::Truncated {
                need: usize::MAX,
                have: slots.len(),
            })?;
        if slots.len() < cursor {
            return Err(ReplayError::Truncated {
                need: cursor,
                have: slots.len(),
            });
        }

        // 事件段：碰撞/接触力事件回放不需要（游标走过去即可），但**跨帧重挂要留下**——
        // 它是「轨迹为什么在这里拐了」的唯一解释，也是宿主校验「我的捕获调用与录制一致」
        // 的依据。
        let event_count = take(&mut cursor, "event")?;
        let events_start = cursor;
        let events_end =
            cursor
                .checked_add(event_count * EVENT_SLOTS)
                .ok_or(ReplayError::Truncated {
                    need: usize::MAX,
                    have: slots.len(),
                })?;
        if slots.len() < events_end {
            return Err(ReplayError::Truncated {
                need: events_end,
                have: slots.len(),
            });
        }
        let mut frame_changes = Vec::new();
        for i in 0..event_count {
            let base = events_start + i * EVENT_SLOTS;
            let kind = id_slot(slots[base], "event")?;
            debug_assert!(matches!(
                kind,
                EVENT_COLLISION_STARTED
                    | EVENT_COLLISION_STOPPED
                    | EVENT_CONTACT_FORCE
                    | EVENT_FRAME_CHANGE
            ));
            if kind == EVENT_FRAME_CHANGE {
                // 槽 1 = 句柄（bits），槽 2 = 新帧 id + 1。
                let packed = slots[base + 1].to_bits();
                let new_frame = id_slot(slots[base + 2], "event")?;
                if new_frame == 0 {
                    return Err(ReplayError::CorruptSlot { section: "event" });
                }
                frame_changes.push(FrameChange {
                    packed_handle: packed,
                    new_frame: FrameId::from_index(new_frame - 1),
                });
            }
        }
        cursor = events_end;

        let scope_count = take(&mut cursor, "scope")?;
        let scope_end =
            cursor
                .checked_add(scope_count * SCOPE_SLOTS)
                .ok_or(ReplayError::Truncated {
                    need: usize::MAX,
                    have: slots.len(),
                })?;
        if slots.len() < scope_end {
            return Err(ReplayError::Truncated {
                need: scope_end,
                have: slots.len(),
            });
        }
        let mut frames = Vec::with_capacity(scope_count);
        for i in 0..scope_count {
            let base = cursor + i * SCOPE_SLOTS;
            frames.push(decode_scope(&slots[base..base + SCOPE_SLOTS])?);
        }
        cursor = scope_end;

        let attach_count = take(&mut cursor, "attach")?;
        let attach_end =
            cursor
                .checked_add(attach_count * ATTACH_SLOTS)
                .ok_or(ReplayError::Truncated {
                    need: usize::MAX,
                    have: slots.len(),
                })?;
        if slots.len() < attach_end {
            return Err(ReplayError::Truncated {
                need: attach_end,
                have: slots.len(),
            });
        }
        let mut attaches = Vec::with_capacity(attach_count);
        for i in 0..attach_count {
            let base = cursor + i * ATTACH_SLOTS;
            attaches.push(decode_attach(&slots[base..base + ATTACH_SLOTS])?);
        }
        cursor = attach_end;

        // v5 域段。只有 v5 帧才有；其余版本到此结束。
        let mut domains = Vec::new();
        if has_domain_section {
            let domain_count = take(&mut cursor, "domain")?;
            let domain_end =
                cursor
                    .checked_add(domain_count * DOMAIN_SLOTS)
                    .ok_or(ReplayError::Truncated {
                        need: usize::MAX,
                        have: slots.len(),
                    })?;
            if slots.len() < domain_end {
                return Err(ReplayError::Truncated {
                    need: domain_end,
                    have: slots.len(),
                });
            }
            for i in 0..domain_count {
                let base = cursor + i * DOMAIN_SLOTS;
                domains.push(decode_domain(&slots[base..base + DOMAIN_SLOTS])?);
            }
            cursor = domain_end;
        }

        Ok((
            Self {
                dt,
                frames,
                attaches,
                domains,
                frame_changes,
            },
            cursor,
        ))
    }
}

/// 解码整段 blob（`debug_recording_export` 的输出）。
///
/// blob 布局：`[frame_count, dropped, 逐帧...]`；每帧
/// `magic | body_count | dt | bodies.. | event_count | events.. |
///  scope_count | scopes.. | attach_count | attaches..`。
///
/// 只接受 `MPSDR03`：v1/v2 帧里没有帧段，从它们「恢复」帧作用域等于凭空造数据。
/// 见 [ADR-0052](../../../docs/adr/0052-recording-v3-frame-scope.md)。
pub fn decode_recording(blob: &[f64]) -> Result<Vec<FrameRecording>, ReplayError> {
    if blob.len() < 2 {
        return Err(ReplayError::Truncated {
            need: 2,
            have: blob.len(),
        });
    }
    let frame_count = count_slot(blob[0], "header")?;
    let mut cursor = 2usize;
    let mut out = Vec::with_capacity(frame_count);
    for _ in 0..frame_count {
        let magic = *blob.get(cursor).ok_or(ReplayError::Truncated {
            need: cursor + 1,
            have: blob.len(),
        })?;
        let magic = magic.to_bits();
        // 接受 v3/v4：两者段布局相同，v4 只是 scope 槽 12..16 带星域区块元数据。
        // 拒绝 v1/v2：它们没有帧段，凭空恢复等于造数据。
        if magic != RECORDING_MAGIC_V3 && magic != RECORDING_MAGIC_V4 && magic != RECORDING_MAGIC_V5
        {
            return Err(ReplayError::NotFrameScopeV3 { magic });
        }
        // magic 之后就是 `decode_frame_slots` 认识的形状。
        let body_start = cursor + 1;
        let tail = blob.get(body_start..).ok_or(ReplayError::Truncated {
            need: body_start + 1,
            have: blob.len(),
        })?;
        let is_v5 = magic == RECORDING_MAGIC_V5;
        let (frame, consumed) = FrameRecording::decode_frame_slots(tail, is_v5)?;
        out.push(frame);
        cursor = body_start + consumed;
    }
    Ok(out)
}

/// 回放需要的世界侧最小接口。
///
/// 用 trait 而不是直接抓 `CosmosWorld`：这样回放逻辑能被纯单元测试驱动，也不需要
/// 在 `mps-cosmos` 里为了回放给 `CosmosWorld` 加一批只有测试用的方法。
pub trait ReplayTarget {
    /// 是否已有该帧。
    fn has_frame(&self, frame: FrameId) -> bool;
    /// 建一个根帧，返回新 id。
    fn add_root(&mut self) -> FrameId;
    /// 在父帧下建子帧。
    fn add_child(&mut self, parent: FrameId, origin: Offset) -> Result<FrameId, FrameError>;
    /// **把帧状态设成录制值**（父相对原点 / 姿态 / 角速度）。
    ///
    /// 这一步不能省：`restore` 的语义是「设成这个状态」，不是「建出来就行」。
    /// 转动帧的 `rotation` 在 `step` 里前进；只建不设会让恢复后的世界停在恒等
    /// 姿态上，续跑的科氏/离心全偏——而且**不报错**，只是数字慢慢分叉。
    fn set_frame_state(
        &mut self,
        frame: FrameId,
        origin: Offset,
        rotation: Rotation,
        angular_velocity: Vector,
    ) -> Result<(), FrameError>;
    /// 把刚体登记到帧下（帧内坐标直接给）。
    ///
    /// `packed_handle` 是 C ABI 编码（含 `+1` 偏移）；实现方用
    /// `crate::ffi::unpack_handle` 解回 `RigidBodyHandle`。
    fn attach(
        &mut self,
        packed_handle: u64,
        frame: FrameId,
        position: Position,
        velocity: Vector,
    ) -> Result<(), FrameError>;

    /// 把帧的**星域区块**元数据设成录制值（[ADR-0055]）。
    ///
    /// 默认实现是 no-op，供不关心区块的回放目标使用；`CosmosWorld` 会覆盖它。
    /// 注意它是**必需**的一步而不是可选优化：不设的话回放后
    /// `Frame::sector()` 消失，宿主按区块加载/卸载就失灵了——而动力学依然逐位
    /// 一致，所以这种缺失**不会让任何数值测试变红**。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    fn set_sector(
        &mut self,
        _frame: FrameId,
        _index: SectorIndex,
        _edge_exp: u32,
    ) -> Result<(), FrameError> {
        Ok(())
    }

    /// 清除帧的**星域区块**元数据。
    ///
    /// 与 [`Self::set_sector`] 成对：录制里「这一帧不是区块」是一个**确定的事实**
    /// （v4/v5 的对应槽写 0.0），不是「没有信息」。只写不清的话，回放结果取决于
    /// 目标世界原有状态——同一份录制喂给空世界和喂给跑过的世界会得到两种身份。
    fn clear_sector(&mut self, _frame: FrameId) -> Result<(), FrameError> {
        Ok(())
    }

    /// 清除帧的**宇宙域**元数据。理由同 [`Self::clear_sector`]。
    fn clear_domain(&mut self, _frame: FrameId) -> Result<(), FrameError> {
        Ok(())
    }

    /// 默认实现是 **no-op**：只关心帧状态的测试替身不该被迫实现域语义。
    ///
    /// 但真实实现（`CosmosWorld`）必须覆盖它——否则回放出来的世界会丢掉域归属，
    /// 而那是静默的（动力学仍然逐位一致）。同一类陷阱在 `set_sector` 上已经踩过
    /// 一次，这条注释是为了不踩第二次。
    ///
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    fn set_domain(
        &mut self,
        _frame: FrameId,
        _index_bytes: [u8; 96],
        _edge_exp: u32,
    ) -> Result<(), FrameError> {
        Ok(())
    }
}

/// 把一帧录制内容还原进 `target`。
///
/// # 三个阶段（顺序不能换）
///
/// 1. **校验拓扑**：帧表按 id 升序，所以父 id 必须小于子 id、且父帧必须在表内。
///    伪造/损坏的父 id 在这里失败，而不是建到一半留下半个世界。
/// 2. **建缺失的帧**（已存在的跳过——回放是「改状态」不是「换世界」）。
/// 3. **把所有帧的状态设成录制值**（含已存在的帧）。漏掉这一步，转动帧会停在
///    旧姿态上继续跑，静默分叉。
///
/// 最后逐体登记帧内权威坐标与**帧内**速度（不是根帧缓存视图）。
pub fn restore_frame<T: ReplayTarget>(
    target: &mut T,
    recording: &FrameRecording,
) -> Result<(), ReplayError> {
    // ---- 1. 校验拓扑 ----
    for (i, f) in recording.frames.iter().enumerate() {
        if i > 0 && recording.frames[i - 1].frame.index() >= f.frame.index() {
            // 帧表必须严格按 id 升序且不重复，否则「父先于子」的推论不成立。
            return Err(ReplayError::FrameGraph(FrameError::UnknownFrame));
        }
        if let Some(parent) = f.parent {
            if parent.index() >= f.frame.index() {
                return Err(ReplayError::FrameGraph(FrameError::UnknownParent));
            }
            if !recording.frames.iter().any(|g| g.frame == parent) {
                return Err(ReplayError::FrameGraph(FrameError::UnknownParent));
            }
        }
    }

    // ---- 2. 建缺失的帧（帧表已按 id 升序 → 一遍过去父一定先建好） ----
    for f in &recording.frames {
        if target.has_frame(f.frame) {
            continue;
        }
        match f.parent {
            None => {
                let id = target.add_root();
                if id != f.frame {
                    return Err(ReplayError::FrameGraph(FrameError::UnknownFrame));
                }
            }
            Some(parent) => {
                // 父相对原点直接来自录制值，不重算。
                let id = target.add_child(parent, f.origin)?;
                if id != f.frame {
                    return Err(ReplayError::FrameGraph(FrameError::UnknownFrame));
                }
            }
        }
    }

    // ---- 3. 把所有帧的状态设成录制值（含已存在的帧） ----
    for f in &recording.frames {
        target.set_frame_state(f.frame, f.origin, f.rotation, f.angular_velocity)?;
        // 区块元数据单独设：它不是「帧的坐标」，而是「帧的身份」。分开设让
        // 「忘了还原身份」这类错误在阅读时显眼，而不是混在一串参数里。
        //
        // **写与清成对**：录制里「这一帧不是区块」是一个确定的事实（对应槽写
        // 0.0），不是「没有信息」。只写不清的话，同一份录制喂给「跑过的世界」
        // 会保留目标原有的区块归属，喂给空世界则没有——回放结果取决于目标状态。
        match f.sector {
            Some((index, edge_exp)) => target.set_sector(f.frame, index, edge_exp)?,
            None => target.clear_sector(f.frame)?,
        }
    }

    // 域归属（v5）：与星域同理，它是**身份**而不是坐标。不还原的话回放出来的
    // 世界动力学依然逐位一致，但 `Frame::domain()` 消失，宿主按域加载/卸载就失灵。
    //
    // `None` 态（域帧但无索引）走 `clear_domain`，**不是**写入全零索引——全零是
    // 一个合法的域号，把它当默认值会让「没有索引」凭空变成「在 (0,0,0) 域」。
    for (bytes, edge_exp, frame) in &recording.domains {
        match bytes {
            Some(b) => target.set_domain(*frame, *b, *edge_exp)?,
            None => target.clear_domain(*frame)?,
        }
    }

    for a in &recording.attaches {
        target.attach(a.packed_handle, a.frame, a.position, a.velocity)?;
    }
    Ok(())
}

/// 把**两段裸槽**（无 blob 头、无 magic）还原进 `target`。
///
/// 这是 C ABI `cosmos_world_restore_frame_slots` 的实现，也是「录下来直接喂回去」
/// 的最短路径：`scopes` / `attaches` 就是
/// [`crate::world::CosmosWorld::encode_frame_recording`] 的输出形状。
///
/// 与 [`decode_recording`] 的区别只在入口形状（这里没有帧头与 magic）；两者最终
/// 都走同一个 [`restore_frame`]，所以行为不会漂。
pub fn restore_from_slots<T: ReplayTarget>(
    target: &mut T,
    scope_slots: &[f64],
    attach_slots: &[f64],
) -> Result<(), ReplayError> {
    if !scope_slots.len().is_multiple_of(SCOPE_SLOTS) {
        return Err(ReplayError::CorruptSlot { section: "scope" });
    }
    if !attach_slots.len().is_multiple_of(ATTACH_SLOTS) {
        return Err(ReplayError::CorruptSlot { section: "attach" });
    }
    // 切成定长数组：`as_chunks` 让「一条 = 12 槽」在类型里就有保证，
    // 免掉 `chunks_exact` 的运行时长度检查（切不整已经在上面拒掉了）。
    let (scope_chunks, _) = scope_slots.as_chunks::<SCOPE_SLOTS>();
    let (attach_chunks, _) = attach_slots.as_chunks::<ATTACH_SLOTS>();
    let mut frames = Vec::with_capacity(scope_chunks.len());
    for chunk in scope_chunks {
        frames.push(decode_scope(chunk)?);
    }
    let mut attaches = Vec::with_capacity(attach_chunks.len());
    for chunk in attach_chunks {
        attaches.push(decode_attach(chunk)?);
    }
    let recording = FrameRecording {
        dt: 0.0,
        frames,
        attaches,
        // 裸槽入口不带域段：域表只存在于整段 blob 里（它按帧 id 关联，
        // 而裸槽入口的调用方通常只关心状态）。
        domains: Vec::new(),
        // 裸槽入口不带事件段：重挂记录只存在于整段 blob 里。
        frame_changes: Vec::new(),
    };
    restore_frame(target, &recording)
}

/// 编译期钉住槽数（`AGENTS.md` 不要在源 crate 写 `#[cfg(test)]`；形状约定用
/// `const` 断言表达）。行为测试在 `crates/mps-test/src/cosmos/frame_replay.rs`。
const _: () = {
    assert!(SCOPE_SLOTS == 16);
    assert!(ATTACH_SLOTS == 8);
    assert!(EVENT_SLOTS == 5);
    assert!(DOMAIN_SLOTS == 27);
};

/// 从**裸域段**恢复帧的宇宙域归属（v5 快捷路径的补丁）。
///
/// 为什么需要这条：`restore_from_slots` 只吃 scope/attach 两段，而域归属在**第三段**
/// 里。它的 C ABI 签名是**已发布**的，加参数即破坏；所以域段走这条独立入口。
///
/// **不调它不会报错**——只是回放出来的世界丢掉 `Frame::domain()`，动力学仍逐位一致。
/// 这正是「快捷路径绕过完整解码」最容易漏的一环：真实录制走 [`decode_recording`]
/// 会带上域表，而「录下来直接喂回去」的宿主必须显式补这一次。
///
/// `domain_slots` 的形状就是 [`crate::world::CosmosWorld::encode_frame_recording`] 的
/// 第三段（每项 [`DOMAIN_SLOTS`] 槽）。
pub fn restore_domains_from_slots<T: ReplayTarget>(
    target: &mut T,
    domain_slots: &[f64],
) -> Result<(), ReplayError> {
    if !domain_slots.len().is_multiple_of(DOMAIN_SLOTS) {
        return Err(ReplayError::CorruptSlot { section: "domain" });
    }
    let (chunks, _) = domain_slots.as_chunks::<DOMAIN_SLOTS>();
    for chunk in chunks {
        let (bytes, edge_exp, frame) = decode_domain(chunk)?;
        match bytes {
            Some(b) => target.set_domain(frame, b, edge_exp)?,
            None => target.clear_domain(frame)?,
        }
    }
    Ok(())
}
