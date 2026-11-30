//! Shared-memory physics arena for `mps-cosmos` — zero-JNI data access from Java.
//!
//! Forked from `mps-core`'s `shared_arena` (the proven design), trimmed to the
//! needs of the space simulator: **body slots** (Rust→Java readback) and a
//! **command ring** (Java→Rust one-way write).  The collider slots, force
//! report, force summary, event ring and integration-params regions are all
//! `mps-core`-specific (MC body/collider/event/force-law machinery) and are
//! intentionally dropped here — cosmos has no colliders-by-default, no
//! `ForceLawType` registry, no collision events.
//!
//! The layout is *not* identical to `mps-core`'s: cosmos keeps a 128-byte
//! header (so Java-side readers can reuse the same offset table shape) but
//! only populates `body_slots` + `cmd_ring` + `body_handle_map`.  The header
//! magic/version are cosmos-specific (`0x434F534D_4152454E` = "COSMAREN",
//! version 1) so a Java `ByteBuffer` can distinguish a cosmos arena from a
//! core arena at map time and reject a mismatch.
//!
//! ## Synchronization protocol
//!
//! Every `BodySlot` carries a generation counter (seqlock-style): Rust bumps it
//! to odd *before* writing, back to even *after* writing; Java reads
//! `gen_before` → data → `gen_after`, treating `gen_before == gen_after &&
//! even` as a consistent read.  The command ring is SPSC (Java producer, Rust
//! consumer): Java writes a 32-byte slot then bumps `cmd_write` (header offset
//! 44); Rust drains `[0, cmd_write)` at the top of `step` and resets the index
//! to 0.
//!
//! Payload words are stored as atomic integer bit patterns. Java readers must
//! use Acquire/volatile reads for payload words between the two generation
//! reads, preserving the byte layout while preventing torn `f64` values.

use std::alloc::{Layout, alloc_zeroed, dealloc};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/// Magic number identifying a valid cosmos arena: "COSMAREN".
pub const ARENA_MAGIC: u64 = 0x434F534D_4152454E;

/// Current cosmos arena layout version — increment on any layout change.
///
/// 头文件里经 cbindgen `[export] rename` 导出为 **`COSMOS_ARENA_VERSION`**：
/// 与 mps-core `rigid_body.h` 的同名宏（对端已改名 `MPS_ARENA_VERSION`）不再
/// 冲突，宿主可同时 include 两份头而不触发宏重定义。Rust 侧常量名保持
/// `ARENA_VERSION` 不变（mps-test 等既有引用方不受影响）。
pub const ARENA_VERSION: u32 = 3;

/// 一个刚体**所属的两级区块**（星域 + 宇宙域），供 [`SharedArena::flush_all_bodies_with_chunks`]
/// 一次写进 body 槽。
///
/// `sector` 是值（`i128` 便宜、`Copy`）；`domain` 是引用（`DomainEntry` 里是
/// `BigInt`，不能每体每步复制）。两者都是「最近的同级祖先」，`None` = 不在任何
/// 该级区块内。
#[derive(Clone, Copy, Debug, Default)]
pub struct ChunkRef<'a> {
    /// 最近的星域祖先 + 边长指数。
    pub sector: Option<(crate::sector::SectorIndex, u32)>,
    /// 最近的宇宙域祖先（含预编码字节）。
    pub domain: Option<&'a crate::domain::DomainEntry>,
    /// 所属域**已卸载**（[ADR-0056]）：槽位应被清空，宿主因此不为它占内存。
    pub hidden: bool,
}

impl ChunkRef<'_> {
    /// 不在任何区块内（默认路径）。
    pub const EMPTY: Self = Self {
        sector: None,
        domain: None,
        hidden: false,
    };
}

/// Body slot stride (must match Java side exactly).
///
/// v2（[ADR-0055]）在尾部加了 **星域区块索引**：48 字节（3 × 16 字节大端补码）+
/// `edge_exp`（`u32`）+ 对齐填充。96 → 160。
///
/// v3（[ADR-0056]）再加 **宇宙域索引**：96 字节（3 × 32 字节大端补码）+ `edge_exp`。
/// 160 → 256。
///
/// ```text
///   0..8     handle (u64)
///   8..80    pos3 / vel3 / angvel3（9 × f64）
///  80..84    body_type (u32)
///  84..88    sleeping (u32)
///  88..96    user_data (u64)
///  96..112   星域索引 x（i128，16 字节大端补码）
/// 112..128   星域索引 y
/// 128..144   星域索引 z
/// 144..148   sector edge_exp (u32)；u32::MAX = 该体不在任何星域区块内
/// 148..152   domain edge_exp (u32)；u32::MAX = 该体不在任何宇宙域内
/// 152..160   保留（对齐）
/// 160..192   宇宙域索引 x（BigInt 256 位，32 字节大端补码）
/// 192..224   宇宙域索引 y
/// 224..256   宇宙域索引 z
/// ```
///
/// 两级索引都选**大端补码**：Java 侧 `new BigInteger(bytes)` 直接就能读，宿主不需要
/// 任何自定义解码。
///
/// # 为什么域索引是 96 字节而不是可变长
///
/// 域索引是 `BigInt`（无界），但 arena 槽必须定长。取舍与论证见
/// [`crate::domain`]：256 位覆盖 `±2^335 m`，比可观测宇宙大 74 个数量级；
/// 更宽的索引在建帧时就被拒了（[`crate::frames::FrameError::DomainIndexOutOfRange`]），
/// 所以到这一步一定能编码。
///
/// # 为什么记「所属区块」而不只是「所在帧」
///
/// 星域与域都是**区块**：一块空间的所有实体共用同一个格点索引。宿主按区块
/// 加载/卸载、按区块做 LOD 时，需要的正是「这个体属于哪一块」。一个体可能住在
/// 行星帧里（比星域深得多），所以这里记的是**最近的**同级祖先，不是它自己的帧。
///
/// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
/// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
pub const BODY_SLOT_STRIDE: u32 = 256;
/// Command slot stride — 5 × u64 (cmd_type, body_index, a0, a1, a2).
pub const CMD_SLOT_STRIDE: u32 = 40;

/// Header size in bytes.
pub const HEADER_SIZE: usize = 128;

/// Upper bounds for arena capacities — defense against absurd FFI requests.
pub const MAX_ARENA_BODIES: u32 = 1_000_000;
pub const MAX_ARENA_COMMANDS: u32 = 1_000_000;
/// Hard cap on the total arena allocation (256 MiB) — also the Java
/// `ByteBuffer.capacity()` 2 GiB ceiling.  Keep ≤ `i32::MAX`.
pub const MAX_ARENA_TOTAL_BYTES: usize = 256 * 1024 * 1024;

// Header offset table (bytes) — stable ABI, mirrored by the Java side and the
// round-trip tests in `mps-test`.  The full map (including the placeholder
// collider/event fields this arena deliberately keeps at zero) is written down
// in `docs/cosmos-arena.md`.
pub const OFF_BODY_COUNT: usize = 32; // u32: bodies flushed last step
pub const OFF_CMD_WRITE: usize = 44; // u32: SPSC ring write index (Java → Rust)
pub const OFF_BODY_SLOT_BASE: usize = HEADER_SIZE; // body slots start here
/// Header offset (u64) storing the command-ring base offset (dynamic: depends on
/// max_bodies).  Read this at map time instead of recomputing the layout.
pub const OFF_CMD_RING: usize = 96;

// Internal offsets (private to the module).
pub(super) const OFF_BODY_HANDLE_MAP: usize = 64;

/// Body-slot offset of the sector-chunk index (48 bytes: 3 × 16 BE two's complement).
pub const OFF_BODY_SECTOR_INDEX: usize = 96;
/// Body-slot offset of `edge_exp` (`u32`); `u32::MAX` = not inside any sector chunk.
pub const OFF_BODY_SECTOR_EDGE_EXP: usize = 144;
/// Sentinel for [`OFF_BODY_SECTOR_EDGE_EXP`]: the body is not inside any sector chunk.
pub const SECTOR_EDGE_EXP_NONE: u32 = u32::MAX;
/// Body-slot offset of the universe-domain index (96 bytes: 3 × 32 BE two's complement).
pub const OFF_BODY_DOMAIN_INDEX: usize = 160;
/// Body-slot offset of the domain `edge_exp` (`u32`); `u32::MAX` = no enclosing domain.
pub const OFF_BODY_DOMAIN_EDGE_EXP: usize = 148;
/// Sentinel for [`OFF_BODY_DOMAIN_EDGE_EXP`]: the body is not inside any universe domain.
pub const DOMAIN_EDGE_EXP_NONE: u32 = u32::MAX;

// ---------------------------------------------------------------------------
// Arena struct
// ---------------------------------------------------------------------------

/// A shared-memory arena that maps cosmos physics state for zero-copy access.
pub struct SharedArena {
    /// Raw pointer to the allocation.
    pub(super) ptr: *mut u8,
    /// Total size in bytes.
    pub(super) size: usize,
    /// Offset of body slots from ptr.
    pub(super) body_slots_offset: usize,
    /// Offset of body handle map from ptr (0 = disabled).
    pub(super) body_handle_map_offset: usize,
    /// Offset of command ring from ptr.
    pub(super) cmd_ring_offset: usize,
    /// Max bodies.
    pub(super) max_bodies: u32,
    /// Max commands.
    pub(super) max_commands: u32,
    /// 上一帧 `flush_all_bodies` 实际写入的 body 数（尾清零回收用，同 mps-core
    /// `prev_body_active_count` 语义）。
    pub(super) prev_body_active_count: AtomicU32,
}

impl SharedArena {
    /// 该 arena 的 `max_bodies` 容量。
    ///
    /// 世界快照只记**容量**，不记内容：arena 是宿主映射的共享内存（输出通道），
    /// 不是世界状态。冷启动后按同样规格重建一块空 arena 即可，把旧内容拷过去反而
    /// 会让宿主看到属于上个进程的陈旧读数。见 ADR-0058 §8。
    pub fn max_bodies(&self) -> u32 {
        self.max_bodies
    }

    /// 该 arena 的 `max_commands` 容量。
    pub fn max_commands(&self) -> u32 {
        self.max_commands
    }
}

// SAFETY: the arena owns its allocation.  Java accesses it via memory-mapped IO,
// which is safe as long as the Java side follows the protocol (native-order
// `ByteBuffer`, seqlock on body-slot generation).
unsafe impl Send for SharedArena {}
unsafe impl Sync for SharedArena {}

impl SharedArena {
    /// Create a new arena with the given body/command capacities.
    ///
    /// Returns the arena, or `None` if a capacity exceeds `MAX_ARENA_*`, the
    /// total size exceeds `MAX_ARENA_TOTAL_BYTES`, or the allocation fails.
    pub fn new(max_bodies: u32, max_commands: u32) -> Option<Self> {
        if max_bodies == 0
            || max_commands == 0
            || max_bodies > MAX_ARENA_BODIES
            || max_commands > MAX_ARENA_COMMANDS
        {
            return None;
        }

        let body_slots_size = max_bodies as usize * BODY_SLOT_STRIDE as usize;
        let body_handle_map_size = max_bodies as usize * 8; // u64 per body
        let cmd_ring_size = max_commands as usize * CMD_SLOT_STRIDE as usize;

        let total_size = HEADER_SIZE + body_slots_size + body_handle_map_size + cmd_ring_size;
        // Arena is exposed to Java as a `ByteBuffer` whose `capacity()` is `int`,
        // so the total size MUST stay ≤ `Integer.MAX_VALUE` (2 GiB).  The 256 MiB
        // cap already guarantees this, but we assert it explicitly so a future cap
        // bump cannot silently break the Java consumer.
        if total_size > MAX_ARENA_TOTAL_BYTES || total_size > (i32::MAX as usize) {
            return None;
        }

        let layout = Layout::from_size_align(total_size, 64).ok()?;
        let ptr = unsafe { alloc_zeroed(layout) };
        if ptr.is_null() {
            return None;
        }

        let body_slots_offset = HEADER_SIZE;
        let body_handle_map_offset = body_slots_offset + body_slots_size;
        let cmd_ring_offset = body_handle_map_offset + body_handle_map_size;

        unsafe {
            (ptr as *mut u64).write_unaligned(ARENA_MAGIC);
            (ptr.add(8) as *mut u32).write_unaligned(ARENA_VERSION);
            (ptr.add(12) as *mut u32).write_unaligned(0); // flags
            (ptr.add(16) as *mut u32).write_unaligned(max_bodies);
            (ptr.add(20) as *mut u32).write_unaligned(0); // max_colliders (unused)
            (ptr.add(24) as *mut u32).write_unaligned(0); // max_events (unused)
            (ptr.add(28) as *mut u32).write_unaligned(max_commands);
            (ptr.add(32) as *mut u32).write_unaligned(0); // body_count (live)
            (ptr.add(36) as *mut u32).write_unaligned(0); // collider_count (unused)
            (ptr.add(40) as *mut u32).write_unaligned(0); // event_count (unused)
            (ptr.add(44) as *mut u32).write_unaligned(0); // cmd_write (pending count)
            (ptr.add(48) as *mut u32).write_unaligned(BODY_SLOT_STRIDE);
            (ptr.add(52) as *mut u32).write_unaligned(0); // collider_slot_stride (unused)
            (ptr.add(56) as *mut u32).write_unaligned(CMD_SLOT_STRIDE);
            (ptr.add(60) as *mut u32).write_unaligned(0); // event_slot_stride (unused)
            // Region offsets (Java reads these instead of recomputing).
            (ptr.add(OFF_BODY_HANDLE_MAP) as *mut u64)
                .write_unaligned(body_handle_map_offset as u64);
            (ptr.add(OFF_CMD_RING) as *mut u64).write_unaligned(cmd_ring_offset as u64);
            // `body_slots_offset` is always HEADER_SIZE (128); no header slot for it.
        }

        Some(Self {
            ptr,
            size: total_size,
            body_slots_offset,
            body_handle_map_offset,
            cmd_ring_offset,
            max_bodies,
            max_commands,
            prev_body_active_count: AtomicU32::new(0),
        })
    }

    /// Get the raw pointer for passing to Java.
    pub fn as_ptr(&self) -> *const u8 {
        self.ptr
    }

    /// Get the total size in bytes.
    pub fn size(&self) -> usize {
        self.size
    }

    /// Get the base address as a u64 (for `MemorySegment.ofAddress` in Java).
    pub fn address(&self) -> u64 {
        self.ptr as u64
    }

    /// Header u32 accessor. Header fields are shared with Java, so even
    /// metadata reads use an atomic load to avoid a Rust data race with the
    /// producer's `cmd_write` publication.
    pub(super) fn header_u32(&self, offset: usize) -> u32 {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.ptr.add(offset) as *const AtomicU32)).load(Ordering::Acquire) }
    }

    pub(super) fn set_header_u32(&self, offset: usize, value: u32) {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.ptr.add(offset) as *const AtomicU32)).store(value, Ordering::Release) }
    }

    /// Pointer to a body slot.
    pub(super) fn body_slot_ptr(&self, index: u32) -> *mut u8 {
        unsafe {
            self.ptr
                .add(self.body_slots_offset + index as usize * BODY_SLOT_STRIDE as usize)
        }
    }

    /// Flush a single body's state into its arena slot (seqlock generation).
    #[allow(clippy::too_many_arguments)]
    pub(super) fn flush_body(
        &self,
        index: u32,
        pos_x: f64,
        pos_y: f64,
        pos_z: f64,
        vel_x: f64,
        vel_y: f64,
        vel_z: f64,
        angvel_x: f64,
        angvel_y: f64,
        angvel_z: f64,
        body_type: u32,
        sleeping: u32,
        user_data: u64,
        sector: Option<(crate::sector::SectorIndex, u32)>,
        domain: Option<&crate::domain::DomainEntry>,
    ) {
        if index >= self.max_bodies {
            return;
        }
        let slot = self.body_slot_ptr(index);
        unsafe {
            let gen_ptr = &*(slot as *const AtomicU64);
            let current_gen = gen_ptr.load(Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::Release);
            // Payload is written with relaxed atomics. The final even
            // generation Release publishes all preceding stores; readers use
            // Acquire around their seqlock validation.
            (&*(slot.add(8) as *const AtomicU64)).store(pos_x.to_bits(), Ordering::Relaxed);
            (&*(slot.add(16) as *const AtomicU64)).store(pos_y.to_bits(), Ordering::Relaxed);
            (&*(slot.add(24) as *const AtomicU64)).store(pos_z.to_bits(), Ordering::Relaxed);
            (&*(slot.add(32) as *const AtomicU64)).store(vel_x.to_bits(), Ordering::Relaxed);
            (&*(slot.add(40) as *const AtomicU64)).store(vel_y.to_bits(), Ordering::Relaxed);
            (&*(slot.add(48) as *const AtomicU64)).store(vel_z.to_bits(), Ordering::Relaxed);
            (&*(slot.add(56) as *const AtomicU64)).store(angvel_x.to_bits(), Ordering::Relaxed);
            (&*(slot.add(64) as *const AtomicU64)).store(angvel_y.to_bits(), Ordering::Relaxed);
            (&*(slot.add(72) as *const AtomicU64)).store(angvel_z.to_bits(), Ordering::Relaxed);
            (&*(slot.add(80) as *const AtomicU32)).store(body_type, Ordering::Relaxed);
            (&*(slot.add(84) as *const AtomicU32)).store(sleeping, Ordering::Relaxed);
            (&*(slot.add(88) as *const AtomicU64)).store(user_data, Ordering::Relaxed);
            // 星域区块（ADR-0055）：48 字节大端补码 + edge_exp。整块 48 字节不是
            // 原子宽度，所以用两次 16 字节写 + 一次 16 字节写；seqlock 的偶数代
            // Release 才是可见性边界，分几次写不影响读者视角。
            let (bytes, edge_exp) = match sector {
                Some((idx, e)) => (idx.to_bytes(), e),
                None => (
                    [0u8; crate::sector::SECTOR_INDEX_BYTES],
                    SECTOR_EDGE_EXP_NONE,
                ),
            };
            let dst = slot.add(OFF_BODY_SECTOR_INDEX);
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), dst, 16);
            std::ptr::copy_nonoverlapping(bytes.as_ptr().add(16), dst.add(16), 16);
            std::ptr::copy_nonoverlapping(bytes.as_ptr().add(32), dst.add(32), 16);
            (&*(slot.add(OFF_BODY_SECTOR_EDGE_EXP) as *const AtomicU32))
                .store(edge_exp, Ordering::Relaxed);
            // 宇宙域（ADR-0056）：96 字节大端补码 + edge_exp。**编码在建帧时算好**
            // （`DomainEntry`），这里只拷字节——热路径不做 `BigInt` 分配。
            let (domain_bytes, domain_edge_exp) = match domain {
                Some(entry) => (entry.encoded(), entry.edge_exp()),
                None => (
                    &[0u8; crate::domain::DOMAIN_INDEX_BYTES],
                    DOMAIN_EDGE_EXP_NONE,
                ),
            };
            let dst = slot.add(OFF_BODY_DOMAIN_INDEX);
            std::ptr::copy_nonoverlapping(domain_bytes.as_ptr(), dst, 32);
            std::ptr::copy_nonoverlapping(domain_bytes.as_ptr().add(32), dst.add(32), 32);
            std::ptr::copy_nonoverlapping(domain_bytes.as_ptr().add(64), dst.add(64), 32);
            (&*(slot.add(OFF_BODY_DOMAIN_EDGE_EXP) as *const AtomicU32))
                .store(domain_edge_exp, Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(2), Ordering::Release);
        }
    }

    /// Mark a body slot as empty (gen = 0).
    pub(super) fn clear_body_slot(&self, index: u32) {
        if index >= self.max_bodies {
            return;
        }
        let slot = self.body_slot_ptr(index);
        unsafe {
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
    }

    fn write_body_handle(&self, index: u32, handle_raw: u64) {
        if self.body_handle_map_offset == 0 || index >= self.max_bodies {
            return;
        }
        unsafe {
            let slot = self
                .ptr
                .add(self.body_handle_map_offset + index as usize * 8);
            (&*(slot as *const AtomicU64)).store(handle_raw, Ordering::Relaxed);
        }
    }

    /// Flush all body state to the arena (after `step`).  Maps arena index →
    /// body (in insertion order, matching `arena_idx_map`), writes the body
    /// slot, and tail-clears only the `[curr .. prev]` region (M3-style).
    ///
    /// 多线程：体数 ≥ [`FLUSH_PARALLEL_MIN`] 时槽写入阶段按 rayon 并行——每个
    /// body 槽（96B seqlock 域 + handle map 项）互不重叠，逐槽写序列与串行完全
    /// 相同（seqlock 协议按槽独立，Java 读侧语义不变）；header 活跃数与尾部
    /// 清零仍在所有槽写入完成后**串行**执行（顺序依赖：header 是「已写槽数」
    /// 的发布点）。低于阈值走原串行循环（零分配、行为逐位不变）。
    pub fn flush_all_bodies(&self, bodies: &rapier3d::prelude::RigidBodySet) {
        self.flush_all_bodies_with_chunks(bodies, &|_| ChunkRef::EMPTY);
    }

    /// [`Self::flush_all_bodies`] 的变体：额外写每个体**所属的区块**
    /// （星域 [ADR-0055] + 宇宙域 [ADR-0056]）。
    ///
    /// 一次闭包调用同时给出两级区块，而不是两个闭包各走一遍父链：一个体每步要写
    /// 一次槽，走两遍祖先链就是两倍的指针追逐。合并成一次查询，开销不增。
    ///
    /// 为什么是**最近的祖先**而不是它自己的帧：一个体可能住在行星帧里（比星域深
    /// 得多），而宿主按区块加载/卸载要的是「这块空间」，不是「这个体的坐标系」。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    pub fn flush_all_bodies_with_chunks<'a, F>(
        &self,
        bodies: &rapier3d::prelude::RigidBodySet,
        chunk_of: &F,
    ) where
        F: Fn(rapier3d::prelude::RigidBodyHandle) -> ChunkRef<'a> + Sync,
    {
        use rayon::prelude::*;

        // 并行 flush 的体数下限：低于它 seqlock 槽写本身足够便宜，rayon 分片
        // 调度开销不划算。
        const FLUSH_PARALLEL_MIN: usize = 512;

        let total = bodies.len().min(self.max_bodies as usize);
        if total >= FLUSH_PARALLEL_MIN {
            // 先按插入序收集 (arena index, handle)，再并行写各自槽。
            let pairs: Vec<(u32, rapier3d::prelude::RigidBodyHandle)> = bodies
                .iter()
                .take(total)
                .enumerate()
                .map(|(i, hb)| (i as u32, hb.0))
                .collect();
            pairs.par_iter().for_each(|&(index, handle)| {
                self.flush_one_body(bodies, index, handle, chunk_of);
            });
        } else {
            for (index, (handle, _)) in bodies.iter().take(total).enumerate() {
                self.flush_one_body(bodies, index as u32, handle, chunk_of);
            }
        }

        // 槽全部写完后才发布 header 活跃数 + 尾部清零（与串行版的收尾一致；
        // header 是「已写槽数」的发布点，必须在所有槽写入之后）。
        let total_u32 = total as u32;
        self.set_header_u32(32, total_u32);
        let prev = self.prev_body_active_count.load(Ordering::Relaxed);
        if total_u32 < prev {
            for i in total_u32..prev {
                self.clear_body_slot(i);
            }
        }
        self.prev_body_active_count
            .store(total_u32, Ordering::Relaxed);
    }

    /// 把单个 body 的状态写进它的 arena 槽（`flush_all_bodies` 的每体主体，
    /// 串行/并行共用同一段写序列）。
    fn flush_one_body<'a, F>(
        &self,
        bodies: &rapier3d::prelude::RigidBodySet,
        index: u32,
        handle: rapier3d::prelude::RigidBodyHandle,
        chunk_of: &F,
    ) where
        F: Fn(rapier3d::prelude::RigidBodyHandle) -> ChunkRef<'a>,
    {
        // 一次查询拿到两级区块（走一遍父链）：隐藏判定与槽内容共用这一份结果，
        // 不重复遍历。
        let chunk = chunk_of(handle);
        // 所属域已卸载 → 清空槽位（gen = 0）。宿主读侧看到「空槽」，于是这块空间
        // 在 arena 里不占带宽、不占它的镜像内存——这正是「卸载能省空间」的落点。
        // 注意 `body_count` 仍是插入序总数：空洞用 gen=0 表示，不是把后面的槽前移
        // （前移会让句柄↔槽的映射漂移，而那个映射是宿主缓存住的）。
        if chunk.hidden {
            self.clear_body_slot(index);
            self.write_body_handle(index, 0);
            return;
        }
        self.write_body_handle(index, handle.into_raw_parts().0 as u64);
        let Some(body) = bodies.get(handle) else {
            return;
        };
        let pos = body.translation();
        let vel = body.linvel();
        let angvel = body.angvel();
        let body_type = match body.body_type() {
            rapier3d::prelude::RigidBodyType::Dynamic => 0u32,
            rapier3d::prelude::RigidBodyType::Fixed => 1u32,
            rapier3d::prelude::RigidBodyType::KinematicVelocityBased => 2u32,
            rapier3d::prelude::RigidBodyType::KinematicPositionBased => 3u32,
            // Upstream v0.36 soft-body proxy: reported as dynamic, matching
            // `RigidBodyType::is_dynamic`. mps-cosmos never creates soft bodies.
            rapier3d::prelude::RigidBodyType::SoftFrame => 0u32,
        };
        let sleeping = if body.is_sleeping() { 1u32 } else { 0u32 };
        let user_data = (body.user_data & 0xFFFF_FFFF_FFFF_FFFF) as u64;
        self.flush_body(
            index,
            pos.x,
            pos.y,
            pos.z,
            vel.x,
            vel.y,
            vel.z,
            angvel.x,
            angvel.y,
            angvel.z,
            body_type,
            sleeping,
            user_data,
            chunk.sector,
            chunk.domain,
        );
    }

    // -----------------------------------------------------------------------
    // Command ring (Java→Rust)
    // -----------------------------------------------------------------------

    fn cmd_slot_ptr(&self, index: u32) -> *mut u8 {
        let wrapped = index % self.max_commands;
        unsafe {
            self.ptr
                .add(self.cmd_ring_offset + wrapped as usize * CMD_SLOT_STRIDE as usize)
        }
    }

    /// Drain all pending commands from the command ring.
    ///
    /// Returns `Vec<(cmd_type, body_index, arg0, arg1, arg2)>`.  Called at the
    /// top of `step`.  Clamps to `max_commands` so a broken producer cannot
    /// read past the ring; resets `cmd_write` to 0 after draining.
    pub fn drain_commands(&self) -> Vec<(u32, u32, f64, f64, f64)> {
        let mut commands = Vec::new();
        let write = self.header_u32(44).min(self.max_commands);
        for read in 0..write {
            let slot = self.cmd_slot_ptr(read);
            // 命令槽布局（与 `write_command` / Java 侧一致）：5 × u64 —
            // [cmd_type@0, body_index@8, a0@16, a1@24, a2@32]。
            let cmd_type = unsafe { (slot as *const u32).read_unaligned() };
            let body_index = unsafe { (slot.add(8) as *const u32).read_unaligned() };
            let arg0 = unsafe { (slot.add(16) as *const f64).read_unaligned() };
            let arg1 = unsafe { (slot.add(24) as *const f64).read_unaligned() };
            let arg2 = unsafe { (slot.add(32) as *const f64).read_unaligned() };
            commands.push((cmd_type, body_index, arg0, arg1, arg2));
        }
        self.set_header_u32(44, 0);
        commands
    }
}

impl Drop for SharedArena {
    fn drop(&mut self) {
        if !self.ptr.is_null() {
            let layout =
                Layout::from_size_align(self.size, 64).expect("arena layout must be valid");
            unsafe {
                dealloc(self.ptr, layout);
            }
            self.ptr = std::ptr::null_mut();
        }
    }
}

/// Command types understood by the cosmos arena command ring.  Matches the
/// mps-core `CommandType` subset that makes sense for the space sim (forces,
/// torques, velocities, poses, impulses — no collider/event commands).
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandType {
    /// `a0..a2` = force (N) at COM.
    AddForce = 0,
    /// `a0..a2` = torque (N·m).
    AddTorque = 1,
    /// `a0..a2` = linear velocity (m/s).
    SetVelocity = 2,
    /// `a0..a2` = impulse (N·s) at COM.
    ApplyImpulse = 3,
    /// `a0..a2` = angular impulse (N·m·s).
    ApplyTorqueImpulse = 4,
    /// wake the body.
    WakeUp = 5,
    /// put the body to sleep.
    Sleep = 6,
    /// `a0..a2` = axis·angle vector (magnitude = angle rad).
    SetRotation = 7,
    /// `a0..a2` = position; rotation kept.
    SetPose = 8,
    /// `a0` = gravity scale.
    SetGravityScale = 9,
    /// `a0` = linear damping.
    SetLinearDamping = 10,
    /// `a0` = angular damping.
    SetAngularDamping = 11,
}
