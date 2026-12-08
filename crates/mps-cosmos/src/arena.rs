//! Shared-memory physics arena for `mps-cosmos` — zero-JNI data access from Java.
//!
//! This module is the **adapter**: the arena protocol itself — the header wire
//! format, the SPSC command ring, the segmented (multi-mapping) layout, the slot
//! bookkeeping and the command table — lives in [`mps_arena`], because the
//! workspace ships two arenas that speak one protocol (`mps-core`'s rigid-body
//! arena and this one).  What stays here is everything cosmos-specific:
//!
//! - the numbers [`ArenaSpec`] needs: the "COSMAREN" magic, layout version 4, the
//!   128-byte header, cosmos's 256-byte body slot, the 1 GiB x 1024 segment
//!   budget and the capacity caps,
//! - the **body-slot payload**: the seqlock writer that appends the body's
//!   containing block (sector index + universe-domain index) to the pose and
//!   velocity block, and the flush loops that read a `RigidBodySet` and the frame
//!   graph,
//! - the C declarations `include/cosmos.h` is generated from (`c_abi`).
//!
//! ```text
//! mps_arena::Arena       protocol: header, command ring, segments, slot
//!   │                    writers, handle map, rejection counters
//!   └── SharedArena      this module: `new` + the cosmos payload
//!         │              (`Deref` forwards the protocol methods, so every
//!         │              existing call site keeps its old shape)
//!         └── world.shared_arena
//! ```
//!
//! The cosmos arena carries **body slots** (Rust→Java readback), a **command
//! ring** (Java→Rust one-way write) and a **body handle map**.  It has no
//! collider slots, no event ring and no force-law diagnostics (force report,
//! integration parameters, force summary), so its [`ArenaSpec`] asks for none of
//! them: every one of those regions has capacity 0 (and stride 0), which
//! `mps-arena` reads as "this region does not exist".  Such a region reserves no
//! bytes and the header publishes offset 0 for it, so the layout here is exactly
//! header + body slots + handle map + command ring — the same layout this crate
//! allocated before the protocol moved into `mps-arena`.  A host reads the
//! command-ring base from the header; a 0 offset means the region is absent.
//!
//! The header magic/version are cosmos-specific (`0x434F534D_4152454E` =
//! "COSMAREN", version 4) so a Java `ByteBuffer` can distinguish a cosmos arena
//! from a core arena at map time and reject a mismatch.
//!
//! ## Synchronization protocol
//!
//! Every body slot carries a generation counter (seqlock-style): Rust bumps it
//! to odd *before* writing, back to even *after* writing; Java reads
//! `gen_before` → data → `gen_after`, treating `gen_before == gen_after &&
//! even` as a consistent read.  The command ring is SPSC (Java producer, Rust
//! consumer): Java writes a 64-byte slot then bumps `cmd_write` (header offset
//! 44); Rust drains `[0, cmd_write)` at the top of `step` and resets the index
//! to 0.
//!
//! Payload words are stored as atomic integer bit patterns. Java readers must
//! use Acquire/volatile reads for payload words between the two generation
//! reads, preserving the byte layout while preventing torn `f64` values.
//!
//! ## Segmentation
//!
//! The logical layout may be backed by several physical allocations
//! ("segments") of at most [`MPS_COSMOS_ARENA_SEGMENT_BYTES`] each, because a
//! host mapping indexes with an `int` and can never exceed `i32::MAX` bytes.
//! `mps_arena::segments` owns both the rule (a segment cut never splits an
//! access unit) and the accessors a host maps: `segment_count()` /
//! `segment_address()` / `segment_size()` / `segment_logical_start()` /
//! `segment_body_base()` / `segment_body_capacity()`.  `address()` + `size()`
//! keep their meaning for the single-segment case.

use std::ops::Deref;

use mps_arena::{ArenaSpec, SegmentDescriptor};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

// The command protocol is owned by `mps-arena`.  These paths are the ones this
// crate published before the extraction, so `world.rs`, `ffi.rs` and the
// `mps-test` mirror keep resolving them unchanged.
pub use mps_arena::layout::{Command, CommandType, QUAT_NORM_TOLERANCE};

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

/// Magic number identifying a valid cosmos arena: "COSMAREN".
pub const MPS_COSMOS_ARENA_MAGIC: u64 = 0x434F534D_4152454E;

/// Current cosmos arena layout version — increment on any layout change.
///
/// In the header cbindgen `[export] rename` exports it as **`COSMOS_ARENA_VERSION`**: it
/// no longer clashes with the same-named macro in mps-core's `rigid_body.h` (that side was renamed to `MPS_ARENA_VERSION`), so
/// a host can include both headers without triggering a macro redefinition. The Rust-side constant name stays
/// `ARENA_VERSION` as it was (existing users such as mps-test are unaffected).
///
/// v4 unified the command ring with mps-core's command protocol v3: the command
/// slot widened from 40 to 64 bytes and `body_index` moved from offset 8 to 4,
/// so a command written by the same host code means the same thing in either
/// arena.
pub const ARENA_VERSION: u32 = 4;

/// The **two-level block** a rigid body belongs to (sector + domain), written into the body slot in one go by
/// [`SharedArena::flush_all_bodies_with_chunks`].
///
/// `sector` is a value (`i128` is cheap and `Copy`); `domain` is a reference (`DomainEntry` holds a
/// `BigInt`, which must not be copied per body per step). Both are "the nearest ancestor of that level", `None` = not inside any
/// block of that level.
#[derive(Clone, Copy, Debug, Default)]
pub struct ChunkRef<'a> {
    /// The nearest sector ancestor + the edge-length exponent.
    pub sector: Option<(crate::sector::SectorIndex, u32)>,
    /// The nearest domain ancestor (including the pre-encoded bytes).
    pub domain: Option<&'a crate::domain::DomainEntry>,
    /// The containing domain is **unloaded**: the slot should be cleared, so the host reserves no memory for it.
    pub hidden: bool,
}

impl ChunkRef<'_> {
    /// Not inside any block (the default path).
    pub const EMPTY: Self = Self {
        sector: None,
        domain: None,
        hidden: false,
    };
}

/// Body slot stride (must match Java side exactly).
///
/// v2 appended the **sector block index** at the tail: 48 bytes (3 × 16 bytes of big-endian two's complement) +
/// `edge_exp` (`u32`) + alignment padding. 96 -> 160.
///
/// v3 added the **domain index** on top: 96 bytes (3 × 32 bytes of big-endian two's complement) + `edge_exp`.
/// 160 → 256.
///
/// ```text
///   0..8     handle (u64)
///   8..80    pos3 / vel3 / angvel3(9 × f64)
///  80..84    body_type (u32)
///  84..88    sleeping (u32)
///  88..96    user_data (u64)
///  96..112   sector index x (i128, 16 bytes of big-endian two's complement)
/// 112..128   sector index y
/// 128..144   sector index z
/// 144..148   sector edge_exp (u32); u32::MAX = the body is in no sector block
/// 148..152   domain edge_exp (u32); u32::MAX = the body is in no domain
/// 152..160   reserved (alignment)
/// 160..192   domain index x (BigInt, 256 bits, 32 bytes of big-endian two's complement)
/// 192..224   domain index y
/// 224..256   domain index z
/// ```
///
/// Both index levels use **big-endian two's complement**: Java's `new BigInteger(bytes)` reads it directly, so the host needs no
/// custom decoding at all.
///
/// # Why the domain index is 96 bytes instead of variable length
///
/// A domain index is a `BigInt` (unbounded), but an arena slot has to be fixed length. The trade-off and its argument are in
/// [`crate::domain`]: 256 bits cover `±2^335 m`, 74 orders of magnitude more than the observable universe;
/// a wider index is already rejected at frame-build time ([`crate::frames::FrameError::DomainIndexOutOfRange`]),
/// so by this point it can always be encoded.
///
/// # Why the "containing block" is recorded and not just "the containing frame"
///
/// Sectors and domains are both **blocks**: every entity in one piece of space shares the same lattice index. When the host
/// loads and unloads by block and does per-block LOD, what it needs is exactly "which block does this body belong to". A body may live in a
/// planet frame (far deeper than a sector), so what is recorded here is the **nearest** ancestor of that level, not its own frame.
///
pub const MPS_COSMOS_BODY_SLOT_STRIDE: u32 = 256;
/// Command slot stride — command protocol v3: 64 bytes, the same field offsets
/// as mps-core's command ring (`cmd_type@0`, `body_index@4`, `a0..a6@8..64`).
pub const MPS_COSMOS_CMD_SLOT_STRIDE: u32 = 64;

/// Byte offset of the `cmd_type` field inside a command slot.
pub const MPS_COSMOS_CMD_OFF_TYPE: u32 = 0;
/// Byte offset of the `body_index` field inside a command slot.
pub const MPS_COSMOS_CMD_OFF_BODY: u32 = 4;
/// Byte offset of `a0`, the first `f64` argument, inside a command slot.
pub const MPS_COSMOS_CMD_OFF_ARG0: u32 = 8;
/// Distance between two consecutive `f64` arguments inside a command slot.
pub const MPS_COSMOS_CMD_ARG_STRIDE: u32 = 8;
/// Number of `f64` arguments a command slot carries.
pub const MPS_COSMOS_CMD_ARG_COUNT: u32 = 7;

/// Command-protocol version this build speaks (shared with mps-core).
///
/// The host declares the version it speaks in header `flags`, shifted left by
/// [`MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT`]; the drain rejects every command with
/// `ERR_UNSUPPORTED` when the declaration is missing or differs.
pub const MPS_COSMOS_CMD_PROTOCOL_VERSION: u32 = 3;
/// Bit offset of the host's protocol declaration inside the header `flags` field.
pub const MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT: u32 = 16;

/// Header size in bytes.
pub const MPS_COSMOS_HEADER_SIZE: usize = 128;

/// Upper bounds for arena capacities — defense against absurd FFI requests.
pub const MPS_COSMOS_MAX_ARENA_BODIES: u32 = 100_000_000;
pub const MPS_COSMOS_MAX_ARENA_COMMANDS: u32 = 100_000_000;
/// Fixed logical block size of one arena segment (1 GiB).
///
/// One host mapping indexes with an `int`, so it can never exceed `i32::MAX`
/// bytes.  A larger arena is split into segments of at most this size.
pub const MPS_COSMOS_ARENA_SEGMENT_BYTES: usize = 1024 * 1024 * 1024;
/// Hard cap on how many segments an arena may be split into (1024 x 1 GiB).
pub const MPS_COSMOS_ARENA_MAX_SEGMENTS: u32 = 1024;
/// Header `flags` bit 0: the arena spans more than one mapping, so the host must
/// use the `cosmos_world_get_shared_arena_segment_*` accessors instead of
/// mapping `address()` + `size()` as one buffer.
pub const MPS_COSMOS_ARENA_FLAG_SEGMENTED: u32 = 1;
/// Hard cap on the total arena allocation, summed over every segment
/// (1024 segments x 1 GiB = 1 TiB).
///
/// Segmentation removed the old fixed 256 MiB ceiling: the real limit is now the
/// segment count times the segment size, and beyond that the allocator itself.
pub const MPS_COSMOS_MAX_ARENA_TOTAL_BYTES: usize = 1024 * 1024 * 1024 * 1024;

// Header offset table (bytes) — stable ABI, mirrored by the Java side and the
// round-trip tests in `mps-test`.  The full map (including the placeholder
// collider/event fields this arena deliberately keeps at zero) is written down
// in this module's header comment and in `mps-core`'s `shared_arena` module
// docs, which describe the same 128-byte header.
pub const OFF_BODY_COUNT: usize = 32; // u32: bodies flushed last step
pub const OFF_CMD_WRITE: usize = 44; // u32: SPSC ring write index (Java → Rust)
pub const OFF_BODY_SLOT_BASE: usize = MPS_COSMOS_HEADER_SIZE; // body slots start here
/// Header offset (u64) storing the command-ring base offset (dynamic: depends on
/// max_bodies).  Read this at map time instead of recomputing the layout.
pub const OFF_CMD_RING: usize = 96;

/// Header offset of `flags`: bits 0..16 are the arena's own flags, bits 16..32
/// carry the command-protocol version declared by the host.
pub const OFF_FLAGS: usize = 12;
/// Header offset of the cumulative rejected-command counter (u32, written by
/// Rust, read by the host).
pub const OFF_CMD_REJECTED: usize = 124;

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
// The per-arena parameters
// ---------------------------------------------------------------------------

/// The numbers `mps-cosmos` publishes to its own C header, in the form the shared
/// machinery consumes.
///
/// `mps-arena` owns the protocol but not the numbers: the magic and the version
/// word are what let a host tell a cosmos arena from a `mps-core` arena at map
/// time, the body slot is cosmos's own 256-byte record (see
/// [`MPS_COSMOS_BODY_SLOT_STRIDE`]), and this arena has no collider slots, no
/// event ring and no force-law diagnostics — so the collider and event strides
/// are 0 and their capacities are 0.  A zero stride/capacity is how the shared
/// layout expresses "that region does not exist": it reserves no bytes and the
/// header publishes offset 0 for it.  Because the three fixed force-law regions
/// follow the collider side, they are absent here too
/// ([`ArenaSpec::has_force_regions`] is false).
const fn arena_spec() -> ArenaSpec {
    ArenaSpec {
        magic: MPS_COSMOS_ARENA_MAGIC,
        version: ARENA_VERSION,
        header_size: MPS_COSMOS_HEADER_SIZE as u32,
        body_slot_stride: MPS_COSMOS_BODY_SLOT_STRIDE,
        collider_slot_stride: 0,
        cmd_slot_stride: MPS_COSMOS_CMD_SLOT_STRIDE,
        event_slot_stride: 0,
        max_bodies: MPS_COSMOS_MAX_ARENA_BODIES,
        max_colliders: 0,
        // This flavour has no collider side at all, and it says so explicitly:
        // the collider slots and the three force-law diagnostics regions are
        // absent, so `has_force_regions()` is false and none of them reserves a
        // byte.
        collider_side: false,
        max_events: 0,
        max_commands: MPS_COSMOS_MAX_ARENA_COMMANDS,
        // A cosmos arena publishes no joints and no frame counter: its header is
        // the 128-byte regional header, so the frame-bearing words do not exist
        // and the joint region reserves no bytes (`has_frame_generation` and
        // `has_joints` are both false, and the header publishes offset 0).
        max_joints: 0,
        joint_slot_stride: 0,
        // No per-body cold region either: this arena publishes the pose block
        // only, so the cold writers are inert and the header stays 128 bytes.
        body_cold_slot_stride: 0,
        segment_bytes: MPS_COSMOS_ARENA_SEGMENT_BYTES as u32,
        max_segments: MPS_COSMOS_ARENA_MAX_SEGMENTS,
        max_total_bytes: MPS_COSMOS_MAX_ARENA_TOTAL_BYTES,
        flag_segmented: MPS_COSMOS_ARENA_FLAG_SEGMENTED,
    }
}

const _: () = {
    // The constants above are published ABI (cbindgen turns them into C macros in
    // `cosmos.h`), so they stay literal here; every one of them is also pinned to
    // the value the shared machinery actually uses, and a mismatch fails the build
    // instead of shipping a header that disagrees with the arena behind it.
    let spec = arena_spec();
    assert!(spec.magic == MPS_COSMOS_ARENA_MAGIC);
    assert!(spec.version == ARENA_VERSION);
    assert!(spec.header_size as usize == MPS_COSMOS_HEADER_SIZE);
    assert!(spec.body_slot_stride == MPS_COSMOS_BODY_SLOT_STRIDE);
    assert!(spec.cmd_slot_stride == MPS_COSMOS_CMD_SLOT_STRIDE);
    assert!(MPS_COSMOS_CMD_ARG_COUNT as usize == mps_arena::CMD_ARG_COUNT);
    assert!(
        MPS_COSMOS_CMD_SLOT_STRIDE as usize
            == mps_arena::layout::CMD_OFF_ARG0
                + mps_arena::CMD_ARG_COUNT * mps_arena::layout::CMD_ARG_STRIDE
    );
    assert!(MPS_COSMOS_CMD_OFF_TYPE as usize == mps_arena::layout::CMD_OFF_TYPE);
    assert!(MPS_COSMOS_CMD_OFF_BODY as usize == mps_arena::layout::CMD_OFF_BODY);
    assert!(MPS_COSMOS_CMD_OFF_ARG0 as usize == mps_arena::layout::CMD_OFF_ARG0);
    assert!(MPS_COSMOS_CMD_ARG_STRIDE as usize == mps_arena::layout::CMD_ARG_STRIDE);
    assert!(MPS_COSMOS_CMD_PROTOCOL_VERSION == mps_arena::header::CMD_PROTOCOL_VERSION);
    assert!(MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT == mps_arena::header::CMD_HOST_PROTOCOL_SHIFT);
    // Every header word a host reads out of a cosmos arena has to be the word the
    // shared header writer actually uses.
    assert!(OFF_FLAGS == mps_arena::header::OFF_FLAGS);
    assert!(OFF_BODY_COUNT == mps_arena::header::OFF_BODY_COUNT);
    assert!(OFF_CMD_WRITE == mps_arena::header::OFF_CMD_WRITE);
    assert!(OFF_CMD_RING == mps_arena::header::OFF_CMD_RING);
    assert!(OFF_CMD_REJECTED == mps_arena::header::OFF_CMD_REJECTED);
    assert!(MPS_COSMOS_HEADER_SIZE >= mps_arena::header::OFF_CMD_REJECTED + 4);
    // The cosmos tail of the body slot has to fit the stride the spec publishes,
    // and its two index blocks may not overlap each other.
    assert!(OFF_BODY_SECTOR_INDEX + crate::sector::SECTOR_INDEX_BYTES <= OFF_BODY_SECTOR_EDGE_EXP);
    assert!(OFF_BODY_DOMAIN_EDGE_EXP + 4 <= OFF_BODY_DOMAIN_INDEX);
    assert!(
        OFF_BODY_DOMAIN_INDEX + crate::domain::DOMAIN_INDEX_BYTES
            <= MPS_COSMOS_BODY_SLOT_STRIDE as usize
    );
    // One host mapping must stay addressable with an `int`.
    assert!(MPS_COSMOS_ARENA_SEGMENT_BYTES <= i32::MAX as usize);
    assert!(spec.segment_bytes as usize == MPS_COSMOS_ARENA_SEGMENT_BYTES);
    assert!(spec.max_total_bytes == MPS_COSMOS_MAX_ARENA_TOTAL_BYTES);
    // The five regions this arena does not have are expressed the way the shared
    // layout reads "none": a zero capacity (and a zero stride for the two slot
    // arrays). They then reserve no bytes and the header publishes offset 0 for
    // them, so this arena's layout stays header + body slots + handle map +
    // command ring. Never publish a fake positive stride for a region the arena
    // does not have — the offset and the size would both lie about it.
    assert!(spec.max_colliders == 0);
    assert!(spec.collider_slot_stride == 0);
    assert!(!spec.collider_side);
    assert!(spec.max_events == 0);
    assert!(spec.event_slot_stride == 0);
    assert!(!spec.has_force_regions());
    // The three regions this arena does have stay required and describable.
    assert!(spec.is_layout_describable());
};

// ---------------------------------------------------------------------------
// Arena struct
// ---------------------------------------------------------------------------

/// A shared-memory arena that maps cosmos physics state for zero-copy access.
///
/// The protocol lives in [`mps_arena::Arena`], which this type wraps: the header,
/// the SPSC command ring, the segment plan and the rejection counters are that
/// crate's, and [`Deref`] forwards every one of those methods, so
/// `arena.address()`, `arena.size()`, `arena.max_bodies()`,
/// `arena.segment_count()` and the rest keep their old call shape.  What is
/// inherent here is the cosmos payload: the 256-byte body-slot writer (pose and
/// velocity plus the body's containing block) and the flush loops that read a
/// `RigidBodySet` and the frame graph.
pub struct SharedArena {
    /// The protocol half: header, rings, segments and slot bookkeeping.
    arena: mps_arena::Arena,
}

impl Deref for SharedArena {
    type Target = mps_arena::Arena;

    fn deref(&self) -> &Self::Target {
        &self.arena
    }
}

impl SharedArena {
    /// Create a new arena with the given body/command capacities.
    ///
    /// Returns the arena, or `None` if either capacity is zero or exceeds
    /// [`MPS_COSMOS_MAX_ARENA_BODIES`] / [`MPS_COSMOS_MAX_ARENA_COMMANDS`], the
    /// total allocation exceeds [`MPS_COSMOS_MAX_ARENA_TOTAL_BYTES`], the plan
    /// would need more than [`MPS_COSMOS_ARENA_MAX_SEGMENTS`] segments, or the
    /// allocation fails.
    pub fn new(max_bodies: u32, max_commands: u32) -> Option<Self> {
        // Zero is refused here rather than in the machinery: the ring address is
        // `index % max_commands`, so an empty ring would be a division by zero.
        if max_bodies == 0 || max_commands == 0 {
            return None;
        }
        mps_arena::Arena::new(arena_spec(), max_bodies, 0, 0, max_commands)
            .map(|arena| Self { arena })
    }

    /// Plan the segments of the arena for a pair of capacities, without
    /// allocating.
    ///
    /// The same rule the creator uses (never split an access unit, never exceed
    /// one segment size), so a host can size its mappings before it creates the
    /// arena.
    pub fn segment_plan(max_bodies: u32, max_commands: u32) -> Option<Vec<SegmentDescriptor>> {
        Self::segment_plan_with(
            max_bodies,
            max_commands,
            MPS_COSMOS_ARENA_SEGMENT_BYTES as u64,
            MPS_COSMOS_ARENA_MAX_SEGMENTS,
        )
    }

    /// [`Self::segment_plan`] with an explicit segment size, in bytes.
    ///
    /// The size is a parameter (instead of only the shipped 1 GiB constant) so
    /// the plan can be exercised at a size that fits a test, and so a host that
    /// needs a different mapping granularity gets the same rule. `segment_bytes`
    /// below 4096 is rejected.
    pub fn segment_plan_with(
        max_bodies: u32,
        max_commands: u32,
        segment_bytes: u64,
        max_segments: u32,
    ) -> Option<Vec<SegmentDescriptor>> {
        if max_bodies == 0 || max_commands == 0 {
            return None;
        }
        mps_arena::Arena::segment_plan_with(
            &arena_spec(),
            max_bodies,
            0,
            0,
            max_commands,
            segment_bytes,
            max_segments,
        )
    }

    /// Drain all pending commands from the command ring (Java -> Rust).
    ///
    /// Same contract as [`mps_arena::Arena::drain_commands`], plus cosmos's
    /// handling of an overrun: a producer that published more commands than the
    /// ring holds overwrote the excess (the ring wraps), so those entries are
    /// unreachable and are counted through the rejected-command counter instead
    /// of vanishing. Without that, a host saw an unchanged `rejected_commands()`
    /// while its own commands were being lost.
    pub fn drain_commands(&self) -> Vec<Command> {
        let pending = self.pending_command_count();
        let capacity = self.max_commands();
        if pending > capacity {
            self.note_rejected_commands(pending - capacity);
        }
        self.arena.drain_commands()
    }
}

// The cosmos payload.  Everything that names a body, a sector or a domain stays
// in this crate; the seqlock protocol, the slot addressing, the handle map and
// the tail reclaim are `mps-arena`'s.
impl SharedArena {
    // The slot is cosmos's 256-byte record, so this writer is not the generic
    // `mps_arena::Arena::flush_body`: the seqlock window has to cover the whole
    // record, including the sector and domain blocks that follow the pose and
    // velocity block every arena shares.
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
        if index >= self.max_bodies() {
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
            // Sector block: 48 bytes of big-endian two's complement + edge_exp. A whole 48-byte block is not
            // an atomic width, so it takes two 16-byte writes plus one more 16-byte write; the even generation of the seqlock
            // Release is the visibility boundary, and splitting the writes does not change what a reader sees.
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
            // Domain: 96 bytes of big-endian two's complement + edge_exp. **The encoding is computed at frame-build time**
            // (`DomainEntry`); here only the bytes are copied - the hot path does no `BigInt` allocation.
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
    /// Flush all body state to the arena (after `step`).  Maps arena index →
    /// body (in insertion order, matching `arena_idx_map`), writes the body
    /// slot, and tail-clears only the `[curr .. prev]` region (M3-style).
    ///
    /// Multi-threading: with a body count ≥ [`FLUSH_PARALLEL_MIN`] the slot-writing phase is parallelised with rayon - every
    /// body slot (96B seqlock area + handle-map entry) is disjoint, and the per-slot write sequence is exactly
    /// the same as the serial one (the seqlock protocol is per slot, so the Java read-side semantics are unchanged); the header active count and the tail
    /// clearing are still done **serially** after all slot writes finish (an ordering dependency: the header is the publication point of
    /// "the number of slots written"). Below the threshold the original serial loop runs (zero allocation, bit-identical behaviour).
    pub fn flush_all_bodies(&self, bodies: &rapier3d::prelude::RigidBodySet) {
        self.flush_all_bodies_with_chunks(bodies, &|_| ChunkRef::EMPTY);
    }

    /// A variant of [`Self::flush_all_bodies`] that additionally writes the **containing block** of every body
    /// (sector + domain).
    ///
    /// One closure call yields both block levels at once instead of two closures each walking the parent chain: a body writes a slot
    /// once per step, and walking the ancestor chain twice means twice the pointer chasing. Merging it into one query adds no cost.
    ///
    /// Why the **nearest ancestor** instead of its own frame: a body may live in a planet frame (far deeper than
    /// a sector), while the host's per-block load and unload wants "this piece of space", not "this body's coordinate system".
    ///
    pub fn flush_all_bodies_with_chunks<'a, F>(
        &self,
        bodies: &rapier3d::prelude::RigidBodySet,
        chunk_of: &F,
    ) where
        F: Fn(rapier3d::prelude::RigidBodyHandle) -> ChunkRef<'a> + Sync,
    {
        use rayon::prelude::*;

        // Lower bound on the body count for a parallel flush: below it the seqlock slot write itself is cheap enough that
        // the rayon sharding overhead is not worth it.
        const FLUSH_PARALLEL_MIN: usize = 512;

        let total = bodies.len().min(self.max_bodies() as usize);
        if total >= FLUSH_PARALLEL_MIN {
            // Collect (arena index, handle) in insertion order first, then write each slot in parallel.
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

        // Only after every slot is written are the header active count and the
        // tail clearing published (the same finish as the serial version; the
        // header is the publication point of "slots written", so it must come
        // after all slot writes). `finish_body_flush` reclaims `[active ..
        // previous]` only, so a steady body count costs no write at all.
        self.finish_body_flush(total as u32);
    }

    /// Write one body's state into its arena slot (the per-body core of `flush_all_bodies`,
    /// shared by the serial and the parallel path).
    fn flush_one_body<'a, F>(
        &self,
        bodies: &rapier3d::prelude::RigidBodySet,
        index: u32,
        handle: rapier3d::prelude::RigidBodyHandle,
        chunk_of: &F,
    ) where
        F: Fn(rapier3d::prelude::RigidBodyHandle) -> ChunkRef<'a>,
    {
        // One query yields both block levels (one walk of the parent chain): the culling decision and the slot contents share this result,
        // so the chain is not traversed twice.
        let chunk = chunk_of(handle);
        // The containing domain is unloaded -> clear the slot (gen = 0). The host's read side sees an "empty slot", so this piece of space
        // costs no arena bandwidth and no mirror memory - which is exactly where "unloading saves space" bites.
        // Note that `body_count` is still the insertion-order total: holes are expressed as gen=0, not by shifting later slots forward
        // (shifting would make the handle-to-slot mapping drift, and the host caches that mapping).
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
}

// ---------------------------------------------------------------------------
// The declarations `include/cosmos.h` publishes
// ---------------------------------------------------------------------------

// cbindgen reads *source text* and does not follow a re-export out of another
// crate, so the command table this crate publishes has to be restated here or
// `enum CommandType`, `#define QUAT_NORM_TOLERANCE` and `#define
// CommandType_MAX` would silently disappear from `include/cosmos.h` — a
// byte-for-byte ABI break for every C host.  This module is a *declaration*, not
// a second implementation: nothing in this crate calls it (the table the arena
// actually drains is `mps-arena`'s, re-exported above), and the assertions at the
// end pin every published number to the canonical value, so a renumbering there
// fails this build instead of shipping a header that disagrees with the arena
// behind it.
//
// The numbering itself is not cosmos's and not mps-core's: both crates read it
// from `mps-arena`, the one shared definition. A wording correction here is
// published in `cosmos.h` as a comment-only diff.
#[allow(dead_code)]
mod c_abi {

    /// Command types understood by the cosmos arena command ring.
    ///
    /// The numbering is [`mps_arena::CommandType`]'s — the one shared definition
    /// both `mps-core` and `mps-cosmos` re-export, so the two crates do not keep
    /// one copy each any more. This enum is only a *declaration* of that table
    /// for cbindgen, which cannot follow a re-export out of another crate; the
    /// assertions at the end of this module pin every discriminant, the slot
    /// stride and the field offsets to the shared values, and `mps-test`'s
    /// `arena_protocol_parity` guard re-checks them at run time.
    #[repr(u32)]
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum CommandType {
        /// `a0..a2` = force (N) at the centre of mass.
        AddForce = 0,
        /// `a0..a2` = torque (N·m).
        AddTorque = 1,
        /// `a0..a2` = linear velocity (m/s).
        SetVelocity = 2,
        /// `a0..a2` = position, `a3..a6` = unit quaternion `(x, y, z, w)`.  An
        /// all-zero quaternion keeps the current rotation (the v2 behaviour).
        SetPose = 3,
        /// `a0..a2` = impulse (N·s) at the centre of mass.
        ApplyImpulse = 4,
        /// `a0..a2` = angular impulse (N·m·s).
        ApplyTorqueImpulse = 5,
        /// Wake the body.  No arguments.
        WakeUp = 6,
        /// Put the body to sleep.  No arguments.
        Sleep = 7,
        /// `a0..a3` = unit quaternion `(x, y, z, w)`.
        SetRotation = 8,
        /// `a0` = gravity scale.
        SetGravityScale = 9,
        /// `a0` = linear damping (>= 0).
        SetLinearDamping = 10,
        /// `a0` = angular damping (>= 0).
        SetAngularDamping = 11,
        /// `a0..a2` = force (N), `a3..a5` = world-space application point.
        AddForceAtPoint = 12,
        /// `a0..a2` = axis scaled by the angle (magnitude = rad); a zero-length
        /// vector sets the identity rotation.
        SetRotationAxisAngle = 13,
        /// `a0..a2` = angular velocity (rad/s).
        SetAngularVelocity = 14,
        /// `a0..a2` = impulse (N·s), `a3..a5` = world-space application point.
        ApplyImpulseAtPoint = 15,
    }

    impl CommandType {
        /// Highest command number this build understands.
        pub const MAX: u32 = CommandType::ApplyImpulseAtPoint as u32;

        /// Decode a raw `cmd_type` field.
        pub const fn from_wire(value: u32) -> Option<Self> {
            Some(match value {
                0 => CommandType::AddForce,
                1 => CommandType::AddTorque,
                2 => CommandType::SetVelocity,
                3 => CommandType::SetPose,
                4 => CommandType::ApplyImpulse,
                5 => CommandType::ApplyTorqueImpulse,
                6 => CommandType::WakeUp,
                7 => CommandType::Sleep,
                8 => CommandType::SetRotation,
                9 => CommandType::SetGravityScale,
                10 => CommandType::SetLinearDamping,
                11 => CommandType::SetAngularDamping,
                12 => CommandType::AddForceAtPoint,
                13 => CommandType::SetRotationAxisAngle,
                14 => CommandType::SetAngularVelocity,
                15 => CommandType::ApplyImpulseAtPoint,
                _ => return None,
            })
        }

        /// Number of `f64` arguments this command consumes.
        pub const fn arg_count(self) -> usize {
            match self {
                CommandType::WakeUp | CommandType::Sleep => 0,
                CommandType::SetGravityScale
                | CommandType::SetLinearDamping
                | CommandType::SetAngularDamping => 1,
                CommandType::SetRotation => 4,
                CommandType::SetPose => 7,
                CommandType::AddForceAtPoint | CommandType::ApplyImpulseAtPoint => 6,
                _ => 3,
            }
        }
    }

    /// Tolerance on `|‖q‖ − 1|` for a quaternion received over the command ring.
    ///
    /// The ring is untrusted cross-process input, so a quaternion that is not
    /// already unit-length is rejected instead of normalised: normalising would
    /// silently accept the protocol-v2 axis-angle form of command 8 (and turn it
    /// into an unrelated orientation).
    pub const QUAT_NORM_TOLERANCE: f64 = 1e-3;

    const _: () = {
        // The mirror is only honest while it says exactly what `mps-arena` says,
        // so every published number is compared with the canonical one at build
        // time. Renumber a command there and this fails here, in the commit that
        // did it.
        const PUBLISHED: [u32; 16] = [
            CommandType::AddForce as u32,
            CommandType::AddTorque as u32,
            CommandType::SetVelocity as u32,
            CommandType::SetPose as u32,
            CommandType::ApplyImpulse as u32,
            CommandType::ApplyTorqueImpulse as u32,
            CommandType::WakeUp as u32,
            CommandType::Sleep as u32,
            CommandType::SetRotation as u32,
            CommandType::SetGravityScale as u32,
            CommandType::SetLinearDamping as u32,
            CommandType::SetAngularDamping as u32,
            CommandType::AddForceAtPoint as u32,
            CommandType::SetRotationAxisAngle as u32,
            CommandType::SetAngularVelocity as u32,
            CommandType::ApplyImpulseAtPoint as u32,
        ];
        const CANONICAL: [u32; 16] = [
            mps_arena::CommandType::AddForce as u32,
            mps_arena::CommandType::AddTorque as u32,
            mps_arena::CommandType::SetVelocity as u32,
            mps_arena::CommandType::SetPose as u32,
            mps_arena::CommandType::ApplyImpulse as u32,
            mps_arena::CommandType::ApplyTorqueImpulse as u32,
            mps_arena::CommandType::WakeUp as u32,
            mps_arena::CommandType::Sleep as u32,
            mps_arena::CommandType::SetRotation as u32,
            mps_arena::CommandType::SetGravityScale as u32,
            mps_arena::CommandType::SetLinearDamping as u32,
            mps_arena::CommandType::SetAngularDamping as u32,
            mps_arena::CommandType::AddForceAtPoint as u32,
            mps_arena::CommandType::SetRotationAxisAngle as u32,
            mps_arena::CommandType::SetAngularVelocity as u32,
            mps_arena::CommandType::ApplyImpulseAtPoint as u32,
        ];
        let mut index = 0;
        while index < PUBLISHED.len() {
            assert!(PUBLISHED[index] == CANONICAL[index]);
            index += 1;
        }
        assert!(CommandType::MAX == mps_arena::CommandType::MAX);
        assert!(QUAT_NORM_TOLERANCE == mps_arena::QUAT_NORM_TOLERANCE);
    };
}
