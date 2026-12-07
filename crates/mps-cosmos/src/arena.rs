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
//!
//! ## Segmentation
//!
//! The logical layout above is unchanged, but it may be backed by several
//! physical allocations ("segments") of at most
//! [`MPS_COSMOS_ARENA_SEGMENT_BYTES`] each, because a host mapping indexes with
//! an `int` and can never exceed `i32::MAX` bytes.  A segment cut never splits
//! an access unit: cuts fall on region boundaries or on a whole multiple of the
//! region's stride, so every body slot, handle-map entry and command slot lies
//! inside exactly one segment.  `segment_count()` / `segment_address()` /
//! `segment_size()` / `segment_logical_start()` / `segment_body_base()` /
//! `segment_body_capacity()` are what the host maps; `address()` + `size()` keep
//! their meaning for the single-segment case.

use std::alloc::{Layout, alloc_zeroed, dealloc};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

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
// Segmentation (one logical layout, several host mappings)
// ---------------------------------------------------------------------------

/// Alignment used for every segment allocation.
const SEGMENT_ALIGN: usize = 64;

/// One contiguous, access-unit-aligned region of the logical arena layout.
///
/// `stride` is the size of the smallest unit read or written as one value: a
/// slot stride for the slot arrays, the whole region length for the header, so
/// a segment cut never splits a value the host reads in one go.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Region {
    offset: usize,
    len: usize,
    stride: usize,
}

/// One physical allocation backing a slice of the logical arena.
struct Segment {
    ptr: *mut u8,
    start: usize,
    len: usize,
}

// SAFETY: a `Segment` is a plain ownership record; the address is only
// dereferenced through `SharedArena::at`, under the arena's own `Send`/`Sync`.
unsafe impl Send for Segment {}
unsafe impl Sync for Segment {}

impl Drop for Segment {
    fn drop(&mut self) {
        if self.ptr.is_null() {
            return;
        }
        let layout = Layout::from_size_align(self.len, SEGMENT_ALIGN)
            .expect("a segment layout was valid when it was allocated");
        unsafe { dealloc(self.ptr, layout) };
        self.ptr = std::ptr::null_mut();
    }
}

/// The segmentation plan: where each segment starts in the logical arena.
///
/// `mps-cosmos` must not depend on `mps-core`, so this mirrors
/// `mps-core`'s `shared_arena::segments::SegmentPlan` instead of importing it;
/// `mps-test` asserts both cut on access-unit boundaries and never exceed one
/// segment size.
struct SegmentPlan {
    starts: Vec<usize>,
    total: usize,
}

impl SegmentPlan {
    /// Build the plan for a contiguous, ordered region list.
    ///
    /// `None` when the plan would need more than `max_segments` segments, or a
    /// region cannot be laid out at all (a stride larger than a whole segment).
    fn plan(regions: &[Region], segment_bytes: usize, max_segments: usize) -> Option<Self> {
        debug_assert!(segment_bytes >= 4096);
        let mut total = 0usize;
        for region in regions {
            debug_assert_eq!(region.offset, total, "regions must be contiguous");
            debug_assert!(region.stride > 0);
            total = region.offset.checked_add(region.len)?;
        }

        let mut starts = vec![0usize];
        for region in regions {
            let mut filled = 0usize;
            while filled < region.len {
                let absolute = region.offset + filled;
                let segment_start = *starts.last().expect("starts is never empty");
                let used = absolute - segment_start;

                if used >= segment_bytes {
                    starts.push(absolute);
                    if starts.len() > max_segments {
                        return None;
                    }
                    continue;
                }

                let available = segment_bytes - used;
                let remaining = region.len - filled;
                if remaining <= available {
                    break;
                }

                let units = available / region.stride;
                if units == 0 {
                    if used == 0 {
                        return None;
                    }
                    starts.push(absolute);
                    if starts.len() > max_segments {
                        return None;
                    }
                    continue;
                }

                filled += units * region.stride;
                starts.push(region.offset + filled);
                if starts.len() > max_segments {
                    return None;
                }
            }
        }

        Some(Self { starts, total })
    }

    fn count(&self) -> usize {
        self.starts.len()
    }

    fn start(&self, index: usize) -> usize {
        self.starts[index]
    }

    fn len(&self, index: usize) -> usize {
        let end = self.starts.get(index + 1).copied().unwrap_or(self.total);
        end - self.starts[index]
    }

    /// The `[base, count)` unit range of `[region_offset, region_offset + region_len)`
    /// that segment `index` holds, or `None` when it holds none of it.
    fn unit_range(
        &self,
        index: usize,
        region_offset: usize,
        region_len: usize,
        stride: usize,
    ) -> Option<(u32, u32)> {
        if index >= self.count() || region_len == 0 {
            return None;
        }
        let segment_start = self.start(index);
        let segment_end = segment_start + self.len(index);
        let region_end = region_offset + region_len;
        let low = segment_start.max(region_offset);
        let high = segment_end.min(region_end);
        if low >= high {
            return None;
        }
        let inside = low - region_offset;
        debug_assert_eq!(
            inside % stride,
            0,
            "a segment cut must fall on an access-unit boundary",
        );
        Some((
            u32::try_from(inside / stride).ok()?,
            u32::try_from((high - low) / stride).ok()?,
        ))
    }
}

/// One segment of the arena, described the way a host maps it.
///
/// `logical_start` + `size` locate the segment inside the layout the header
/// describes; `body_base` + `body_capacity` and `handle_base` + `handle_capacity`
/// say which body slots and handle-map entries it holds.  A segment with no body
/// slot reports `body_base == u32::MAX` and `body_capacity == 0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SegmentDescriptor {
    /// Logical arena offset this segment starts at.
    pub logical_start: u64,
    /// Segment length in bytes.
    pub size: u64,
    /// First body slot (arena index) held by this segment, or `u32::MAX`.
    pub body_base: u32,
    /// Number of body slots held by this segment.
    pub body_capacity: u32,
    /// First body whose handle-map entry this segment holds, or `u32::MAX`.
    pub handle_base: u32,
    /// Number of handle-map entries held by this segment.
    pub handle_capacity: u32,
}

/// Plan the segments of the arena described by `regions` (single source of truth).
fn descriptors(
    regions: &[Region],
    body_slots_offset: usize,
    body_slots_size: usize,
    handle_offset: usize,
    handle_size: usize,
    segment_bytes: usize,
    max_segments: usize,
) -> Option<Vec<SegmentDescriptor>> {
    let plan = SegmentPlan::plan(regions, segment_bytes, max_segments)?;
    let body_stride = MPS_COSMOS_BODY_SLOT_STRIDE as usize;
    let mut out = Vec::with_capacity(plan.count());
    for index in 0..plan.count() {
        let body = plan.unit_range(index, body_slots_offset, body_slots_size, body_stride);
        let handle = plan.unit_range(index, handle_offset, handle_size, 8);
        out.push(SegmentDescriptor {
            logical_start: plan.start(index) as u64,
            size: plan.len(index) as u64,
            body_base: body.map_or(u32::MAX, |(base, _)| base),
            body_capacity: body.map_or(0, |(_, count)| count),
            handle_base: handle.map_or(u32::MAX, |(base, _)| base),
            handle_capacity: handle.map_or(0, |(_, count)| count),
        });
    }
    Some(out)
}

/// Allocate one zeroed block per segment, following the same plan.
fn allocate_segments(
    regions: &[Region],
    segment_bytes: usize,
    max_segments: usize,
) -> Option<Vec<Segment>> {
    let plan = SegmentPlan::plan(regions, segment_bytes, max_segments)?;
    let mut segments: Vec<Segment> = Vec::with_capacity(plan.count());
    for index in 0..plan.count() {
        let len = plan.len(index);
        let layout = Layout::from_size_align(len, SEGMENT_ALIGN).ok()?;
        let ptr = unsafe { alloc_zeroed(layout) };
        if ptr.is_null() {
            return None;
        }
        segments.push(Segment {
            ptr,
            start: plan.start(index),
            len,
        });
    }
    Some(segments)
}
// ---------------------------------------------------------------------------
// Arena struct
// ---------------------------------------------------------------------------

/// A shared-memory arena that maps cosmos physics state for zero-copy access.
pub struct SharedArena {
    /// The physical allocations backing the logical arena.
    segments: Vec<Segment>,
    /// One descriptor per segment: where it sits in the logical layout and which
    /// body slots / handle-map entries it holds. Built from the same plan as
    /// segments, and what the segment_* accessors report to the host.
    descriptors: Vec<SegmentDescriptor>,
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
    /// The number of bodies the previous frame's `flush_all_bodies` actually wrote (used to reclaim the tail, with the same meaning as mps-core's
    /// `prev_body_active_count`).
    pub(super) prev_body_active_count: AtomicU32,
}

impl SharedArena {
    /// The arena's `max_bodies` capacity.
    ///
    /// The world snapshot records the **capacity** only, never the contents: the arena is shared memory mapped by the host (an output channel),
    /// not world state. After a cold start it is enough to rebuild an empty arena of the same shape; copying the old contents over would
    /// instead let the host see stale readings belonging to the previous process. See  §8.
    pub fn max_bodies(&self) -> u32 {
        self.max_bodies
    }

    /// The arena's `max_commands` capacity.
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
    /// total size exceeds `MPS_COSMOS_MAX_ARENA_TOTAL_BYTES`, or the allocation fails.
    pub fn new(max_bodies: u32, max_commands: u32) -> Option<Self> {
        if max_bodies == 0
            || max_commands == 0
            || max_bodies > MPS_COSMOS_MAX_ARENA_BODIES
            || max_commands > MPS_COSMOS_MAX_ARENA_COMMANDS
        {
            return None;
        }

        let body_slots_size = max_bodies as usize * MPS_COSMOS_BODY_SLOT_STRIDE as usize;
        let body_handle_map_size = max_bodies as usize * 8; // u64 per body
        let cmd_ring_size = max_commands as usize * MPS_COSMOS_CMD_SLOT_STRIDE as usize;

        let total_size =
            MPS_COSMOS_HEADER_SIZE + body_slots_size + body_handle_map_size + cmd_ring_size;
        // No mapping may exceed `Integer.MAX_VALUE`, and the plan below keeps
        // every segment at or below `MPS_COSMOS_ARENA_SEGMENT_BYTES`.
        if total_size > MPS_COSMOS_MAX_ARENA_TOTAL_BYTES {
            return None;
        }

        let body_slots_offset = MPS_COSMOS_HEADER_SIZE;
        let body_handle_map_offset = body_slots_offset + body_slots_size;
        let cmd_ring_offset = body_handle_map_offset + body_handle_map_size;

        // Slice the logical layout into host-mappable segments. The plan is a
        // pure function of the capacities, so a restore rebuilds the same shape.
        let regions = [
            Region {
                offset: 0,
                len: MPS_COSMOS_HEADER_SIZE,
                stride: 8,
            },
            Region {
                offset: body_slots_offset,
                len: body_slots_size,
                stride: MPS_COSMOS_BODY_SLOT_STRIDE as usize,
            },
            Region {
                offset: body_handle_map_offset,
                len: body_handle_map_size,
                stride: 8,
            },
            Region {
                offset: cmd_ring_offset,
                len: cmd_ring_size,
                stride: MPS_COSMOS_CMD_SLOT_STRIDE as usize,
            },
        ];
        let descriptors = descriptors(
            &regions,
            body_slots_offset,
            body_slots_size,
            body_handle_map_offset,
            body_handle_map_size,
            MPS_COSMOS_ARENA_SEGMENT_BYTES,
            MPS_COSMOS_ARENA_MAX_SEGMENTS as usize,
        )?;
        let segments = allocate_segments(
            &regions,
            MPS_COSMOS_ARENA_SEGMENT_BYTES,
            MPS_COSMOS_ARENA_MAX_SEGMENTS as usize,
        )?;

        let arena = Self {
            segments,
            descriptors,
            size: total_size,
            body_slots_offset,
            body_handle_map_offset,
            cmd_ring_offset,
            max_bodies,
            max_commands,
            prev_body_active_count: AtomicU32::new(0),
        };
        arena.init_header();
        if arena.segment_count() > 1 {
            let flags = arena.header_u32(OFF_FLAGS);
            arena.set_header_u32(OFF_FLAGS, flags | MPS_COSMOS_ARENA_FLAG_SEGMENTED);
        }
        Some(arena)
    }

    /// Compute the segment plan for a pair of capacities without allocating.
    ///
    /// Each entry is `(logical_start, size)` of one segment, in order. Mirrors
    /// `mps_core::rapier::shared_arena::SharedPhysicsArena::segment_plan`; the
    /// two crates cut on the same rule (never split an access unit, never exceed
    /// one segment size) without depending on each other.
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
        if max_bodies == 0
            || max_commands == 0
            || max_bodies > MPS_COSMOS_MAX_ARENA_BODIES
            || max_commands > MPS_COSMOS_MAX_ARENA_COMMANDS
            || segment_bytes < 4096
            || segment_bytes > i32::MAX as u64
            || max_segments == 0
        {
            return None;
        }
        let body_slots_size = max_bodies as usize * MPS_COSMOS_BODY_SLOT_STRIDE as usize;
        let body_handle_map_size = max_bodies as usize * 8;
        let cmd_ring_size = max_commands as usize * MPS_COSMOS_CMD_SLOT_STRIDE as usize;
        let body_slots_offset = MPS_COSMOS_HEADER_SIZE;
        let body_handle_map_offset = body_slots_offset + body_slots_size;
        let cmd_ring_offset = body_handle_map_offset + body_handle_map_size;
        let regions = [
            Region {
                offset: 0,
                len: MPS_COSMOS_HEADER_SIZE,
                stride: 8,
            },
            Region {
                offset: body_slots_offset,
                len: body_slots_size,
                stride: MPS_COSMOS_BODY_SLOT_STRIDE as usize,
            },
            Region {
                offset: body_handle_map_offset,
                len: body_handle_map_size,
                stride: 8,
            },
            Region {
                offset: cmd_ring_offset,
                len: cmd_ring_size,
                stride: MPS_COSMOS_CMD_SLOT_STRIDE as usize,
            },
        ];
        descriptors(
            &regions,
            body_slots_offset,
            body_slots_size,
            body_handle_map_offset,
            body_handle_map_size,
            segment_bytes as usize,
            max_segments as usize,
        )
    }
    /// Translate a logical offset into a pointer inside the owning segment.
    ///
    /// Single-segment arenas take the direct path, so the hot loops keep the
    /// cost they had before segmentation existed.
    fn at(&self, offset: usize) -> *mut u8 {
        if let [only] = self.segments.as_slice() {
            debug_assert!(offset < only.len, "logical offset outside the arena");
            return unsafe { only.ptr.add(offset) };
        }
        let index = self
            .segments
            .partition_point(|segment| segment.start <= offset)
            - 1;
        let segment = &self.segments[index];
        debug_assert!(
            offset - segment.start < segment.len,
            "logical offset outside the arena",
        );
        unsafe { segment.ptr.add(offset - segment.start) }
    }

    /// Write the static header on a freshly zeroed arena.
    fn init_header(&self) {
        unsafe {
            (self.at(0) as *mut u64).write_unaligned(MPS_COSMOS_ARENA_MAGIC);
            (self.at(8) as *mut u32).write_unaligned(ARENA_VERSION);
            (self.at(12) as *mut u32).write_unaligned(0); // flags
            (self.at(16) as *mut u32).write_unaligned(self.max_bodies);
            (self.at(20) as *mut u32).write_unaligned(0); // max_colliders (unused)
            (self.at(24) as *mut u32).write_unaligned(0); // max_events (unused)
            (self.at(28) as *mut u32).write_unaligned(self.max_commands);
            (self.at(32) as *mut u32).write_unaligned(0); // body_count (live)
            (self.at(36) as *mut u32).write_unaligned(0); // collider_count (unused)
            (self.at(40) as *mut u32).write_unaligned(0); // event_count (unused)
            (self.at(44) as *mut u32).write_unaligned(0); // cmd_write (pending count)
            (self.at(48) as *mut u32).write_unaligned(MPS_COSMOS_BODY_SLOT_STRIDE);
            (self.at(52) as *mut u32).write_unaligned(0); // collider_slot_stride (unused)
            (self.at(56) as *mut u32).write_unaligned(MPS_COSMOS_CMD_SLOT_STRIDE);
            (self.at(60) as *mut u32).write_unaligned(0); // event_slot_stride (unused)
            // Region offsets (Java reads these instead of recomputing).
            (self.at(OFF_BODY_HANDLE_MAP) as *mut u64)
                .write_unaligned(self.body_handle_map_offset as u64);
            (self.at(OFF_CMD_RING) as *mut u64).write_unaligned(self.cmd_ring_offset as u64);
            // `body_slots_offset` is always MPS_COSMOS_HEADER_SIZE (128); no header slot for it.
        }
    }

    /// Describe every segment of this arena (one entry per host mapping).
    pub fn segment_descriptors(&self) -> Vec<SegmentDescriptor> {
        self.descriptors.clone()
    }

    /// Number of physical segments backing this arena.
    pub fn segment_count(&self) -> u32 {
        self.descriptors.len() as u32
    }

    /// Address of segment `index` (0 when out of range).
    pub fn segment_address(&self, index: u32) -> u64 {
        self.segments
            .get(index as usize)
            .map_or(0, |segment| segment.ptr as u64)
    }

    /// Size in bytes of segment `index` (0 when out of range).
    pub fn segment_size(&self, index: u32) -> u64 {
        self.descriptors
            .get(index as usize)
            .map_or(0, |descriptor| descriptor.size)
    }

    /// Logical arena offset segment `index` starts at (0 when out of range).
    pub fn segment_logical_start(&self, index: u32) -> u64 {
        self.descriptors
            .get(index as usize)
            .map_or(0, |descriptor| descriptor.logical_start)
    }

    /// First body slot (arena index) segment `index` holds, or `u32::MAX`.
    pub fn segment_body_base(&self, index: u32) -> u32 {
        self.descriptors
            .get(index as usize)
            .map_or(u32::MAX, |descriptor| descriptor.body_base)
    }

    /// Number of body slots segment `index` holds (0 when it holds none).
    pub fn segment_body_capacity(&self, index: u32) -> u32 {
        self.descriptors
            .get(index as usize)
            .map_or(0, |descriptor| descriptor.body_capacity)
    }

    /// First body whose handle-map entry segment `index` holds, or `u32::MAX`.
    pub fn segment_handle_base(&self, index: u32) -> u32 {
        self.descriptors
            .get(index as usize)
            .map_or(u32::MAX, |descriptor| descriptor.handle_base)
    }

    /// Number of handle-map entries segment `index` holds (0 when none).
    pub fn segment_handle_capacity(&self, index: u32) -> u32 {
        self.descriptors
            .get(index as usize)
            .map_or(0, |descriptor| descriptor.handle_capacity)
    }
    /// Get segment 0's raw pointer (the whole arena when it is not segmented).
    pub fn as_ptr(&self) -> *const u8 {
        self.segments
            .first()
            .map_or(std::ptr::null(), |segment| segment.ptr)
    }

    /// Get the total size in bytes.
    pub fn size(&self) -> usize {
        self.size
    }

    /// Get segment 0's base address as a u64 (for `MemorySegment.ofAddress`).
    ///
    /// Equal to the whole arena whenever [`Self::segment_count`] is 1. A
    /// segmented arena raises header `flags` bit
    /// [`MPS_COSMOS_ARENA_FLAG_SEGMENTED`] and the host maps every segment
    /// through the `segment_*` accessors instead.
    pub fn address(&self) -> u64 {
        self.segments
            .first()
            .map_or(0, |segment| segment.ptr as u64)
    }

    /// Header u32 accessor. Header fields are shared with Java, so even
    /// metadata reads use an atomic load to avoid a Rust data race with the
    /// producer's `cmd_write` publication.
    pub(super) fn header_u32(&self, offset: usize) -> u32 {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU32)).load(Ordering::Acquire) }
    }

    pub(super) fn set_header_u32(&self, offset: usize, value: u32) {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU32)).store(value, Ordering::Release) }
    }

    /// Add `by` to a diagnostic counter in the header and return the new value.
    ///
    /// `Relaxed` matches the event-drop style tallies: the host reads this after
    /// the step, it is not a synchronisation edge.
    pub(super) fn bump_header_u32(&self, offset: usize, by: u32) -> u32 {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe { (&*(self.at(offset) as *const AtomicU32)).fetch_add(by, Ordering::Relaxed) + by }
    }

    /// The command-protocol version the host declared in header `flags`.
    ///
    /// `0` means "the host never declared one".  See
    /// [`MPS_COSMOS_CMD_PROTOCOL_VERSION`].
    pub fn host_protocol(&self) -> u32 {
        self.header_u32(OFF_FLAGS) >> MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT
    }

    /// Commands the drain rejected since the arena was created.
    ///
    /// A rejected command is also reported through the error slot, but only the
    /// first one of a step names a message; this counter covers the rest and is
    /// not cleared by a later successful step. It also covers a producer that
    /// publishes more commands than the ring holds: those entries are unreachable
    /// (the ring wrapped) and are counted here as rejected instead of vanishing.
    pub fn rejected_commands(&self) -> u32 {
        self.header_u32(OFF_CMD_REJECTED)
    }

    /// Number of commands the host has written and not yet had drained.
    pub fn pending_command_count(&self) -> u32 {
        self.header_u32(OFF_CMD_WRITE)
    }

    /// Account for one rejected command.
    pub(super) fn note_rejected_command(&self) {
        self.bump_header_u32(OFF_CMD_REJECTED, 1);
    }

    /// Pointer to a body slot.
    pub(super) fn body_slot_ptr(&self, index: u32) -> *mut u8 {
        self.at(self.body_slots_offset + index as usize * MPS_COSMOS_BODY_SLOT_STRIDE as usize)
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
            let slot = self.at(self.body_handle_map_offset + index as usize * 8);
            (&*(slot as *const AtomicU64)).store(handle_raw, Ordering::Relaxed);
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

        let total = bodies.len().min(self.max_bodies as usize);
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

        // Only after every slot is written are the header active count and the tail clearing published (the same finish as the serial version;
        // the header is the publication point of "slots written", so it must come after all slot writes).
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

    // -----------------------------------------------------------------------
    // Command ring (Java→Rust)
    // -----------------------------------------------------------------------

    fn cmd_slot_ptr(&self, index: u32) -> *mut u8 {
        let wrapped = index % self.max_commands;
        self.at(self.cmd_ring_offset + wrapped as usize * MPS_COSMOS_CMD_SLOT_STRIDE as usize)
    }

    /// Drain all pending commands from the command ring.
    ///
    /// Returns the decoded [`Command`] list.  Called at the top of `step`.
    /// Clamps to `max_commands` so a broken producer cannot read past the ring;
    /// resets `cmd_write` to 0 after draining.
    pub fn drain_commands(&self) -> Vec<Command> {
        let mut commands = Vec::new();
        let published = self.header_u32(OFF_CMD_WRITE);
        let write = published.min(self.max_commands);
        // A producer that published more than `max_commands` has overrun the ring: the extra
        // entries were already overwritten (the ring wraps), so they cannot be read and the
        // reset below discards them for good. They used to disappear without a trace - the
        // host saw an unchanged `rejected_commands()` while its own commands were being lost -
        // so count them through the same counter every other rejection goes through.
        if published > write {
            self.bump_header_u32(OFF_CMD_REJECTED, published - write);
        }
        for read in 0..write {
            let slot = self.cmd_slot_ptr(read);
            // Command slot layout (command protocol v3, shared with mps-core):
            // [cmd_type@0 u32, body_index@4 u32, a0..a6@8..64 f64].
            let cmd_type = unsafe {
                (slot.add(MPS_COSMOS_CMD_OFF_TYPE as usize) as *const u32).read_unaligned()
            };
            let body_index = unsafe {
                (slot.add(MPS_COSMOS_CMD_OFF_BODY as usize) as *const u32).read_unaligned()
            };
            let mut args = [0.0f64; MPS_COSMOS_CMD_ARG_COUNT as usize];
            for (index, arg) in args.iter_mut().enumerate() {
                *arg = unsafe {
                    (slot.add(
                        MPS_COSMOS_CMD_OFF_ARG0 as usize
                            + index * MPS_COSMOS_CMD_ARG_STRIDE as usize,
                    ) as *const f64)
                        .read_unaligned()
                };
            }
            commands.push(Command {
                cmd_type,
                body_index,
                args,
            });
        }
        self.set_header_u32(OFF_CMD_WRITE, 0);
        commands
    }
}

// No manual `Drop`: every segment owns (and releases) its own allocation, so
// dropping the `Vec` returns the whole arena, however many segments it spans.

/// One drained command from the cosmos command ring.
///
/// The wire format is mps-core's command protocol v3: the same 64-byte slot, the
/// same numbering and the same argument layout, so one host writer works against
/// either arena.  `mps-test`'s parity guard fails when the two definitions drift.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    /// Raw `cmd_type` field; kept raw so an unknown command can be reported
    /// instead of being swallowed by a `match` with a catch-all arm.
    pub cmd_type: u32,
    /// Arena index of the target body.
    pub body_index: u32,
    /// `a0..a6` in wire order.
    pub args: [f64; MPS_COSMOS_CMD_ARG_COUNT as usize],
}

impl Command {
    /// `a<offset>..a<offset+2>` as a vector.
    pub fn vec_at(&self, offset: usize) -> [f64; 3] {
        [
            self.args[offset],
            self.args[offset + 1],
            self.args[offset + 2],
        ]
    }

    /// `a<offset>..a<offset+3>` as `(x, y, z, w)`.
    pub fn quat_at(&self, offset: usize) -> [f64; 4] {
        [
            self.args[offset],
            self.args[offset + 1],
            self.args[offset + 2],
            self.args[offset + 3],
        ]
    }

    /// Decode the command type, or `None` for a number this build does not know.
    pub fn kind(&self) -> Option<CommandType> {
        CommandType::from_wire(self.cmd_type)
    }
}

/// Command types understood by the cosmos arena command ring.
///
/// This is mps-core's [`mps_core::rapier::shared_arena::CommandType`] numbering,
/// command for command — the two crates cannot share a definition (`mps-cosmos`
/// must not depend on `mps-core`), so `mps-test`'s `arena_protocol_parity` guard
/// pins every discriminant, the slot stride and the field offsets instead.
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
