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
pub const MPS_COSMOS_MAX_ARENA_BODIES: u32 = 1_000_000;
pub const MPS_COSMOS_MAX_ARENA_COMMANDS: u32 = 1_000_000;
/// Hard cap on the total arena allocation (256 MiB) — also the Java
/// `ByteBuffer.capacity()` 2 GiB ceiling.  Keep ≤ `i32::MAX`.
pub const MPS_COSMOS_MAX_ARENA_TOTAL_BYTES: usize = 256 * 1024 * 1024;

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
        // Arena is exposed to Java as a `ByteBuffer` whose `capacity()` is `int`,
        // so the total size MUST stay ≤ `Integer.MAX_VALUE` (2 GiB).  The 256 MiB
        // cap already guarantees this, but we assert it explicitly so a future cap
        // bump cannot silently break the Java consumer.
        if total_size > MPS_COSMOS_MAX_ARENA_TOTAL_BYTES || total_size > (i32::MAX as usize) {
            return None;
        }

        let layout = Layout::from_size_align(total_size, 64).ok()?;
        let ptr = unsafe { alloc_zeroed(layout) };
        if ptr.is_null() {
            return None;
        }

        let body_slots_offset = MPS_COSMOS_HEADER_SIZE;
        let body_handle_map_offset = body_slots_offset + body_slots_size;
        let cmd_ring_offset = body_handle_map_offset + body_handle_map_size;

        unsafe {
            (ptr as *mut u64).write_unaligned(MPS_COSMOS_ARENA_MAGIC);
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
            (ptr.add(48) as *mut u32).write_unaligned(MPS_COSMOS_BODY_SLOT_STRIDE);
            (ptr.add(52) as *mut u32).write_unaligned(0); // collider_slot_stride (unused)
            (ptr.add(56) as *mut u32).write_unaligned(MPS_COSMOS_CMD_SLOT_STRIDE);
            (ptr.add(60) as *mut u32).write_unaligned(0); // event_slot_stride (unused)
            // Region offsets (Java reads these instead of recomputing).
            (ptr.add(OFF_BODY_HANDLE_MAP) as *mut u64)
                .write_unaligned(body_handle_map_offset as u64);
            (ptr.add(OFF_CMD_RING) as *mut u64).write_unaligned(cmd_ring_offset as u64);
            // `body_slots_offset` is always MPS_COSMOS_HEADER_SIZE (128); no header slot for it.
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

    /// Add `by` to a diagnostic counter in the header and return the new value.
    ///
    /// `Relaxed` matches the event-drop style tallies: the host reads this after
    /// the step, it is not a synchronisation edge.
    pub(super) fn bump_header_u32(&self, offset: usize, by: u32) -> u32 {
        debug_assert_eq!(offset % std::mem::align_of::<AtomicU32>(), 0);
        unsafe {
            (&*(self.ptr.add(offset) as *const AtomicU32)).fetch_add(by, Ordering::Relaxed) + by
        }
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
    /// not cleared by a later successful step.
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
        unsafe {
            self.ptr
                .add(self.body_slots_offset + index as usize * MPS_COSMOS_BODY_SLOT_STRIDE as usize)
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
        unsafe {
            self.ptr
                .add(self.cmd_ring_offset + wrapped as usize * MPS_COSMOS_CMD_SLOT_STRIDE as usize)
        }
    }

    /// Drain all pending commands from the command ring.
    ///
    /// Returns the decoded [`Command`] list.  Called at the top of `step`.
    /// Clamps to `max_commands` so a broken producer cannot read past the ring;
    /// resets `cmd_write` to 0 after draining.
    pub fn drain_commands(&self) -> Vec<Command> {
        let mut commands = Vec::new();
        let write = self.header_u32(OFF_CMD_WRITE).min(self.max_commands);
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
