//! `mps-arena` — the shared-memory arena protocol, without a payload.
//!
//! # Why this crate exists
//!
//! The workspace ships two shared-memory arenas. `mps-core`'s
//! (`rapier::shared_arena`) maps rigid-body state — body slots, collider slots,
//! a command ring, an event ring and the force-report regions — and
//! `mps-cosmos`'s (`cosmos::arena`) maps the body slots and command ring of the
//! space simulator. They are the same protocol over two different payloads:
//!
//! ```text
//! one protocol                      two payloads
//! ─────────────────────────────     ───────────────────────────────────────
//! header wire format (magic,        mps-core    144-byte body slot carrying
//!   version, field offsets,                       the rotation, plus a
//!   protocol handshake)                           separate body cold region,
//! SPSC command ring (cmd_write,                   collider slots, event ring,
//!   drain, reset, rejection                       force report regions
//!   counter, overflow behaviour)    mps-cosmos  256-byte body slot carrying a
//! command enum + encode/decode                    coordinate index, no
//! segmented layout (1 GiB                         colliders, no event ring,
//!   segments, up to 1024)                         no cold region
//! ```
//!
//! Historically each crate carried its own copy of all of it. That is how the
//! command ring silently diverged once already: the same host write meant
//! `SetPose` in one arena and `SetVelocity` in the other, so a host driving both
//! executed a different command without an error. Copying the protocol a third
//! time for a third accessor (a `sun.misc.Unsafe` reader) would repeat the
//! mistake with a longer delay.
//!
//! So the machinery lives here, with no physics in it, and each arena crate
//! keeps only its payload: the typed slot writers that read rapier (or cosmos)
//! state, and the `extern "C"` entry points that publish it. A wire-format fix —
//! a new flag bit, a stricter quaternion rule, a different ring-full policy — is
//! one edit in one file, and every arena inherits it.
//!
//! # Dependency direction
//!
//! This crate depends on nothing in the workspace: pure `std` plus atomics, the
//! same rule `mps-gpu-abi` follows. `mps-core` and `mps-cosmos` both depend on
//! it; and a crate that only needs to *describe* or *drive* an arena can depend
//! on it without linking a physics engine.
//!
//! # Per-crate numbers
//!
//! Nothing here hard-codes another crate's layout. The magic, version, strides,
//! capacity caps and segment limits are supplied by the arena crate as an
//! [`ArenaSpec`], because those numbers are published ABI for that crate
//! (`rigid_body.h`, `cosmos.h`) and differ between arenas.
//!
//! # Modules
//!
//! - [`layout`] — the command ring wire format: [`Command`], [`CommandType`]
//!   (numbering, arity, quaternion tolerance), the command-slot field offsets
//!   and the [`ArenaSpec`] parameter block.
//! - [`header`] — the header wire format: field offsets, flag bits, the
//!   command-protocol handshake, and the small fixed regions a host reads
//!   zero-JNI (integration parameters, force summary).
//! - [`segments`] — the segmented (multi-mapping) physical layout: 1 GiB
//!   segments, up to 1024 of them, the segment table and the accessors a host
//!   maps.
//! - [`ring`] — the SPSC command ring (drain, reset, overflow, rejections) and
//!   the event ring.
//! - [`holes`] — the per-body and per-collider slot writers, the joint and body
//!   cold record writers, the handle map that translates an arena index into the
//!   owning crate's handle, and the per-force-type report.
//! - [`publish`] — the record-driven publisher: one exported entry point
//!   (`mps_arena_publish_frame_v1`) that runs a whole publication frame from the
//!   plain body records a host yields through a vtable, so a host built without
//!   the publisher can still have the arena published by this library. The
//!   contract (structs, status codes, symbol name) lives in
//!   [`mps_mode_abi::publish`].
//!
//! # The access-mode bundle entry
//!
//! A deployment may ship this crate as a **shared library next to the host**: the
//! `cdylib` target exports [`mps_arena_mode_descriptor_v1`] (the bundle handshake)
//! and [`mps_arena_publish_frame_v1`] (the record-driven publisher, see
//! [`publish`]), and a host that finds the file reports "arena mode available".
//! Both are the same source as the `rlib` the two payload crates link — nothing is
//! gated on `crate-type` and nothing is feature-gated — so the descriptor always
//! describes the protocol that was compiled in, and the publisher entry always
//! writes the slots of that same protocol.
//!
//! The symbol is named after the mode rather than after the bundle because two
//! mode libraries must be linkable into one binary: `mps-arena` and `mps-unsafe`
//! both contribute an `rlib` to `mps-test`, and a shared global name would make
//! that a multiple definition (`LNK2005`). `mps-unsafe` exports
//! `mps_unsafe_mode_descriptor_v1`, so the two never collide, and the name a host
//! resolved already says which library answered.
//!
//! A host never needs to load this library to use the arena: `mps-core` and
//! `mps-cosmos` link the `rlib` statically. The optional library is what tells a
//! host *which* access path the deployment installed, which is the question the
//! bundle model answers (see `mps-mode-abi`).

pub mod header;
pub mod holes;
pub mod layout;
pub mod publish;
pub mod ring;
pub mod segments;

use std::sync::atomic::{self, AtomicU32, AtomicU64, Ordering};

pub use layout::{ArenaSpec, CMD_ARG_COUNT, Command, CommandType, QUAT_NORM_TOLERANCE};
pub use segments::{LayoutSpec, SegmentDescriptor};

use segments::{Segment, descriptors};

/// A shared-memory arena: one logical address space, several host mappings.
///
/// The header is at offset 0, followed by the body slots, the collider slots,
/// the handle map, the force-report regions, the command and event rings, the
/// joint region and finally the body cold region. Every offset is published in
/// the header, so a host reads them instead of recomputing the layout from
/// capacities. A region the arena does not have (no collider slots, no event
/// ring, no joint region, no body cold region, no force-law diagnostics) occupies
/// no bytes and reports offset 0, which is how a host tells "absent" from
/// "empty".
///
/// The joint region and then the body cold region are laid out **last** on
/// purpose: a payload that starts publishing joints or the rarely-read per-body
/// fields appends bytes at the end of the layout and moves no offset a host
/// already reads.
///
/// # Safety
///
/// The arena pointer is shared with the host (a `DirectByteBuffer`, an FFM
/// `MemorySegment`, or an `Unsafe` accessor). The host reads and writes it
/// concurrently, so all cross-thread access uses atomics and the generation
/// counter protocol; a host that violates the protocol can observe torn data,
/// which is exactly what the generation counters exist to detect.
pub struct Arena {
    /// The wire-format parameters this arena was created with.
    pub(crate) spec: ArenaSpec,
    /// The physical allocations backing the logical arena.
    ///
    /// One segment for every arena that fits in a single host mapping; several
    /// when the logical size exceeds [`ArenaSpec::segment_bytes`]. All
    /// addressing goes through [`Self::at`].
    segments: Vec<Segment>,
    /// One descriptor per segment: where it sits in the logical layout and
    /// which body slots / handle-map entries it holds. Built from the same plan
    /// as `segments`, and what the `segment_*` accessors report to the host.
    descriptors: Vec<SegmentDescriptor>,
    /// Total logical size in bytes (the sum of every segment's length)
    pub(crate) size: usize,
    /// Offset of the body slots from the arena base
    pub(crate) body_slots_offset: usize,
    /// Offset of the collider slots from the arena base (0 = the arena has no
    /// collider slots)
    pub(crate) collider_slots_offset: usize,
    /// Offset of the body handle map from the arena base (0 = disabled)
    pub(crate) body_handle_map_offset: usize,
    /// Offset of the force report from the arena base (0 = absent)
    pub(crate) force_report_offset: usize,
    /// Offset of the integration params region from the arena base (0 = absent)
    pub(crate) integration_params_offset: usize,
    /// Offset of the force summary region from the arena base (0 = absent)
    pub(crate) force_summary_offset: usize,
    /// Offset of the command ring from the arena base
    pub(crate) cmd_ring_offset: usize,
    /// Offset of the event ring from the arena base (0 = the arena has no event
    /// ring)
    pub(crate) event_ring_offset: usize,
    /// Offset of the joint region from the arena base (0 = the arena has no
    /// joint region). The joint region is laid out last, after the event ring.
    pub(crate) joint_slots_offset: usize,
    /// Offset of the body cold region from the arena base (0 = the arena has no
    /// cold region). The cold region is laid out last of all, after the joint
    /// region.
    pub(crate) body_cold_slots_offset: usize,
    /// Max bodies
    pub(crate) max_bodies: u32,
    /// Max colliders
    pub(crate) max_colliders: u32,
    /// Max commands
    pub(crate) max_commands: u32,
    /// Max events
    pub(crate) max_events: u32,
    /// Event ring write index (the engine writes to this)
    pub(crate) event_write: AtomicU32,
    /// Event ring read index (the host reads from this)
    pub(crate) event_read: AtomicU32,
    /// The number of bodies the previous body flush actually wrote (the
    /// "previous active count").  Used to reclaim only `[active .. previous]`
    /// instead of zeroing every slot up to `max_bodies`: see
    /// [`Arena::finish_body_flush`].
    pub(crate) prev_body_active_count: AtomicU32,
    /// Events dropped because the ring was full.  A full ring is a throughput
    /// signal, so it is counted here rather than reported through the error
    /// slot: a successful step must not leave a stale `ERR_CAPACITY` behind.
    pub(crate) dropped_events: AtomicU32,
    /// The number of colliders the previous collider flush actually wrote — the
    /// collider-side counterpart of `prev_body_active_count`.
    pub(crate) prev_collider_active_count: AtomicU32,
    /// The number of joints the previous joint flush actually wrote — the
    /// joint-side counterpart of `prev_body_active_count`.
    pub(crate) prev_joint_active_count: AtomicU32,
    /// The number of body cold records the previous cold flush actually wrote —
    /// the cold-side counterpart of `prev_body_active_count`.
    pub(crate) prev_body_cold_active_count: AtomicU32,
}

// SAFETY: The arena owns its allocations. The host accesses them through
// memory-mapped IO, which is safe as long as the host follows the protocol.
unsafe impl Send for Arena {}
unsafe impl Sync for Arena {}

impl Arena {
    /// Create a new arena with the given capacities.
    ///
    /// Returns `None` when the spec's required regions are not describable (a
    /// zero header size, body slot stride or command slot stride — see
    /// [`ArenaSpec::is_layout_describable`]), when a declared region's stride is
    /// too small to hold one whole record (see **Minimum record widths** below),
    /// when a capacity exceeds the spec's cap, the total size exceeds
    /// [`ArenaSpec::max_total_bytes`], the plan would need more than
    /// [`ArenaSpec::max_segments`] segments, or the allocation fails.
    ///
    /// # Minimum record widths
    ///
    /// Every slot array is written by a fixed-width record writer, so a stride
    /// smaller than the record it addresses makes one slot's write run into the
    /// next slot. The writers assert that only with `debug_assert!`, which is
    /// compiled out of a release build, so the check here is a hard one: a spec
    /// whose declared stride is below the record width is refused with `None`
    /// rather than laid out into slots that cannot hold their own records.
    ///
    /// | region | minimum stride | stated in |
    /// | --- | --- | --- |
    /// | body hot slot | [`header::BODY_SLOT_BYTES`] (144) | `header.rs` |
    /// | body cold record | [`header::BODY_COLD_SLOT_BYTES`] (64) | `header.rs` |
    /// | collider slot | [`header::COLLIDER_SLOT_BYTES`] (96) | `header.rs` |
    /// | joint record | [`header::JOINT_SLOT_BYTES`] (128) | `header.rs` |
    /// | command slot | [`layout::CMD_OFF_ARG0`] + [`CMD_ARG_COUNT`] × [`layout::CMD_ARG_STRIDE`] (64) | `layout.rs` |
    /// | event slot | [`header::EVENT_SLOT_BYTES`] (64) | `header.rs` |
    ///
    /// The body hot slot and the command ring are required regions, so their
    /// stride is always checked. The other four keep the spec's optional-region
    /// rule: a **zero** stride means "this flavour does not have that region" and
    /// stays legal (it lays out no bytes and publishes offset 0), while a
    /// non-zero stride — a claim about the flavour, not about one creation call —
    /// is checked even when the call asks for a zero capacity.
    ///
    /// Four regions are **not** driven by a spec stride, so there is nothing to
    /// check and no way for a spec to under-size them: the force report
    /// (`header::FORCE_REPORT_SLOTS` × `header::FORCE_REPORT_SLOT_SIZE`), the
    /// integration-params block (`header::INTEGRATION_PARAMS_SIZE`), the
    /// force-summary block (`header::FORCE_SUMMARY_SIZE`) and the body handle map
    /// (`segments.rs`'s `HANDLE_ENTRY_BYTES`, 8 bytes per entry) are laid out from
    /// compiled-in constants.
    ///
    /// The same rule governs [`Self::segment_plan`] and
    /// [`Self::segment_plan_with`]: a spec that would be refused here is never
    /// planned there.
    pub fn new(
        spec: ArenaSpec,
        max_bodies: u32,
        max_colliders: u32,
        max_events: u32,
        max_commands: u32,
    ) -> Option<Self> {
        if !spec.is_layout_describable() || !segments::record_widths_fit(&spec) {
            return None;
        }
        if max_bodies > spec.max_bodies
            || max_colliders > spec.max_colliders
            || max_events > spec.max_events
            || max_commands > spec.max_commands
        {
            return None;
        }

        let layout = LayoutSpec::new(spec, max_bodies, max_colliders, max_events, max_commands);
        if layout.total > spec.max_total_bytes {
            return None;
        }

        // Slice the logical layout into host-mappable segments. The plan is a
        // pure function of the capacities and the spec, so a restore rebuilds
        // the same shape.
        let segment_bytes = spec.segment_bytes as usize;
        let max_segments = spec.max_segments as usize;
        let descriptors = descriptors(&layout, segment_bytes, max_segments)?;
        let segments = segments::allocate(&layout, segment_bytes, max_segments)?;

        let arena = Self {
            spec,
            segments,
            descriptors,
            size: layout.total,
            body_slots_offset: layout.body_slots_offset,
            collider_slots_offset: layout.collider_slots_offset,
            body_handle_map_offset: layout.body_handle_map_offset,
            force_report_offset: layout.force_report_offset,
            integration_params_offset: layout.integration_params_offset,
            force_summary_offset: layout.force_summary_offset,
            cmd_ring_offset: layout.cmd_ring_offset,
            event_ring_offset: layout.event_ring_offset,
            joint_slots_offset: layout.joint_slots_offset,
            body_cold_slots_offset: layout.body_cold_slots_offset,
            max_bodies,
            max_colliders,
            max_commands,
            max_events,
            event_write: AtomicU32::new(0),
            event_read: AtomicU32::new(0),
            prev_body_active_count: AtomicU32::new(0),
            prev_collider_active_count: AtomicU32::new(0),
            prev_joint_active_count: AtomicU32::new(0),
            prev_body_cold_active_count: AtomicU32::new(0),
            dropped_events: AtomicU32::new(0),
        };
        arena.init_header();
        // A host that maps `address()` + `size()` as one buffer is only correct
        // while the arena fits in one segment: raise the flag so a segmented
        // arena cannot be mistaken for a single mapping.
        if arena.segment_count() > 1 {
            arena.set_flags(spec.flag_segmented);
        }
        Some(arena)
    }

    /// Plan the segments for a set of capacities without allocating.
    ///
    /// A host calls this to learn the shape of the arena it is about to create
    /// (and may use it to pre-size its mappings); the tests use it to pin the
    /// plan. `None` when a capacity is out of range, the layout is larger than
    /// [`ArenaSpec::max_total_bytes`], or it would need more than
    /// [`ArenaSpec::max_segments`] segments, or when a declared region's stride
    /// is too small to hold one whole record (the same check
    /// [`Self::new`] applies).
    pub fn segment_plan(
        spec: &ArenaSpec,
        max_bodies: u32,
        max_colliders: u32,
        max_events: u32,
        max_commands: u32,
    ) -> Option<Vec<SegmentDescriptor>> {
        Self::segment_plan_with(
            spec,
            max_bodies,
            max_colliders,
            max_events,
            max_commands,
            spec.segment_bytes as u64,
            spec.max_segments,
        )
    }

    /// [`Self::segment_plan`] with an explicit segment size, in bytes.
    ///
    /// The segment size is a parameter (instead of only the shipped 1 GiB
    /// value) so the plan can be exercised at a size that fits a test, and so a
    /// host that needs a different mapping granularity gets the same rule.
    /// `segment_bytes` below 4096 is rejected, and so is a spec whose declared
    /// region stride is too small to hold one whole record — a host must never be
    /// handed a plan for an arena [`Self::new`] would refuse.
    pub fn segment_plan_with(
        spec: &ArenaSpec,
        max_bodies: u32,
        max_colliders: u32,
        max_events: u32,
        max_commands: u32,
        segment_bytes: u64,
        max_segments: u32,
    ) -> Option<Vec<SegmentDescriptor>> {
        if !spec.is_layout_describable()
            || !segments::record_widths_fit(spec)
            || max_bodies > spec.max_bodies
            || max_colliders > spec.max_colliders
            || max_events > spec.max_events
            || max_commands > spec.max_commands
            || segment_bytes < 4096
            || segment_bytes > i32::MAX as u64
            || max_segments == 0
        {
            return None;
        }
        let layout = LayoutSpec::new(*spec, max_bodies, max_colliders, max_events, max_commands);
        if layout.total > spec.max_total_bytes {
            return None;
        }
        descriptors(&layout, segment_bytes as usize, max_segments as usize)
    }

    /// The wire-format parameters this arena was created with.
    pub fn spec(&self) -> ArenaSpec {
        self.spec
    }

    /// Number of body slots this arena holds.
    pub fn max_bodies(&self) -> u32 {
        self.max_bodies
    }

    /// Number of collider slots this arena holds.
    pub fn max_colliders(&self) -> u32 {
        self.max_colliders
    }

    /// Number of event slots in the event ring.
    pub fn max_events(&self) -> u32 {
        self.max_events
    }

    /// Number of command slots in the command ring.
    pub fn max_commands(&self) -> u32 {
        self.max_commands
    }

    /// Whether this arena has collider slots at all.
    ///
    /// A capacity of 0 (or a zero collider slot stride in the spec) means the
    /// arena has none: the region occupies no bytes, the header publishes offset
    /// 0 for it, and the collider writers are inert.
    pub(crate) fn has_collider_slots(&self) -> bool {
        self.max_colliders != 0 && self.spec.collider_slot_stride != 0
    }

    /// Whether this arena has an event ring at all.
    ///
    /// A capacity of 0 (or a zero event slot stride in the spec) means it has
    /// none: an event pushed into such an arena is dropped and counted, exactly
    /// like an event pushed into a full ring, instead of addressing a region
    /// that does not exist.
    pub(crate) fn has_event_ring(&self) -> bool {
        self.max_events != 0 && self.spec.event_slot_stride != 0
    }

    /// Number of joint records this arena reserves (0 = no joint region).
    ///
    /// The joint capacity is a property of the flavour, not of the creation call
    /// — see [`ArenaSpec::max_joints`].
    pub fn max_joints(&self) -> u32 {
        self.spec.max_joints
    }

    /// Whether this arena has a joint region at all.
    ///
    /// A capacity of 0 (or a zero joint slot stride, or a header too small to
    /// carry the words that describe the region) means it has none: the region
    /// occupies no bytes, the header publishes offset 0 for it, and the joint
    /// writers are inert.
    pub(crate) fn has_joint_slots(&self) -> bool {
        self.spec.has_joints() && self.joint_slots_offset != 0
    }

    /// Whether this arena has a body cold region at all.
    ///
    /// A zero cold stride (or a header too small to carry the words that
    /// describe the region, or a zero body capacity — one cold record belongs to
    /// one body slot) means it has none: the region occupies no bytes, the header
    /// publishes offset 0 for it, and the cold writers are inert.
    pub(crate) fn has_body_cold(&self) -> bool {
        self.spec.has_body_cold() && self.body_cold_slots_offset != 0
    }

    // -----------------------------------------------------------------------
    // Frame generation: one counter for the whole slot set
    // -----------------------------------------------------------------------

    /// Open a frame: bump `frame_generation` to **odd** before the first slot
    /// write of the frame.
    ///
    /// # The cross-slot contract
    ///
    /// Each slot keeps its own seqlock generation, which tells a reader that
    /// *that slot* is stable. It cannot tell a reader whether the slots it read
    /// belong to the same step: a reader that chases per-slot generations across
    /// a write can end up with slot 3 from step N and slot 7 from step N+1, both
    /// individually consistent.
    ///
    /// `frame_generation` is the contract on top: the writer makes it odd for
    /// the time it takes to publish every slot of the frame and even again
    /// afterwards, so a reader that
    ///
    /// ```text
    /// before = frame_generation();   // must be even and non-zero
    /// read every slot it needs;
    /// after = frame_generation();    // must equal `before`
    /// ```
    ///
    /// and re-reads on a mismatch (or when `before` was odd) can never mix two
    /// frames. The stores are `SeqCst` and the loads `Acquire`, so the slot
    /// writes cannot become visible before the odd marker or after the even one.
    /// The odd marker is followed by a `SeqCst` fence for the same reason the
    /// per-slot seqlock has one: a store's release half only orders the writes
    /// *before* it, and the slot writes come after it (see
    /// [`crate::holes::publish_slot`]).
    ///
    /// The pair is **self-healing**: `begin_frame` forces the word odd whatever
    /// it currently holds, and `end_frame` forces it back to the next even value.
    /// A writer whose callback panics between the pair — so the close never runs
    /// — does not leave the counter permanently odd (which would make every host
    /// reader retry forever): the next `begin_frame` still marks "writing", and
    /// the next `end_frame` still restores "stable". Nested `begin_frame` calls
    /// therefore do not lock the word either; each pair still costs one even
    /// increment in total.
    ///
    /// Both this and [`Self::end_frame`] are no-ops on an arena whose header is
    /// too small to carry the counter — such an arena keeps the per-slot
    /// seqlocks it always had.
    pub fn begin_frame(&self) {
        if !self.has_frame_header() {
            return;
        }
        let ptr = self.at(header::OFF_FRAME_GENERATION) as *const AtomicU64;
        // `| 1` makes the marker honest even when the pair was mis-sequenced: a
        // second `begin_frame` without an `end_frame` leaves the word odd instead
        // of flipping it back to "stable" while slots are still being written.
        let next = unsafe { (*ptr).load(Ordering::Relaxed) }.wrapping_add(1) | 1;
        unsafe { (*ptr).store(next, Ordering::SeqCst) };
        // Full barrier: the slot writes of this frame are sequenced after the odd
        // marker, and a store's release half alone does not order them behind it.
        atomic::fence(Ordering::SeqCst);
    }

    /// Close a frame: bump `frame_generation` to **even** after the last slot
    /// write of the frame.
    ///
    /// See [`Self::begin_frame`] for the protocol; the pair of calls is the
    /// cross-slot contract, the per-slot generations stay exactly as they were.
    /// `& !1` makes a second close a no-op instead of opening a new frame, so a
    /// close that runs twice never leaves the word odd.
    pub fn end_frame(&self) {
        if !self.has_frame_header() {
            return;
        }
        let ptr = self.at(header::OFF_FRAME_GENERATION) as *const AtomicU64;
        let next = unsafe { (*ptr).load(Ordering::Relaxed) }.wrapping_add(1) & !1;
        // `SeqCst` still carries release ordering: that half is what holds the
        // frame's slot writes in front of the closing marker.
        unsafe { (*ptr).store(next, Ordering::SeqCst) };
    }

    /// The current value of `frame_generation`.
    ///
    /// Even means "no frame is open"; odd means a writer is in the middle of
    /// publishing slots. 0 for an arena without the counter (nothing ever
    /// publishes a frame there).
    pub fn frame_generation(&self) -> u64 {
        if !self.has_frame_header() {
            return 0;
        }
        self.header_u64(header::OFF_FRAME_GENERATION)
    }

    /// Get segment 0's raw pointer (the whole arena when it is not segmented).
    pub fn as_ptr(&self) -> *const u8 {
        self.segments
            .first()
            .map_or(std::ptr::null(), |segment| segment.ptr)
    }

    /// Get the total logical size in bytes, summed over every segment.
    pub fn size(&self) -> usize {
        self.size
    }

    /// Get segment 0's base address as a u64 for C FFI.
    ///
    /// Equal to the whole arena whenever [`Self::segment_count`] is 1. A
    /// segmented arena reports header `flags` bit
    /// [`ArenaSpec::flag_segmented`] and the host has to map every segment
    /// through the `segment_*` accessors instead.
    pub fn address(&self) -> u64 {
        self.segments
            .first()
            .map_or(0, |segment| segment.ptr as u64)
    }
}

// No manual `Drop`: every segment owns (and releases) its own allocation, so
// dropping the `Vec` returns the whole arena, however many segments it spans.

// ---------------------------------------------------------------------------
// The access-mode bundle entry
// ---------------------------------------------------------------------------

/// Version of the symbols published behind [`mps_arena_mode_descriptor_v1`].
///
/// Independent of [`header::CMD_PROTOCOL_VERSION`]: that one numbers the command
/// ring (an arena-to-host wire format), this one numbers the access-mode handshake
/// (a host-to-library contract, `mps-mode-abi`'s
/// [`mps_mode_abi::MODE_ABI_VERSION`] being the outer envelope around it).
pub const MODE_CONTRACT_VERSION: u32 = 1;

/// The descriptor this library publishes when a host probes it as arena mode.
///
/// A `static`, so every call of [`mps_arena_mode_descriptor_v1`] (and of
/// [`mode_descriptor`], its typed Rust twin) hands out the same address and a
/// host may cache it for the process lifetime.
pub static MODE_DESCRIPTOR: mps_mode_abi::ModeDescriptor = mps_mode_abi::descriptor(
    mps_mode_abi::MODE_ARENA,
    MODE_CONTRACT_VERSION,
    mps_mode_abi::MODE_SYMBOLS,
    "arena",
);

/// The address of [`MODE_DESCRIPTOR`], as a plain Rust function.
///
/// The typed accessor for a Rust caller: it is what the exported
/// [`mps_arena_mode_descriptor_v1`] calls, and it answers with the identical
/// pointer, so a test that cannot name a `#[no_mangle]` symbol still reads the
/// descriptor the shipped library would hand out.
pub fn mode_descriptor() -> *const mps_mode_abi::ModeDescriptor {
    &MODE_DESCRIPTOR as *const mps_mode_abi::ModeDescriptor
}

/// The access-mode descriptor: the one symbol this library exports.
///
/// `fn() -> *const ModeDescriptor`, the name recorded in
/// [`mps_mode_abi::ARENA_DESCRIPTOR_SYMBOL`] (and returned by
/// [`mps_mode_abi::descriptor_symbol`] for [`mps_mode_abi::MODE_ARENA`]). A host
/// resolves it, hands the result to [`mps_mode_abi::check_descriptor`] with
/// [`mps_mode_abi::MODE_ARENA`] as the expected mode, and only then believes the
/// library is an arena-mode bundle entry. The pointer is `static` data, so it
/// never dangles and there is no release counterpart.
///
/// The name carries the mode because two mode libraries must be linkable into
/// one binary: this crate and `mps-unsafe` are both linked by `mps-test`, and one
/// shared global name would be a multiple definition. See `mps-mode-abi` for the
/// per-mode symbol table.
///
/// # Why there is no `ffi_guard` here
///
/// The repository rule is that an `extern "C"` entry may not let a panic cross the
/// boundary, and every entry that does work is wrapped in `ffi_guard` for it.
/// This one cannot panic: its body is the address of a `static` that contains no
/// pointer, no allocation and no arithmetic, so the compiler folds it to a single
/// load of a constant — there is no unwind edge to catch, and a `catch_unwind`
/// frame here would only pretend the function does work it does not. That is the
/// documented exemption, not an oversight: the day this entry grows a body, it
/// grows a barrier with it.
#[unsafe(no_mangle)]
pub extern "C" fn mps_arena_mode_descriptor_v1() -> *const mps_mode_abi::ModeDescriptor {
    mode_descriptor()
}
