//! `mps_unsafe::layout` — the metadata tables of the shared-arena wire format.
//!
//! # One number, one definition
//!
//! Every number in this module has exactly one owner, and this module is never
//! that owner unless the number genuinely has no other home. Two mechanisms
//! enforce it, and which one applies depends on who owns the number:
//!
//! 1. **`mps-arena` owns it.** Then the value here is checked against
//!    `mps-arena`'s by a compile-time assertion at the bottom of this file, so a
//!    wire-format change fails *this* build in the commit that made it. The
//!    value itself is a literal, because cbindgen publishes these constants as C
//!    macros (`#define HEADER_FLAGS_OFFSET 12`) and cbindgen cannot evaluate a
//!    path into another crate — it silently drops the constant, leaving a header
//!    without a header-offset table. `mps-core`'s `shared_arena::c_abi` mirror
//!    restates the same three wire declarations for exactly this reason, and
//!    pins them the same way.
//! 2. **`mps-arena` does not own it.** Then it is a per-arena number that each
//!    payload crate passes in as an [`mps_arena::ArenaSpec`] field — the body
//!    slot layout, and the shipped segment geometry. `mps-arena` never looks
//!    inside a slot, so the layout of one is not its business, and this crate may
//!    not depend on `mps-core` / `mps-cosmos` to ask them. The literals here are
//!    therefore verified from outside, by `mps-test`'s
//!    `unsafe_/layout.rs`: it builds one real arena of each flavour, writes one
//!    body through that crate's own flush path, and asserts the bytes land at the
//!    offsets published here. That is a check the two arena crates cannot make
//!    about themselves, and the only reason this crate has a test mirror at all.
//!
//! Where a value can be *derived* instead of restated, it is: the header widths
//! are pinned to [`core::mem::size_of`] of the word they describe,
//! [`COMMAND_SLOT_STRIDE`] is the same arithmetic `mps-arena` asserts,
//! [`FLAGS_HANDSHAKE`] is composed from [`PROTOCOL_VERSION`] and
//! [`PROTOCOL_SHIFT`], and each body slot's tail length is
//! [`BodySlotLayout::tail_bytes`].
//!
//! # What a body slot contains, and what it does not
//!
//! Both flavours start a slot with the same eight words: the seqlock
//! generation, the position, the linear velocity and the angular velocity
//! ([`BodySlotLayout::generation`], [`pose_x`](BodySlotLayout::pose_x),
//! [`linvel`](BodySlotLayout::linvel), [`angvel`](BodySlotLayout::angvel)), all
//! 8-byte aligned `f64`/`u64` words. Everything after that is the flavour's own
//! tail at [`extra`](BodySlotLayout::extra):
//!
//! ```text
//! mps-core, 96-byte slot           mps-cosmos, 256-byte slot
//! ────────────────────────         ─────────────────────────────────────
//! +0   generation (u64)            +0   generation (u64)
//! +8   pos x/y/z (3 x f64)         +8   pos x/y/z (3 x f64)
//! +32  linvel x/y/z (3 x f64)      +32  linvel x/y/z (3 x f64)
//! +56  angvel x/y/z (3 x f64)      +56  angvel x/y/z (3 x f64)
//! +80  body_type (u32)             +80  body_type (u32)
//! +84  sleeping (u32)              +84  sleeping (u32)
//! +88  user_data (u64)             +88  user_data (u64)
//!      (tail = 16 bytes)           +96  sector index, 3 x 16 bytes BE
//!                                  +144 sector edge_exp (u32)
//!                                  +148 domain edge_exp (u32)
//!                                  +152 reserved (8, alignment)
//!                                  +160 domain index, 3 x 32 bytes BE
//!                                       (tail = 160 bytes)
//! ```
//!
//! **Neither slot publishes a rotation.** The quaternion only travels host to
//! engine, inside a `SetPose` / `SetRotation` command; the engine never writes
//! one back into the slot. [`BodySlotLayout::quat`] therefore holds
//! [`BODY_SLOT_NO_FIELD`] for both flavours instead of a plausible-looking
//! offset, and each tail reaches the stride exactly — there is no gap in the
//! record where a quaternion could be hiding.

// ---------------------------------------------------------------------------
// Header wire format
// ---------------------------------------------------------------------------
//
// Offsets are `mps-arena`'s (`header::OFF_*`), widths are the size of the word
// the header writer stores, and the pin block at the bottom compares every one
// of them with the canonical value.

/// Header offset of the arena magic (`u64`) — identifies the flavour.
pub const HEADER_MAGIC_OFFSET: u32 = 0;
/// Width of the magic word (`u64`).
pub const HEADER_MAGIC_WIDTH: u32 = 8;
/// Header offset of the layout version (`u32`).
pub const HEADER_VERSION_OFFSET: u32 = 8;
/// Width of the layout version (`u32`).
pub const HEADER_VERSION_WIDTH: u32 = 4;
/// Header offset of `flags`: bits 0..16 are the arena's own flags, bits 16..32
/// carry the command-protocol version the host declares.
pub const HEADER_FLAGS_OFFSET: u32 = 12;
/// Width of the `flags` word (`u32`).
pub const HEADER_FLAGS_WIDTH: u32 = 4;
/// Header offset of `max_bodies` (`u32`).
pub const HEADER_MAX_BODIES_OFFSET: u32 = 16;
/// Header offset of `max_colliders` (`u32`).
pub const HEADER_MAX_COLLIDERS_OFFSET: u32 = 20;
/// Header offset of `max_events` (`u32`).
pub const HEADER_MAX_EVENTS_OFFSET: u32 = 24;
/// Header offset of `max_commands` (`u32`).
pub const HEADER_MAX_COMMANDS_OFFSET: u32 = 28;
/// Width of a capacity word (`u32`).
pub const HEADER_CAPACITY_WIDTH: u32 = 4;
/// Header offset of `body_count` (`u32`, bodies the last flush wrote).
pub const HEADER_BODY_COUNT_OFFSET: u32 = 32;
/// Header offset of `collider_count` (`u32`).
pub const HEADER_COLLIDER_COUNT_OFFSET: u32 = 36;
/// Header offset of `event_count` (`u32`, events pending in the event ring).
pub const HEADER_EVENT_COUNT_OFFSET: u32 = 40;
/// Header offset of `cmd_write` (`u32`): the command-ring write index, which
/// doubles as the pending-command count. A host bumps it after writing a slot
/// with a release-ordered store; the engine resets it to 0 after draining.
pub const HEADER_CMD_WRITE_OFFSET: u32 = 44;
/// Width of a counter word (`body_count`, `cmd_write`, ...).
pub const HEADER_COUNTER_WIDTH: u32 = 4;
/// Header offset of `body_slot_stride` (`u32`).
pub const HEADER_BODY_SLOT_STRIDE_OFFSET: u32 = 48;
/// Header offset of `collider_slot_stride` (`u32`).
pub const HEADER_COLLIDER_SLOT_STRIDE_OFFSET: u32 = 52;
/// Header offset of `cmd_slot_stride` (`u32`).
pub const HEADER_CMD_SLOT_STRIDE_OFFSET: u32 = 56;
/// Header offset of `event_slot_stride` (`u32`).
pub const HEADER_EVENT_SLOT_STRIDE_OFFSET: u32 = 60;
/// Width of a stride word (`u32`).
pub const HEADER_STRIDE_WIDTH: u32 = 4;
/// Header offset of `body_handle_map_offset` (`u64`; 0 = the arena has none).
pub const HEADER_BODY_HANDLE_MAP_OFFSET: u32 = 64;
/// Width of a region-offset word (`u64`).
pub const HEADER_REGION_OFFSET_WIDTH: u32 = 8;
/// Header offset of `force_report_offset` (`u64`; 0 = absent).
pub const HEADER_FORCE_REPORT_OFFSET: u32 = 72;
/// Header offset of `integration_params_offset` (`u64`; 0 = absent).
pub const HEADER_INTEGRATION_PARAMS_OFFSET: u32 = 80;
/// Header offset of `force_summary_offset` (`u64`; 0 = absent).
pub const HEADER_FORCE_SUMMARY_OFFSET: u32 = 88;
/// Header offset of `cmd_ring_offset` (`u64`).
pub const HEADER_CMD_RING_OFFSET: u32 = 96;
/// Header offset of `event_ring_offset` (`u64`; 0 = the arena has none).
pub const HEADER_EVENT_RING_OFFSET: u32 = 104;
/// Header offset of `collider_slots_offset` (`u64`; 0 = the arena has none).
pub const HEADER_COLLIDER_SLOTS_OFFSET: u32 = 112;
/// Header offset of `force_law_count` (`u32`).
pub const HEADER_FORCE_LAW_COUNT_OFFSET: u32 = 120;
/// Header offset of `cmd_rejected` (`u32`): cumulative commands the drain threw
/// away, written by the engine and read by the host.
pub const HEADER_CMD_REJECTED_OFFSET: u32 = 124;
/// Header offset of `frame_generation` (`u64`): odd while a frame is being
/// published, even when it is closed. Only an arena that publishes the
/// frame-bearing header has this word (see [`FRAME_HEADER_BYTES`]); the same
/// offset is the first body slot of an arena that stops at
/// [`HEADER_BYTES`].
pub const HEADER_FRAME_GENERATION_OFFSET: u32 = 128;
/// Header offset of `joint_count` (`u32`): joint records the last flush wrote.
pub const HEADER_JOINT_COUNT_OFFSET: u32 = 136;
/// Header offset of `joint_slot_stride` (`u32`): bytes per joint record.
pub const HEADER_JOINT_SLOT_STRIDE_OFFSET: u32 = 140;
/// Header offset of `joint_slots` (`u64`; 0 = the arena has no joint region).
pub const HEADER_JOINT_SLOTS_OFFSET: u32 = 144;
/// Header offset of `body_slots` (`u64`): the byte offset of the first body slot
/// from the arena base.
///
/// A host reads the body-slot base here instead of deriving it from a header
/// size it remembers. That derivation is exactly what broke when the
/// rigid-body header grew from 128 to 160 bytes: the base moved, the host kept
/// its literal, and every slot was read 32 bytes off with no error anywhere.
///
/// Only an arena that publishes the frame-bearing header has this word; a legacy
/// 128-byte-header arena ([`HEADER_BYTES`]) publishes none, and its body slots
/// start right after its header.
pub const HEADER_BODY_SLOTS_OFFSET: u32 = 152;

/// Bytes of the **regional** header: every word a host needs to find the rings
/// and the rejected-command counter, and the header size of the narrower shipped
/// flavour (`mps-cosmos`).
///
/// This is only the *legacy* body-slot base: an arena that publishes the
/// frame-bearing header states its base at [`HEADER_BODY_SLOTS_OFFSET`] instead,
/// because "the slots start at the header size" stopped being derivable once the
/// two shipped headers stopped being the same width.
pub const HEADER_BYTES: u32 = 128;

/// Bytes of the **frame-bearing** header: the regional header plus
/// `frame_generation`, `joint_count`, `joint_slot_stride`, `joint_slots` and
/// `body_slots` — the published body-slot base.
///
/// A word at an offset `>=` the arena's own header size does not exist, so a
/// host that mapped a 128-byte-header arena must not read past
/// [`HEADER_BYTES`]. An arena that publishes this header publishes its
/// body-slot base too, and that base is this number.
pub const FRAME_HEADER_BYTES: u32 = 160;

/// Bytes of header before the first body slot in the rigid-body flavour
/// (`mps-core`, arena version 4): the 160-byte frame-bearing header, which is the
/// same number the header publishes at [`HEADER_BODY_SLOTS_OFFSET`].
pub const CORE_HEADER_BYTES: u32 = 160;

/// The header table in layout order, as `(offset, width)` pairs.
///
/// The mirror test walks it to prove the header offsets are strictly increasing
/// and never overlap; keeping the list here (instead of re-deriving it in the
/// test) means a new header word cannot be added without appearing in it. It is
/// deliberately not exported to C: a C host reads the individual macros.
pub const HEADER_WORDS: [(u32, u32); 29] = [
    (HEADER_MAGIC_OFFSET, HEADER_MAGIC_WIDTH),
    (HEADER_VERSION_OFFSET, HEADER_VERSION_WIDTH),
    (HEADER_FLAGS_OFFSET, HEADER_FLAGS_WIDTH),
    (HEADER_MAX_BODIES_OFFSET, HEADER_CAPACITY_WIDTH),
    (HEADER_MAX_COLLIDERS_OFFSET, HEADER_CAPACITY_WIDTH),
    (HEADER_MAX_EVENTS_OFFSET, HEADER_CAPACITY_WIDTH),
    (HEADER_MAX_COMMANDS_OFFSET, HEADER_CAPACITY_WIDTH),
    (HEADER_BODY_COUNT_OFFSET, HEADER_COUNTER_WIDTH),
    (HEADER_COLLIDER_COUNT_OFFSET, HEADER_COUNTER_WIDTH),
    (HEADER_EVENT_COUNT_OFFSET, HEADER_COUNTER_WIDTH),
    (HEADER_CMD_WRITE_OFFSET, HEADER_COUNTER_WIDTH),
    (HEADER_BODY_SLOT_STRIDE_OFFSET, HEADER_STRIDE_WIDTH),
    (HEADER_COLLIDER_SLOT_STRIDE_OFFSET, HEADER_STRIDE_WIDTH),
    (HEADER_CMD_SLOT_STRIDE_OFFSET, HEADER_STRIDE_WIDTH),
    (HEADER_EVENT_SLOT_STRIDE_OFFSET, HEADER_STRIDE_WIDTH),
    (HEADER_BODY_HANDLE_MAP_OFFSET, HEADER_REGION_OFFSET_WIDTH),
    (HEADER_FORCE_REPORT_OFFSET, HEADER_REGION_OFFSET_WIDTH),
    (HEADER_INTEGRATION_PARAMS_OFFSET, HEADER_REGION_OFFSET_WIDTH),
    (HEADER_FORCE_SUMMARY_OFFSET, HEADER_REGION_OFFSET_WIDTH),
    (HEADER_CMD_RING_OFFSET, HEADER_REGION_OFFSET_WIDTH),
    (HEADER_EVENT_RING_OFFSET, HEADER_REGION_OFFSET_WIDTH),
    (HEADER_COLLIDER_SLOTS_OFFSET, HEADER_REGION_OFFSET_WIDTH),
    (HEADER_FORCE_LAW_COUNT_OFFSET, HEADER_COUNTER_WIDTH),
    (HEADER_CMD_REJECTED_OFFSET, HEADER_COUNTER_WIDTH),
    (HEADER_FRAME_GENERATION_OFFSET, HEADER_MAGIC_WIDTH),
    (HEADER_JOINT_COUNT_OFFSET, HEADER_COUNTER_WIDTH),
    (HEADER_JOINT_SLOT_STRIDE_OFFSET, HEADER_STRIDE_WIDTH),
    (HEADER_JOINT_SLOTS_OFFSET, HEADER_REGION_OFFSET_WIDTH),
    (HEADER_BODY_SLOTS_OFFSET, HEADER_REGION_OFFSET_WIDTH),
];

// ---------------------------------------------------------------------------
// Command-protocol handshake and flag bits
// ---------------------------------------------------------------------------

/// Command-protocol version a host must speak (protocol v3).
pub const PROTOCOL_VERSION: u32 = 3;
/// Bit offset of the host's protocol declaration inside the header `flags` word.
pub const PROTOCOL_SHIFT: u32 = 16;
/// The word a host ORs into header `flags` before its first command.
///
/// The drain rejects the whole batch when this declaration is missing or names
/// another version, so it is not an optimisation: it is the handshake.
pub const FLAGS_HANDSHAKE: u32 = PROTOCOL_VERSION << PROTOCOL_SHIFT;
/// Mask of the arena's own flag bits inside `flags` (bits 0..16).
pub const FLAGS_ARENA_BITS: u32 = 0x0000_FFFF;
/// Mask of the host's protocol declaration inside `flags` (bits 16..32).
pub const FLAGS_PROTOCOL_BITS: u32 = 0xFFFF_0000;

/// `flags` bit set when the arena spans more than one host mapping.
///
/// A host that sees this must map every segment through the `segment_*`
/// accessors instead of mapping `address()` + `size()` as one buffer. Both
/// shipped flavours use bit 0 (the bit is an `ArenaSpec` field, so it is
/// per-arena, and `mps-test` pins the two against each other).
pub const SEGMENTED_FLAG: u32 = 1;

// ---------------------------------------------------------------------------
// Command slot geometry (protocol v3)
// ---------------------------------------------------------------------------

/// Byte offset of `cmd_type` (`u32`) inside a command slot.
pub const COMMAND_TYPE_OFFSET: u32 = 0;
/// Byte offset of `body_index` (`u32`) inside a command slot. This is an arena
/// index, not a handle.
pub const COMMAND_BODY_OFFSET: u32 = 4;
/// Byte offset of `a0`, the first `f64` argument, inside a command slot.
pub const COMMAND_ARG_BASE: u32 = 8;
/// Distance between two consecutive `f64` arguments.
pub const COMMAND_ARG_STRIDE: u32 = 8;
/// Number of `f64` arguments one command slot carries.
pub const COMMAND_ARG_COUNT: u32 = 7;
/// Stride of one command slot in bytes (64 for protocol v3).
///
/// The same arithmetic `mps-arena` asserts (`arg base + arg count * arg stride`)
/// rather than a second copy of the number it produces.
pub const COMMAND_SLOT_STRIDE: u32 = COMMAND_ARG_BASE + COMMAND_ARG_COUNT * COMMAND_ARG_STRIDE;

/// Wire number of `AddForce` (arguments: `a0..a2` force at the centre of mass).
pub const COMMAND_ADD_FORCE: u32 = 0;
/// Highest command number this build understands.
pub const COMMAND_TYPE_MAX: u32 = 15;

// ---------------------------------------------------------------------------
// Segment geometry
// ---------------------------------------------------------------------------

/// Fixed logical block size of one physical segment (1 GiB).
///
/// A host mapping indexes with an `int`, so one mapping can never exceed
/// `i32::MAX` bytes; a larger arena is one logical address space split over
/// several allocations of at most this many bytes each. Written as the decimal
/// value (not `1024 * 1024 * 1024`) so the C macro needs no integer-width
/// reasoning.
pub const SEGMENT_BYTES: u64 = 1_073_741_824;
/// Hard cap on how many segments one arena may be split into (1024 x 1 GiB).
pub const MAX_SEGMENTS: u32 = 1024;
/// Smallest segment size the planner accepts.
///
/// Below one page a segment cannot hold a single access unit, so a plan asking
/// for it is refused rather than producing an empty mapping.
pub const MIN_SEGMENT_BYTES: u64 = 4096;

// ---------------------------------------------------------------------------
// Body slots
// ---------------------------------------------------------------------------

/// A body slot field the flavour does not publish.
///
/// `u32::MAX` matches the sentinel the arena crates already use for "no such
/// index" (`SegmentDescriptor::body_base`, `SECTOR_EDGE_EXP_NONE`), so a host
/// can test for it without a second convention.
pub const BODY_SLOT_NO_FIELD: u32 = u32::MAX;

/// Body-slot flavour id of `mps-core` (a rigid-body world).
pub const FLAVOUR_CORE: u32 = 0;
/// Body-slot flavour id of `mps-cosmos` (the space simulator).
pub const FLAVOUR_COSMOS: u32 = 1;

/// The offsets and stride of one arena flavour's body slot.
///
/// Every field is a byte offset inside the slot except [`Self::stride`], which
/// is the distance between two slots. All fields are `u32` (never `usize`) so
/// the struct has one layout in every host language and a C host can read it
/// through a pointer without a translation step.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BodySlotLayout {
    /// Distance between two consecutive slots, in bytes.
    pub stride: u32,
    /// Offset of the seqlock generation counter (`u64`): even = stable,
    /// odd = a writer is inside the slot, 0 = the slot is empty.
    pub generation: u32,
    /// Offset of `pos_x` (`f64`); `pos_y` and `pos_z` follow at +8 and +16.
    pub pose_x: u32,
    /// Offset of the pose quaternion (`f64` x 4), or [`BODY_SLOT_NO_FIELD`]
    /// when the flavour publishes no rotation at all — which is the case for
    /// both shipped flavours: the slot carries position and velocity only, and
    /// the orientation travels host to engine inside `SetPose` / `SetRotation`.
    ///
    /// The field stays in the table so a future slot that does publish a
    /// rotation has one place to say so, and so a host that reads it gets "no
    /// such field" instead of a plausible offset pointing at the linear
    /// velocity.
    pub quat: u32,
    /// Offset of `vel_x` (`f64`); `vel_y` and `vel_z` follow at +8 and +16.
    pub linvel: u32,
    /// Offset of `angvel_x` (`f64`); the other two components follow at +8/+16.
    pub angvel: u32,
    /// Offset of the flavour's own tail, i.e. everything after the eight words
    /// every flavour shares. The tail always runs to the end of the slot, so
    /// [`Self::tail_bytes`] is `stride - extra`.
    pub extra: u32,
}

impl BodySlotLayout {
    /// Bytes of flavour-specific tail behind [`Self::extra`].
    ///
    /// Derived, not stored: the tail is by definition the part of the record
    /// after the shared eight words, and asserting that it reaches the stride
    /// exactly is what proves there is no unpublished hole in the slot.
    pub const fn tail_bytes(self) -> u32 {
        self.stride - self.extra
    }

    /// Whether this flavour publishes a rotation at [`Self::quat`].
    pub const fn has_quat(self) -> bool {
        self.quat != BODY_SLOT_NO_FIELD
    }
}

/// Bytes of `mps-core`'s body-slot tail: `body_type(4) + sleeping(4) +
/// user_data(8)`.
pub const CORE_BODY_SLOT_TAIL_BYTES: u32 = 16;
/// Bytes of `mps-cosmos`'s body-slot tail: the sector index (48) + its
/// `edge_exp` (4) + the domain `edge_exp` (4) + alignment (8) + the domain index
/// (96).
pub const COSMOS_BODY_SLOT_TAIL_BYTES: u32 = 160;

/// The 96-byte body slot `mps-core` writes.
///
/// Tail layout (see [`Self::extra`], which is offset 80):
/// `+0` `body_type` (`u32`: 0 dynamic, 1 fixed, 2 kinematic-velocity,
/// 3 kinematic-position), `+4` `sleeping` (`u32`), `+8` `user_data` (`u64`, low
/// 64 bits of the engine's `u128`).
pub const CORE_BODY_SLOT: BodySlotLayout = BodySlotLayout {
    stride: 96,
    generation: 0,
    pose_x: 8,
    // No rotation word exists in this record; see `BodySlotLayout::quat`.
    quat: BODY_SLOT_NO_FIELD,
    linvel: 32,
    angvel: 56,
    extra: 80,
};

/// The 256-byte body slot `mps-cosmos` writes.
///
/// The shared eight words are byte-identical to `mps-core`'s, so a host that
/// reads a pose works on either arena; the tail is what differs (see
/// [`Self::extra`], offset 96): the sector index at `+0` (3 x 16 bytes of
/// big-endian two's complement), its `edge_exp` at `+48` (`u32`, `u32::MAX` =
/// not inside any sector), the domain `edge_exp` at `+52`, alignment at `+56`,
/// and the universe-domain index at `+64` (3 x 32 bytes of big-endian two's
/// complement).
pub const COSMOS_BODY_SLOT: BodySlotLayout = BodySlotLayout {
    stride: 256,
    generation: 0,
    pose_x: 8,
    quat: BODY_SLOT_NO_FIELD,
    linvel: 32,
    angvel: 56,
    extra: 96,
};

/// The body-slot layout of one flavour id, or `None` for an id this build does
/// not know.
///
/// The ids are the ones [`mps_unsafe_body_slot_layout`](crate::abi) reports on:
/// [`FLAVOUR_CORE`] and [`FLAVOUR_COSMOS`].
pub const fn body_slot_layout(flavour: u32) -> Option<BodySlotLayout> {
    match flavour {
        FLAVOUR_CORE => Some(CORE_BODY_SLOT),
        FLAVOUR_COSMOS => Some(COSMOS_BODY_SLOT),
        _ => None,
    }
}

const _: () = {
    // Mechanism 1: the numbers `mps-arena` owns are pinned to its values, so a
    // wire-format change in that crate fails this build rather than letting a
    // host read yesterday's header.
    assert!(HEADER_MAGIC_OFFSET as usize == mps_arena::header::OFF_MAGIC);
    assert!(HEADER_VERSION_OFFSET as usize == mps_arena::header::OFF_VERSION);
    assert!(HEADER_FLAGS_OFFSET as usize == mps_arena::header::OFF_FLAGS);
    assert!(HEADER_MAX_BODIES_OFFSET as usize == mps_arena::header::OFF_MAX_BODIES);
    assert!(HEADER_MAX_COLLIDERS_OFFSET as usize == mps_arena::header::OFF_MAX_COLLIDERS);
    assert!(HEADER_MAX_EVENTS_OFFSET as usize == mps_arena::header::OFF_MAX_EVENTS);
    assert!(HEADER_MAX_COMMANDS_OFFSET as usize == mps_arena::header::OFF_MAX_COMMANDS);
    assert!(HEADER_BODY_COUNT_OFFSET as usize == mps_arena::header::OFF_BODY_COUNT);
    assert!(HEADER_COLLIDER_COUNT_OFFSET as usize == mps_arena::header::OFF_COLLIDER_COUNT);
    assert!(HEADER_EVENT_COUNT_OFFSET as usize == mps_arena::header::OFF_EVENT_COUNT);
    assert!(HEADER_CMD_WRITE_OFFSET as usize == mps_arena::header::OFF_CMD_WRITE);
    assert!(HEADER_BODY_SLOT_STRIDE_OFFSET as usize == mps_arena::header::OFF_BODY_SLOT_STRIDE);
    assert!(
        HEADER_COLLIDER_SLOT_STRIDE_OFFSET as usize == mps_arena::header::OFF_COLLIDER_SLOT_STRIDE
    );
    assert!(HEADER_CMD_SLOT_STRIDE_OFFSET as usize == mps_arena::header::OFF_CMD_SLOT_STRIDE);
    assert!(HEADER_EVENT_SLOT_STRIDE_OFFSET as usize == mps_arena::header::OFF_EVENT_SLOT_STRIDE);
    assert!(HEADER_BODY_HANDLE_MAP_OFFSET as usize == mps_arena::header::OFF_BODY_HANDLE_MAP);
    assert!(HEADER_FORCE_REPORT_OFFSET as usize == mps_arena::header::OFF_FORCE_REPORT);
    assert!(HEADER_INTEGRATION_PARAMS_OFFSET as usize == mps_arena::header::OFF_INTEGRATION_PARAMS);
    assert!(HEADER_FORCE_SUMMARY_OFFSET as usize == mps_arena::header::OFF_FORCE_SUMMARY);
    assert!(HEADER_CMD_RING_OFFSET as usize == mps_arena::header::OFF_CMD_RING);
    assert!(HEADER_EVENT_RING_OFFSET as usize == mps_arena::header::OFF_EVENT_RING);
    assert!(HEADER_COLLIDER_SLOTS_OFFSET as usize == mps_arena::header::OFF_COLLIDER_SLOTS);
    assert!(HEADER_FORCE_LAW_COUNT_OFFSET as usize == mps_arena::header::OFF_FORCE_LAW_COUNT);
    assert!(HEADER_CMD_REJECTED_OFFSET as usize == mps_arena::header::OFF_CMD_REJECTED);
    // The frame-bearing words: published offsets, the two header widths they
    // define, and the rule that a word past the arena's own header size does not
    // exist (so the narrower flavour must stop at the regional header).
    assert!(HEADER_FRAME_GENERATION_OFFSET as usize == mps_arena::header::OFF_FRAME_GENERATION);
    assert!(HEADER_JOINT_COUNT_OFFSET as usize == mps_arena::header::OFF_JOINT_COUNT);
    assert!(HEADER_JOINT_SLOT_STRIDE_OFFSET as usize == mps_arena::header::OFF_JOINT_SLOT_STRIDE);
    assert!(HEADER_JOINT_SLOTS_OFFSET as usize == mps_arena::header::OFF_JOINT_SLOTS);
    assert!(HEADER_BODY_SLOTS_OFFSET as usize == mps_arena::header::OFF_BODY_SLOTS);
    assert!(HEADER_BYTES as usize == mps_arena::header::REGION_HEADER_BYTES);
    assert!(FRAME_HEADER_BYTES as usize == mps_arena::header::FRAME_HEADER_BYTES);
    assert!(HEADER_FRAME_GENERATION_OFFSET == HEADER_BYTES);
    assert!(HEADER_JOINT_SLOTS_OFFSET + 8 == HEADER_BODY_SLOTS_OFFSET);
    assert!(HEADER_BODY_SLOTS_OFFSET + 8 == FRAME_HEADER_BYTES);
    // The published base is the whole record: an arena that publishes it does not
    // pad after it, and it is 8-byte aligned so the body slots are too.
    assert!(CORE_HEADER_BYTES == FRAME_HEADER_BYTES);
    assert!(
        CORE_HEADER_BYTES.is_multiple_of(8),
        "the body slots stay 8-byte aligned"
    );

    // A width is the size of the word it describes, not a second opinion.
    assert!(HEADER_MAGIC_WIDTH as usize == core::mem::size_of::<u64>());
    assert!(HEADER_REGION_OFFSET_WIDTH as usize == core::mem::size_of::<u64>());
    assert!(HEADER_VERSION_WIDTH as usize == core::mem::size_of::<u32>());
    assert!(HEADER_FLAGS_WIDTH as usize == core::mem::size_of::<u32>());
    assert!(HEADER_CAPACITY_WIDTH as usize == core::mem::size_of::<u32>());
    assert!(HEADER_COUNTER_WIDTH as usize == core::mem::size_of::<u32>());
    assert!(HEADER_STRIDE_WIDTH as usize == core::mem::size_of::<u32>());

    assert!(PROTOCOL_VERSION == mps_arena::header::CMD_PROTOCOL_VERSION);
    assert!(PROTOCOL_SHIFT == mps_arena::header::CMD_HOST_PROTOCOL_SHIFT);
    // The two masks meet exactly at the shift, so the handshake cannot bleed
    // into an arena flag and the arena's flags cannot be mistaken for a version.
    assert!(FLAGS_ARENA_BITS == (1 << PROTOCOL_SHIFT) - 1);
    assert!(FLAGS_PROTOCOL_BITS == !FLAGS_ARENA_BITS);
    assert!(FLAGS_HANDSHAKE & FLAGS_ARENA_BITS == 0);
    assert!(FLAGS_HANDSHAKE == PROTOCOL_VERSION << PROTOCOL_SHIFT);

    assert!(COMMAND_TYPE_OFFSET as usize == mps_arena::layout::CMD_OFF_TYPE);
    assert!(COMMAND_BODY_OFFSET as usize == mps_arena::layout::CMD_OFF_BODY);
    assert!(COMMAND_ARG_BASE as usize == mps_arena::layout::CMD_OFF_ARG0);
    assert!(COMMAND_ARG_STRIDE as usize == mps_arena::layout::CMD_ARG_STRIDE);
    assert!(COMMAND_ARG_COUNT as usize == mps_arena::CMD_ARG_COUNT);
    // The command slot is one protocol v3 record: header words plus every
    // argument, so a change to any of the three terms is a change to the stride.
    assert!(COMMAND_SLOT_STRIDE == 64);
    assert!(COMMAND_ADD_FORCE == mps_arena::CommandType::AddForce as u32);
    assert!(COMMAND_TYPE_MAX == mps_arena::CommandType::MAX);

    // Segment geometry, readable in both spellings.
    assert!(SEGMENT_BYTES == 1024 * 1024 * 1024);
    // A segment has to hold at least one access unit, and an arena has to be
    // allowed at least one segment: either zero would make every plan fail.
    assert!(MIN_SEGMENT_BYTES >= 4096);
    assert!(MAX_SEGMENTS >= 1);

    // The header table must describe a header a host can walk forward through:
    // strictly increasing offsets, no overlap, each word naturally aligned for
    // its own width, and the last word inside the widest header a flavour
    // publishes (`CORE_HEADER_BYTES`; the frame-bearing header ends earlier).
    let mut index = 0;
    while index < HEADER_WORDS.len() {
        let (offset, width) = HEADER_WORDS[index];
        assert!(width == 4 || width == 8);
        assert!(
            offset.is_multiple_of(width),
            "a header word is naturally aligned"
        );
        assert!(
            offset + width <= CORE_HEADER_BYTES,
            "a header word is in the header"
        );
        if index + 1 < HEADER_WORDS.len() {
            let (next_offset, _) = HEADER_WORDS[index + 1];
            assert!(
                next_offset >= offset + width,
                "header words must not overlap"
            );
            assert!(next_offset > offset, "header offsets must increase");
        }
        index += 1;
    }

    // Body slots: the shared eight words are shared, and each tail reaches the
    // stride exactly, so neither record has an unpublished hole.
    assert!(CORE_BODY_SLOT.generation == COSMOS_BODY_SLOT.generation);
    assert!(CORE_BODY_SLOT.pose_x == COSMOS_BODY_SLOT.pose_x);
    assert!(CORE_BODY_SLOT.linvel == COSMOS_BODY_SLOT.linvel);
    assert!(CORE_BODY_SLOT.angvel == COSMOS_BODY_SLOT.angvel);
    assert!(CORE_BODY_SLOT.quat == BODY_SLOT_NO_FIELD);
    assert!(COSMOS_BODY_SLOT.quat == BODY_SLOT_NO_FIELD);
    assert!(CORE_BODY_SLOT.tail_bytes() == CORE_BODY_SLOT_TAIL_BYTES);
    assert!(COSMOS_BODY_SLOT.tail_bytes() == COSMOS_BODY_SLOT_TAIL_BYTES);
    assert!(
        CORE_BODY_SLOT.generation == 0,
        "the seqlock word comes first"
    );
    assert!(CORE_BODY_SLOT.pose_x == CORE_BODY_SLOT.generation + 8);
    assert!(CORE_BODY_SLOT.linvel == CORE_BODY_SLOT.pose_x + 24);
    assert!(CORE_BODY_SLOT.angvel == CORE_BODY_SLOT.linvel + 24);
    assert!(CORE_BODY_SLOT.extra == CORE_BODY_SLOT.angvel + 24);
};
