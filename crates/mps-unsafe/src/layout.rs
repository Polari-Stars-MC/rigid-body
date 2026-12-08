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
//! mps-core, 144-byte slot          mps-cosmos, 256-byte slot
//! ────────────────────────         ─────────────────────────────────────
//! +0   generation (u64)            +0   generation (u64)
//! +8   pos x/y/z (3 x f64)         +8   pos x/y/z (3 x f64)
//! +32  linvel x/y/z (3 x f64)      +32  linvel x/y/z (3 x f64)
//! +56  angvel x/y/z (3 x f64)      +56  angvel x/y/z (3 x f64)
//! +80  body_type (u32)             +80  body_type (u32)
//! +84  sleeping (u32)              +84  sleeping (u32)
//! +88  user_data (u64)             +88  user_data (u64)
//! +96  quat x/y/z/w (4 x f64)      +96  sector index, 3 x 16 bytes BE
//! +128 flags (u32)                 +144 sector edge_exp (u32)
//! +132 reserved (12, always zero)  +148 domain edge_exp (u32)
//!      (tail = 64 bytes)           +152 reserved (8, alignment)
//!                                  +160 domain index, 3 x 32 bytes BE
//!                                       (tail = 160 bytes)
//! ```
//!
//! **`mps-core` publishes the rotation** at +96..+128 (arena version 5) and the
//! `flags` word at +128 (arena version 6): the quaternion was appended after
//! `user_data` and the flags word after the quaternion, so every field above kept
//! the offset it had when the slot was 96 bytes, and [`BodySlotLayout::quat`] /
//! [`BodySlotLayout::flags`] hold those two offsets. **`mps-cosmos` does not**:
//! its tail is the coordinate index, so both fields hold [`BODY_SLOT_NO_FIELD`]
//! there rather than plausible-looking offsets pointing at the sector block.
//!
//! # The body cold record
//!
//! `mps-core` also publishes a second, optional record per body — the **cold**
//! record: the per-body fields a per-frame loop almost never reads (mass, both
//! dampings, gravity scale, locked axes, the enable/CCD flags). They live in
//! their own region, laid out last in the arena and reached through the header's
//! published `body_cold_slots` base, so a per-frame read touches one 144-byte hot
//! slot per body and a cold field costs a second lookup only when a host wants
//! it. [`CORE_BODY_COLD`] is that table; `mps-cosmos` has no cold region at all,
//! which [`body_cold_slot_layout`] reports as `None`.
//!
//! # Three "changed" bits, one definition
//!
//! [`BODY_SLOT_FLAG_CHANGED`] (bit0 of a body slot's flags word),
//! [`BODY_COLD_FLAG_CHANGED`] (bit2 of a cold record's), [`COLLIDER_FLAG_CHANGED`]
//! (bit0 of a collider slot's, arena version 7) and [`JOINT_FLAG_CHANGED`] (bit2
//! of a joint record's, also version 7) all mean exactly one thing: *this
//! record's payload differs from the payload the frame published immediately
//! before the one you are reading*. They are computed by one writer rule, not by
//! four similar ones, so a host may use any of them to skip the re-upload of a
//! record it already holds. None of them means "changed at all", and none of them
//! means "moved".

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
/// rigid-body header grew from 128 to 160 bytes (and again to 176): the base
/// moved, the host kept its literal, and every slot was read 32 bytes off with no
/// error anywhere.
///
/// Only an arena that publishes the frame-bearing header has this word; a legacy
/// 128-byte-header arena ([`HEADER_BYTES`]) publishes none, and its body slots
/// start right after its header.
pub const HEADER_BODY_SLOTS_OFFSET: u32 = 152;
/// Header offset of `body_cold_slots` (`u64`): the byte offset of the body cold
/// region from the arena base (0 = the arena has no cold region).
///
/// The cold region is laid out **last** (after the joint region), one record per
/// body slot, and holds the per-body fields a per-frame loop almost never reads.
/// A host reaches body `i`'s cold record as
/// `body_cold_slots + i * body_cold_slot_stride`.
pub const HEADER_BODY_COLD_SLOTS_OFFSET: u32 = 160;
/// Header offset of `body_cold_slot_stride` (`u32`): bytes per body cold record.
///
/// Read it instead of assuming [`CORE_BODY_COLD_STRIDE`]: the cold record is a
/// wire format of its own, and a host that hard-codes its width reads the next
/// body's record as a field of this one when it grows.
pub const HEADER_BODY_COLD_SLOT_STRIDE_OFFSET: u32 = 168;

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
/// `frame_generation`, `joint_count`, `joint_slot_stride`, `joint_slots`,
/// `body_slots` — the published body-slot base — and the two body-cold words
/// (`body_cold_slots`, `body_cold_slot_stride`).
///
/// A word at an offset `>=` the arena's own header size does not exist, so a
/// host that mapped a 128-byte-header arena must not read past
/// [`HEADER_BYTES`]. An arena that publishes this header publishes its
/// body-slot base too, and that base is this number.
pub const FRAME_HEADER_BYTES: u32 = 176;

/// Bytes of header before the first body slot in the rigid-body flavour
/// (`mps-core`, arena version 5): the 176-byte frame-bearing header, which is the
/// same number the header publishes at [`HEADER_BODY_SLOTS_OFFSET`].
pub const CORE_HEADER_BYTES: u32 = 176;

/// The header table in layout order, as `(offset, width)` pairs.
///
/// The mirror test walks it to prove the header offsets are strictly increasing
/// and never overlap; keeping the list here (instead of re-deriving it in the
/// test) means a new header word cannot be added without appearing in it. It is
/// deliberately not exported to C: a C host reads the individual macros.
pub const HEADER_WORDS: [(u32, u32); 31] = [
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
    (HEADER_BODY_COLD_SLOTS_OFFSET, HEADER_REGION_OFFSET_WIDTH),
    (HEADER_BODY_COLD_SLOT_STRIDE_OFFSET, HEADER_STRIDE_WIDTH),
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
    /// Offset of the pose quaternion (`f64` x 4) as `x, y, z, w`, or
    /// [`BODY_SLOT_NO_FIELD`] when the flavour publishes no rotation at all.
    ///
    /// `mps-core` publishes one at +96 (arena version 5, appended after
    /// `user_data`): a host reads a body's orientation straight out of the hot
    /// slot instead of asking the engine for it. `mps-cosmos` still does not —
    /// its tail is the coordinate index — so the field holds
    /// [`BODY_SLOT_NO_FIELD`] there, and a host that reads it gets "no such
    /// field" instead of a plausible offset pointing at the sector block.
    pub quat: u32,
    /// Offset of `vel_x` (`f64`); `vel_y` and `vel_z` follow at +8 and +16.
    pub linvel: u32,
    /// Offset of `angvel_x` (`f64`); the other two components follow at +8/+16.
    pub angvel: u32,
    /// Offset of the flavour's own tail, i.e. everything after the eight words
    /// every flavour shares. The tail always runs to the end of the slot, so
    /// [`Self::tail_bytes`] is `stride - extra`.
    pub extra: u32,
    /// Offset of the slot's `flags` word (`u32`), or [`BODY_SLOT_NO_FIELD`] when
    /// the flavour publishes none.
    ///
    /// `mps-core` publishes one at +128 (arena version 6, appended after the
    /// rotation): bit0 is [`BODY_SLOT_FLAG_CHANGED`], "the payload in this slot
    /// differs from the payload the previous published frame carried", and bits
    /// 1..31 are zero. The twelve bytes behind it are reserved and always zero.
    /// `mps-cosmos` has no flags word, so the field holds
    /// [`BODY_SLOT_NO_FIELD`] there rather than an offset pointing into its
    /// coordinate index.
    pub flags: u32,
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

    /// Whether this flavour publishes a `flags` word at [`Self::flags`].
    pub const fn has_flags(self) -> bool {
        self.flags != BODY_SLOT_NO_FIELD
    }
}

/// Body-slot `flags` bit 0: the payload in the slot differs from the payload the
/// **previous** published frame carried.
///
/// The writer computes it by comparing the bytes the slot already holds (which
/// *are* the previous frame's payload — one arena, one region, one writer) with
/// the payload it is about to publish, then releasing both under the same
/// seqlock window. A host must therefore read it as "differs from the frame
/// published before the one I am reading": not "changed at all", and not "the
/// body moved". A host that skips the re-upload of an unchanged body is using it
/// as intended.
pub const BODY_SLOT_FLAG_CHANGED: u32 = 1;

/// Bytes of `mps-core`'s body-slot tail: `body_type(4) + sleeping(4) +
/// user_data(8) + quat(32) + flags(4) + reserved(12)`.
///
/// Derived from the published numbers, not restated: the tail starts at
/// [`CORE_BODY_SLOT`]'s `extra` (80) and runs to its `stride` (144), so the
/// number is `144 - 80 = 64` — it grew from 48 by exactly the 4-byte flags word
/// plus its 12 reserved bytes.
pub const CORE_BODY_SLOT_TAIL_BYTES: u32 = 64;
/// Bytes of `mps-cosmos`'s body-slot tail: the sector index (48) + its
/// `edge_exp` (4) + the domain `edge_exp` (4) + alignment (8) + the domain index
/// (96).
pub const COSMOS_BODY_SLOT_TAIL_BYTES: u32 = 160;

/// The 144-byte body slot `mps-core` writes.
///
/// Tail layout (see [`Self::extra`], which is offset 80):
/// `+0` `body_type` (`u32`: 0 dynamic, 1 fixed, 2 kinematic-velocity,
/// 3 kinematic-position), `+4` `sleeping` (`u32`), `+8` `user_data` (`u64`, low
/// 64 bits of the engine's `u128`), `+16` the rotation as a unit quaternion
/// (`f64` x 4, `x, y, z, w`), `+48` the `flags` word (`u32`, bit0 =
/// [`BODY_SLOT_FLAG_CHANGED`]) and `+52` twelve reserved bytes that are always
/// zero. The rotation was **appended** when the slot grew from 96 to 128 bytes
/// and the flags word when it grew to 144, so no earlier offset moved.
pub const CORE_BODY_SLOT: BodySlotLayout = BodySlotLayout {
    stride: 144,
    generation: 0,
    pose_x: 8,
    quat: 96,
    linvel: 32,
    angvel: 56,
    extra: 80,
    flags: 128,
};

/// The 256-byte body slot `mps-cosmos` writes.
///
/// The shared eight words are byte-identical to `mps-core`'s, so a host that
/// reads a pose works on either arena; the tail is what differs (see
/// [`Self::extra`], offset 96): the sector index at `+0` (3 x 16 bytes of
/// big-endian two's complement), its `edge_exp` at `+48` (`u32`, `u32::MAX` =
/// not inside any sector), the domain `edge_exp` at `+52`, alignment at `+56`,
/// and the universe-domain index at `+64` (3 x 32 bytes of big-endian two's
/// complement). This flavour publishes no `flags` word.
pub const COSMOS_BODY_SLOT: BodySlotLayout = BodySlotLayout {
    stride: 256,
    generation: 0,
    pose_x: 8,
    quat: BODY_SLOT_NO_FIELD,
    linvel: 32,
    angvel: 56,
    extra: 96,
    flags: BODY_SLOT_NO_FIELD,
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

// ---------------------------------------------------------------------------
// Body cold records
// ---------------------------------------------------------------------------

/// Bytes per body cold record (`mps-core`, arena version 5).
pub const CORE_BODY_COLD_STRIDE: u32 = 64;
/// Body-cold-record offset of the seqlock generation (`u64`).
pub const CORE_BODY_COLD_GENERATION_OFFSET: u32 = 0;
/// Body-cold-record offset of the payload's body handle (`u64`).
pub const CORE_BODY_COLD_HANDLE_OFFSET: u32 = 8;
/// Body-cold-record offset of `mass` (`f64`).
pub const CORE_BODY_COLD_MASS_OFFSET: u32 = 16;
/// Body-cold-record offset of `inv_mass` (`f64`).
pub const CORE_BODY_COLD_INV_MASS_OFFSET: u32 = 24;
/// Body-cold-record offset of `linear_damping` (`f64`).
pub const CORE_BODY_COLD_LINEAR_DAMPING_OFFSET: u32 = 32;
/// Body-cold-record offset of `angular_damping` (`f64`).
pub const CORE_BODY_COLD_ANGULAR_DAMPING_OFFSET: u32 = 40;
/// Body-cold-record offset of `gravity_scale` (`f64`).
pub const CORE_BODY_COLD_GRAVITY_SCALE_OFFSET: u32 = 48;
/// Body-cold-record offset of the locked-axes bits (`u32`).
pub const CORE_BODY_COLD_LOCKED_AXES_OFFSET: u32 = 56;
/// Body-cold-record offset of the flags word (`u32`).
pub const CORE_BODY_COLD_FLAGS_OFFSET: u32 = 60;

/// Body-cold-record `flags` bit 0: continuous collision detection is on.
pub const BODY_COLD_FLAG_CCD_ENABLED: u32 = 1;
/// Body-cold-record `flags` bit 1: the body is enabled.
pub const BODY_COLD_FLAG_ENABLED: u32 = 2;
/// Body-cold-record `flags` bit 2: the record's payload differs from the payload
/// the **previous** published frame carried.
///
/// The cold-record twin of [`BODY_SLOT_FLAG_CHANGED`], computed the same way
/// against the cold record's own bytes, published in the existing flags word —
/// so the cold record needed no new field and no new bytes. Because the
/// comparison excludes the flags word itself, flipping `ccd_enabled` or
/// `enabled` alone does not set it; the two body-flag bits sit beside it for a
/// host to compare itself.
pub const BODY_COLD_FLAG_CHANGED: u32 = 4;

/// The field offsets and stride of one arena flavour's body cold record.
///
/// A cold record is seqlock-guarded exactly like a hot slot — the generation goes
/// odd before the payload and even after it — and it is reached through the
/// header's published `body_cold_slots` base plus `index * stride`, which is why
/// a host that never wants one of these fields never reads these bytes at all.
///
/// Every field is a byte offset inside the record except [`Self::stride`], which
/// is the distance between two records, and all of them are `u32` so the struct
/// has one layout in every host language.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BodyColdSlotLayout {
    /// Distance between two consecutive cold records, in bytes.
    pub stride: u32,
    /// Offset of the seqlock generation counter (`u64`): even = stable,
    /// odd = a writer is inside the record, 0 = the record is empty.
    pub generation: u32,
    /// Offset of `handle` (`u64`, the payload crate's body handle, packed the
    /// way the body handle map packs it).
    pub handle: u32,
    /// Offset of `mass` (`f64`, kilograms; 0 for a fixed body).
    pub mass: u32,
    /// Offset of `inv_mass` (`f64`, `1 / mass`, 0 when the mass is 0).
    pub inv_mass: u32,
    /// Offset of `linear_damping` (`f64`).
    pub linear_damping: u32,
    /// Offset of `angular_damping` (`f64`).
    pub angular_damping: u32,
    /// Offset of `gravity_scale` (`f64`).
    pub gravity_scale: u32,
    /// Offset of the locked-axes bits (`u32`, the payload's own bit
    /// numbering).
    pub locked_axes: u32,
    /// Offset of the flags word (`u32`: bit 0 = CCD enabled, bit 1 = the body is
    /// enabled, bit 2 = [`BODY_COLD_FLAG_CHANGED`]).
    pub flags: u32,
}

/// The 64-byte body cold record `mps-core` writes.
///
/// `mps-cosmos` publishes no cold region at all, which is why
/// [`body_cold_slot_layout`] answers `None` for it instead of a table of zeros.
pub const CORE_BODY_COLD: BodyColdSlotLayout = BodyColdSlotLayout {
    stride: CORE_BODY_COLD_STRIDE,
    generation: CORE_BODY_COLD_GENERATION_OFFSET,
    handle: CORE_BODY_COLD_HANDLE_OFFSET,
    mass: CORE_BODY_COLD_MASS_OFFSET,
    inv_mass: CORE_BODY_COLD_INV_MASS_OFFSET,
    linear_damping: CORE_BODY_COLD_LINEAR_DAMPING_OFFSET,
    angular_damping: CORE_BODY_COLD_ANGULAR_DAMPING_OFFSET,
    gravity_scale: CORE_BODY_COLD_GRAVITY_SCALE_OFFSET,
    locked_axes: CORE_BODY_COLD_LOCKED_AXES_OFFSET,
    flags: CORE_BODY_COLD_FLAGS_OFFSET,
};

/// The body-cold-record layout of one flavour id, or `None` for a flavour with
/// no cold region (or an id this build does not know).
///
/// `mps-core` answers [`CORE_BODY_COLD`]; `mps-cosmos` publishes its pose block
/// only, so it has no cold record to describe.
pub const fn body_cold_slot_layout(flavour: u32) -> Option<BodyColdSlotLayout> {
    match flavour {
        FLAVOUR_CORE => Some(CORE_BODY_COLD),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// Collider slots
// ---------------------------------------------------------------------------
//
// This crate publishes **no collider-record table**: there is no
// `ColliderSlotLayout` equivalent of [`BodySlotLayout`], and this round did not
// invent one, because the payload offsets of a collider record are not something
// a host asks the metadata contract for (the record is a fixed table the arena
// documents, and a second copy here would be a definition nothing checks). What
// a host does need in order to read the slot's change bit is published: the
// record stride, the offset of the flags word and the bit itself.

/// Bytes per collider slot in the rigid-body flavour (arena version 7).
///
/// The 80-byte record every earlier version published, plus the appended
/// `flags` word at [`COLLIDER_FLAGS_OFFSET`] and twelve reserved bytes that are
/// always zero. Both were appended, so no collider field a host already reads
/// moved. Read the stride out of the header (`collider_slot_stride`, offset 52)
/// instead of using this number: it is what today's record is, not what an
/// arbitrary arena publishes.
pub const COLLIDER_STRIDE_CORE: u32 = 96;
/// Collider-slot offset of the `flags` word (`u32`).
pub const COLLIDER_FLAGS_OFFSET: u32 = 80;
/// Collider-slot `flags` bit 0: the payload in this slot differs from the payload
/// the **previous** published frame carried.
///
/// The collider-side twin of [`BODY_SLOT_FLAG_CHANGED`], and the same definition
/// as [`BODY_COLD_FLAG_CHANGED`] and [`JOINT_FLAG_CHANGED`]: *differs from the
/// frame published immediately before the one you are reading* — never "changed
/// at all", never "moved". A collider whose position is unchanged but whose
/// friction or collision-group word changed sets it; one that moved and moved
/// back to the same bits clears it.
pub const COLLIDER_FLAG_CHANGED: u32 = 1;

// ---------------------------------------------------------------------------
// Joint records
// ---------------------------------------------------------------------------

/// Bytes per joint record (the stride the rigid-body arena publishes at header
/// offset 140).
pub const JOINT_SLOT_STRIDE: u32 = 128;
/// Joint-record offset of the `flags` word (`u32`).
pub const JOINT_FLAGS_OFFSET: u32 = 20;
/// Joint-record `flags` bit 0: the joint is enabled.
pub const JOINT_FLAG_ENABLED: u32 = 1;
/// Joint-record `flags` bit 1: the record holds a published joint. A cleared
/// slot has generation 0 instead, so a host can use either as "empty".
pub const JOINT_FLAG_VALID: u32 = 2;
/// Joint-record `flags` bit 2: the payload in this record differs from the
/// payload the **previous** published frame carried.
///
/// The joint-record twin of [`BODY_SLOT_FLAG_CHANGED`], computed exactly the same
/// way against the record's own bytes. It lives in the flags word the record
/// already had (bit0 is enabled, bit1 valid), so no field and no byte was added:
/// the record stays [`JOINT_SLOT_STRIDE`] bytes and the reserved tail stays zero.
pub const JOINT_FLAG_CHANGED: u32 = 4;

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
    assert!(HEADER_BODY_COLD_SLOTS_OFFSET as usize == mps_arena::header::OFF_BODY_COLD_SLOTS);
    assert!(
        HEADER_BODY_COLD_SLOT_STRIDE_OFFSET as usize
            == mps_arena::header::OFF_BODY_COLD_SLOT_STRIDE
    );
    assert!(HEADER_BYTES as usize == mps_arena::header::REGION_HEADER_BYTES);
    assert!(FRAME_HEADER_BYTES as usize == mps_arena::header::FRAME_HEADER_BYTES);
    assert!(HEADER_FRAME_GENERATION_OFFSET == HEADER_BYTES);
    assert!(HEADER_JOINT_SLOTS_OFFSET + 8 == HEADER_BODY_SLOTS_OFFSET);
    assert!(HEADER_BODY_SLOTS_OFFSET + 8 == HEADER_BODY_COLD_SLOTS_OFFSET);
    assert!(HEADER_BODY_COLD_SLOTS_OFFSET + 8 == HEADER_BODY_COLD_SLOT_STRIDE_OFFSET);
    // The cold words end before the record does: the header is padded to a whole
    // 8-byte word so the first body slot stays aligned.
    assert!(HEADER_BODY_COLD_SLOT_STRIDE_OFFSET + 4 <= FRAME_HEADER_BYTES);
    // The published base is the whole record: an arena that publishes it does not
    // pad after it, and it is 8-byte aligned so the body slots are too.
    assert!(CORE_HEADER_BYTES == FRAME_HEADER_BYTES);
    assert!(FRAME_HEADER_BYTES == 176);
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
    // Only the rigid-body flavour publishes the rotation, and it is the word
    // before the flags word, so the tail still reaches the stride exactly.
    assert!(CORE_BODY_SLOT.quat == 96);
    assert!(CORE_BODY_SLOT.quat + 32 == CORE_BODY_SLOT.flags);
    assert!(CORE_BODY_SLOT.tail_bytes() == CORE_BODY_SLOT_TAIL_BYTES);
    assert!(CORE_BODY_SLOT.stride == 144);
    assert!(CORE_BODY_SLOT_TAIL_BYTES == 144 - 80);
    assert!(COSMOS_BODY_SLOT.quat == BODY_SLOT_NO_FIELD);
    assert!(!COSMOS_BODY_SLOT.has_quat());
    assert!(CORE_BODY_SLOT.has_quat());
    assert!(COSMOS_BODY_SLOT.tail_bytes() == COSMOS_BODY_SLOT_TAIL_BYTES);
    // The flags word is the appended tail of the vocabulary: published by the
    // rigid-body flavour at +128 (4 bytes, with 12 zero reserved bytes behind it),
    // absent from the cosmos one.
    assert!(CORE_BODY_SLOT.has_flags());
    assert!(CORE_BODY_SLOT.flags == 128);
    assert!(CORE_BODY_SLOT.flags + 4 <= CORE_BODY_SLOT.stride);
    assert!(CORE_BODY_SLOT.flags as usize == mps_arena::header::BODY_SLOT_FLAGS_OFFSET);
    assert!(CORE_BODY_SLOT.stride as usize == mps_arena::header::BODY_SLOT_BYTES);
    assert!(!COSMOS_BODY_SLOT.has_flags());
    assert!(BODY_SLOT_FLAG_CHANGED == mps_arena::header::BODY_SLOT_FLAG_CHANGED);
    // A flag bit per record, and the changed bit is a bit of its own inside the
    // cold word: an overlap would make "the record changed" indistinguishable
    // from "ccd is on".
    assert!(BODY_COLD_FLAG_CHANGED == mps_arena::header::BODY_COLD_FLAG_CHANGED);
    assert!(BODY_COLD_FLAG_CHANGED & (BODY_COLD_FLAG_CCD_ENABLED | BODY_COLD_FLAG_ENABLED) == 0);
    assert!(
        CORE_BODY_SLOT.generation == 0,
        "the seqlock word comes first"
    );
    assert!(CORE_BODY_SLOT.pose_x == CORE_BODY_SLOT.generation + 8);
    assert!(CORE_BODY_SLOT.linvel == CORE_BODY_SLOT.pose_x + 24);
    assert!(CORE_BODY_SLOT.angvel == CORE_BODY_SLOT.linvel + 24);
    assert!(CORE_BODY_SLOT.extra == CORE_BODY_SLOT.angvel + 24);
    // The rotation is appended after the shared tail words, not squeezed between
    // them: body_type at +80, sleeping at +84, user_data at +88, quat at +96.
    assert!(CORE_BODY_SLOT.quat == CORE_BODY_SLOT.extra + 16);

    // Body cold records: the same one-table-one-stride rule as a hot slot, and
    // every field pinned to the shared writer's offsets.
    assert!(CORE_BODY_COLD.stride == CORE_BODY_COLD_STRIDE);
    assert!(CORE_BODY_COLD.stride as usize == mps_arena::header::BODY_COLD_SLOT_BYTES);
    assert!(CORE_BODY_COLD.generation as usize == mps_arena::header::OFF_BODY_COLD_GENERATION);
    assert!(CORE_BODY_COLD.handle as usize == mps_arena::header::OFF_BODY_COLD_HANDLE);
    assert!(CORE_BODY_COLD.mass as usize == mps_arena::header::OFF_BODY_COLD_MASS);
    assert!(CORE_BODY_COLD.inv_mass as usize == mps_arena::header::OFF_BODY_COLD_INV_MASS);
    assert!(
        CORE_BODY_COLD.linear_damping as usize == mps_arena::header::OFF_BODY_COLD_LINEAR_DAMPING
    );
    assert!(
        CORE_BODY_COLD.angular_damping as usize == mps_arena::header::OFF_BODY_COLD_ANGULAR_DAMPING
    );
    assert!(
        CORE_BODY_COLD.gravity_scale as usize == mps_arena::header::OFF_BODY_COLD_GRAVITY_SCALE
    );
    assert!(CORE_BODY_COLD.locked_axes as usize == mps_arena::header::OFF_BODY_COLD_LOCKED_AXES);
    assert!(CORE_BODY_COLD.flags as usize == mps_arena::header::OFF_BODY_COLD_FLAGS);
    assert!(BODY_COLD_FLAG_CCD_ENABLED == mps_arena::header::BODY_COLD_FLAG_CCD_ENABLED);
    assert!(BODY_COLD_FLAG_ENABLED == mps_arena::header::BODY_COLD_FLAG_ENABLED);
    // The record walks forward: generation, handle, then five f64, then the two
    // u32 words, and the last one reaches the stride exactly.
    assert!(CORE_BODY_COLD.generation == 0);
    assert!(CORE_BODY_COLD.handle == CORE_BODY_COLD.generation + 8);
    assert!(CORE_BODY_COLD.mass == CORE_BODY_COLD.handle + 8);
    assert!(CORE_BODY_COLD.inv_mass == CORE_BODY_COLD.mass + 8);
    assert!(CORE_BODY_COLD.linear_damping == CORE_BODY_COLD.inv_mass + 8);
    assert!(CORE_BODY_COLD.angular_damping == CORE_BODY_COLD.linear_damping + 8);
    assert!(CORE_BODY_COLD.gravity_scale == CORE_BODY_COLD.angular_damping + 8);
    assert!(CORE_BODY_COLD.locked_axes == CORE_BODY_COLD.gravity_scale + 8);
    assert!(CORE_BODY_COLD.flags == CORE_BODY_COLD.locked_axes + 4);
    assert!(CORE_BODY_COLD.flags + 4 == CORE_BODY_COLD.stride);
    // A cold record is one access unit: the segment planner cuts on its stride,
    // so the stride has to be a whole number of 8-byte words.
    assert!(CORE_BODY_COLD.stride.is_multiple_of(8));

    // v7: the collider slot's flags word and the joint record's changed bit.
    // This crate publishes no collider-record table (see the "Collider slots"
    // section), so the three numbers a host needs in order to read the bit are
    // pinned one by one — a change in `mps-arena` fails this build in the commit
    // that made it, exactly like the body-slot offsets above.
    assert!(COLLIDER_STRIDE_CORE as usize == mps_arena::header::COLLIDER_SLOT_BYTES);
    assert!(COLLIDER_STRIDE_CORE == 96);
    assert!(COLLIDER_FLAGS_OFFSET as usize == mps_arena::header::COLLIDER_SLOT_FLAGS_OFFSET);
    assert!(COLLIDER_FLAG_CHANGED == mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED);
    assert!(COLLIDER_FLAG_CHANGED != 0);
    assert!(COLLIDER_FLAGS_OFFSET + 4 <= COLLIDER_STRIDE_CORE);
    assert!(JOINT_SLOT_STRIDE as usize == mps_arena::header::JOINT_SLOT_BYTES);
    assert!(JOINT_FLAGS_OFFSET as usize == mps_arena::header::OFF_JOINT_FLAGS);
    assert!(JOINT_FLAG_ENABLED == mps_arena::header::JOINT_FLAG_ENABLED);
    assert!(JOINT_FLAG_VALID == mps_arena::header::JOINT_FLAG_VALID);
    assert!(JOINT_FLAG_CHANGED == mps_arena::header::JOINT_FLAG_CHANGED);
    // The three changed bits share the word with other bits, so each one has to
    // be a bit of its own: an overlap would make "the record changed"
    // indistinguishable from "the joint is enabled".
    assert!(JOINT_FLAG_CHANGED & (JOINT_FLAG_ENABLED | JOINT_FLAG_VALID) == 0);
    assert!(JOINT_FLAG_CHANGED != 0);
};
