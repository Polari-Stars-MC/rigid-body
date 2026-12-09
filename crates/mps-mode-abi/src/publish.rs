//! `mps_mode_abi::publish` — contract v2 of the access-mode bundle: the
//! **record-driven arena publisher**.
//!
//! # The problem this contract answers
//!
//! Contract v1 (the descriptor, [`super::ModeDescriptor`]) answers one question:
//! *which* optional library is installed. It never made the library able to do
//! any of the engine's work, and the shared-memory arena publisher is the piece
//! that made a stripped host useless: the publisher reads `RigidBodySet`,
//! `ColliderSet`, `ImpulseJointSet` and the integration parameters, all private
//! fields of `PhysicsWorld` behind one opaque handle. A `mps-arena.dll` that
//! owned the publisher would therefore need every one of those fields handed to
//! it — which is a redesign of who owns the world, not a packaging change.
//!
//! This contract is that redesign, restricted to the half that can be done
//! honestly: the library never sees the world. The **host** walks its own world
//! and hands the library a stream of plain body records through the vtable in
//! [`MpsPublisherHostV1`]; the library does what it already owns — address the
//! arena slots, build the payload words, take the seqlock window, compute the
//! changed bit, publish the count, and move the frame counter. Every number in
//! this module is plain data: no `usize`, no `bool`, no Rust enum, no Rust
//! string, no allocation that the other side has to free.
//!
//! # The entry point
//!
//! One exported symbol, one call per frame:
//!
//! ```text
//! host                                              mode library
//! ──────────────────────────────────────────────    ───────────────────────────
//! resolve("mps_arena_publish_frame_v1")          →
//! arena = map(header + slots)                    →
//! mps_arena_publish_frame_v1(
//!     arena, arena_bytes, &config, &host, ctx)   →  frame_begin(ctx)
//!                                                   body_count(ctx, &count)
//!                                                   body_slot(ctx, i, &record)  × n
//!                                                   collider_count / collider_slot × n
//!                                                   joint_count / joint_slot       × n
//!                                                   write the slots (plan, seqlock,
//!                                                     changed bit), then the counts
//!                                                   frame_end(ctx)
//!                                                ←  PUBLISH_OK | a refusal code
//! ```
//!
//! The library is told the layout by [`MpsPublisherConfigV1`], so it never
//! derives an offset from a header size it remembers, and never learns what a
//! body *is*: the flavour-specific bytes travel in the record's opaque
//! [`tail`](MpsBodySlotV1::tail), and the change bits are computed by the
//! library exactly as the in-tree writer computes them.
//!
//! # What the contract carries, and what it still does not
//!
//! Version 2 carried the **hot body slots** and the body count, one record per
//! body. Version 3 adds the two other per-frame record regions a reader needs for
//! a whole frame: the **collider slots** ([`MpsColliderSlotV1`]) and the **joint
//! records** ([`MpsJointSlotV1`]). Their payload is *entirely* opaque to the
//! library — a collider record's parent index, pose and material words, and a
//! joint record's handle, kind, bodies, anchors, impulse and degree count, all
//! travel inside the record's tail, because none of them mean anything to the
//! library — so version 3 names only the geometry: a base, a stride, a flags word,
//! a count word and a capacity per region. A configuration that declares neither
//! region publishes exactly the version-2 frame.
//!
//! Still **not** in this contract, and therefore still host-side: the body cold
//! records, the body handle map, the event ring, the force-report regions and the
//! integration parameters. Saying that here rather than implying full parity is
//! deliberate: a record stream that silently omitted a region would publish a
//! frame whose bytes differ from the in-tree frame, and the whole point of this
//! contract is byte-identical publication.
//!
//! # The slot layout rule the library writes
//!
//! [`MpsBodySlotV1`] is a record, not a slot: the library maps it onto the slot
//! [`MpsPublisherConfigV1`] describes. The fixed part of that mapping is the
//! shared body-slot prefix every flavour starts with:
//!
//! ```text
//! slot offset   bytes     source
//! 8             24        record.position   (3 × f64, native endian bit pattern)
//! 32            24        record.linvel
//! 56            24        record.angvel
//! 80            4         record.body_type
//! 84            4         record.sleeping
//! 88            8         record.user_data
//! 96            ≤ 160     record.tail       (record.tail_len bytes, then zeros)
//! flags_offset  …         flags word: the host's bits | the computed change bit
//! …             …         every slot byte the tail does not name is published
//!                         as zero, on both sides of the flags word
//! ```
//!
//! `BODY_TAIL_OFFSET` is therefore **96**, and the tail fills the slot's
//! unmodelled region across the flags word ([`BODY_TAIL_OFFSET`] spells the rule
//! out). The `mps-core` flavour carries the body's orientation — four `f64` in
//! `(x, y, z, w)` order, 32 bytes — through the tail, which is why the bytes it
//! publishes are identical to the in-tree writer's; a flavour whose own fields
//! straddle its flags word puts the two halves of the tail in the two halves of
//! the region. A `tail_len` the slot cannot hold is refused rather than
//! truncated.
//!
//! The collider and joint records have **no** fixed prefix at all: the library
//! writes none of their words, so their tails start at
//! [`COLLIDER_TAIL_OFFSET`] / [`JOINT_TAIL_OFFSET`], the byte behind the seqlock
//! generation, and run across the flags word exactly as a body tail does. That is
//! the whole of the difference between the three regions: one fixed prefix the
//! library owns, three tail rules of the same shape.
//!
//! # Rules
//!
//! - Every struct is `#[repr(C)]`, every field is a fixed-width integer, a
//!   fixed-size array or a function pointer, and every struct is pinned by a
//!   `size_of` assertion in this file.
//! - A field added later is a new struct name (`…V2`) with a new
//!   [`PUBLISHER_ABI_VERSION`], never a silent edit here. Version 3 is the one
//!   growth of the two layout structs: it **appended** the collider and joint
//!   region words behind the reserved tail version 2 ended with, so every field
//!   version 2 defines kept its offset, and it bumped [`PUBLISHER_ABI_VERSION`] so
//!   a version-2 host is refused instead of being read as a longer struct than it
//!   passed. The reserved words are still where they were, and a future field that
//!   fits one keeps this version's size. A reserved word must be zero, and a
//!   reader ignores a value it does not understand only where the field is
//!   documented as advisory.
//! - The contract never forks [`super::MODE_ABI_VERSION`]: that number belongs to
//!   the descriptor. This contract has its own [`PUBLISHER_ABI_VERSION`], and the
//!   descriptor's `contract_version`/`symbol_count` stay at their version-1
//!   values — a mode library that publishes this entry still describes *itself*
//!   with the v1 descriptor, and a host that wants the publisher resolves
//!   [`ARENA_PUBLISH_SYMBOL`] and checks [`PUBLISHER_ABI_VERSION`] in the config
//!   it passes. A v2 descriptor with a second symbol count is the clean way to
//!   advertise it later; this round keeps the existing one untouched, as agreed.

use core::ffi::c_void;

/// Version of the publisher contract: the second contract of the mode bundle.
///
/// One is the descriptor contract ([`super::MODE_ABI_VERSION`]), two introduced
/// this contract, and three added the collider and joint regions to it. A host
/// writes this value into [`MpsPublisherConfigV1::abi_version`] and the library
/// refuses anything else with [`PUBLISH_BAD_CONFIG`]: the record layout is fixed
/// per version, so a mismatch is a misread waiting to happen. Version 3 grew both
/// layout structs, so a version-2 host would hand the library a shorter config
/// than the library reads — which is exactly the misread the number exists to
/// prevent.
pub const PUBLISHER_ABI_VERSION: u32 = 3;

/// The symbol `mps-arena` exports for one whole publication frame.
///
/// `fn(*mut u8, u64, *const MpsPublisherConfigV1, *const MpsPublisherHostV1,
/// *mut c_void) -> i32`. The trailing `NUL` is part of the bytes so the same
/// constant can be handed to a `dlsym`-shaped lookup unchanged.
///
/// Distinct from [`super::ARENA_DESCRIPTOR_SYMBOL`] for the same reason the two
/// mode descriptors are distinct: this crate's `rlib` and the `cdylib` carry the
/// same names, and a host resolves the entry it needs by name.
pub const ARENA_PUBLISH_SYMBOL: &[u8] = b"mps_arena_publish_frame_v1\0";

/// Capacity of [`MpsBodySlotV1::tail`], in bytes.
///
/// Large enough for a flavour to carry a whole coordinate sector/domain record
/// through the publisher, small enough that the whole body record stays one
/// cache-line-ish blob a host can fill on the stack. It is a *capacity*: the
/// bytes actually published are `tail_len`, and the rest of the fixed region is
/// published as zero. 160 is not a round number by accident — see
/// [`BODY_TAIL_OFFSET`] for the rule and for what it has to cover.
pub const BODY_TAIL_CAPACITY: usize = 160;

/// Slot offset at which [`MpsBodySlotV1::tail`] starts.
///
/// 96 is the end of the shared body-slot prefix (`user_data` ends at 96), so the
/// tail is the first byte a flavour owns and the library does not interpret.
///
/// # The tail fills the slot's unmodelled region
///
/// The tail is not "the bytes between 96 and the flags word": the flags word
/// belongs to the record format and is published by the library, so a flavour
/// whose own fields straddle it (a 256-byte slot with the flags word at 152 does
/// exactly that) would otherwise be inexpressible. The rule is therefore:
///
/// ```text
/// tail byte  0 .. (flags_offset - 96)          → slot [96, flags_offset)
/// tail byte  (flags_offset - 96) .. tail_len   → slot [flags_offset + 4,
///                                                        flags_offset + 4 + n)
/// ```
///
/// and every slot byte the tail does not name — in front of the flags word or
/// behind it — is published as zero. The 160-byte capacity is the largest such
/// region this protocol's known geometries need: a 256-byte record whose flags
/// word sits at 152 leaves `56 + 100 = 156` bytes, so it fits with four to
/// spare. A configuration that asks for more is refused (`PUBLISH_BAD_RECORD`)
/// instead of truncated.
pub const BODY_TAIL_OFFSET: usize = 96;

/// Capacity of [`MpsColliderSlotV1::tail`], in bytes.
///
/// The collider slot's whole payload is the host's, so the tail is the largest
/// record of the three: today's `mps-core` collider slot carries 72 payload bytes
/// (parent index, pose, the three material words and the four collider words), and
/// 96 leaves a flavour whose collider record is wider with room to spare. Like
/// [`BODY_TAIL_CAPACITY`] it is a ceiling on `tail_len`, not a promise the slot
/// can hold that much: what fits is the slot's unmodelled region, and a `tail_len`
/// above either is refused.
pub const COLLIDER_TAIL_CAPACITY: usize = 96;

/// Slot offset at which [`MpsColliderSlotV1::tail`] starts.
///
/// 8 is the byte behind the seqlock generation, because the library interprets
/// **no** collider word at all. Unlike the body slot — whose shared prefix the
/// driver writes itself, so its tail starts at 96 — the collider record belongs to
/// the host from its first payload byte. The tail fills `[8, flags_offset)` and
/// then `[flags_offset + 4, stride)`, and every byte it does not name is published
/// as zero.
pub const COLLIDER_TAIL_OFFSET: usize = 8;

/// Capacity of [`MpsJointSlotV1::tail`], in bytes.
///
/// Today's `mps-core` joint record carries 104 payload bytes (handle, kind, both
/// bodies, both anchors, the impulse and the degree count); 128 is the ceiling on
/// `tail_len`, and the slot's own room is what decides whether a given tail fits.
pub const JOINT_TAIL_CAPACITY: usize = 128;

/// Slot offset at which [`MpsJointSlotV1::tail`] starts: the byte behind the
/// seqlock generation, for the same reason as [`COLLIDER_TAIL_OFFSET`] — the
/// library writes none of the joint record's words, so the tail is the whole
/// payload, spanning the flags word at [`MpsPublisherConfigV1::joint_flags_offset`].
pub const JOINT_TAIL_OFFSET: usize = 8;

/// [`MpsPublisherConfigV1::flavour`] value for "this host has no flavour name to
/// give": the library publishes the record as it arrives and interprets nothing.
pub const FLAVOUR_OPAQUE: u32 = 0;

/// [`MpsPublisherConfigV1::flavour`] value for the rigid-body flavour
/// (`mps-core`): the tail carries four `f64` in `(x, y, z, w)` order.
///
/// The library does **not** switch on this value — it only reports it in
/// diagnostics — because switching on it would put flavour knowledge back into
/// the library. A value this version does not define is accepted and treated as
/// [`FLAVOUR_OPAQUE`]: unlike a layout field, it cannot change what is written.
pub const FLAVOUR_RIGID_BODIES: u32 = 1;

/// The entry point ran a whole frame: every body the host yielded was published,
/// the count was written and the frame counter was moved back to even.
pub const PUBLISH_OK: i32 = 0;

/// `arena`, `config` or `host` was null. Nothing was written and no callback ran.
pub const PUBLISH_NULL_POINTER: i32 = 1;

/// The configuration is not one this version can write: a different
/// [`PUBLISHER_ABI_VERSION`], a stride/offset combination that does not describe
/// a slot in any of the three regions, a frame/count word outside the header, a
/// payload wider than the driver's buffer, an arena buffer too small for the
/// header and slots it declares, or a region the configuration declares without
/// the two callbacks that serve it. Nothing was written.
pub const PUBLISH_BAD_CONFIG: i32 = 2;

/// A record the driver will not publish: a `tail_len` above the record's own
/// capacity ([`BODY_TAIL_CAPACITY`], [`COLLIDER_TAIL_CAPACITY`],
/// [`JOINT_TAIL_CAPACITY`]), a `tail_len` that is not a whole number of words, a
/// tail that does not fit the slot's unmodelled region, or an arena index outside
/// the region's capacity. The frame stops at that record; the records before it
/// are already published, no count of the frame is published, and the status names
/// the reason.
pub const PUBLISH_BAD_RECORD: i32 = 3;

/// A host callback answered something this contract does not define: a `*_count`
/// returned non-zero, or a `*_slot` returned neither `0` (skip) nor `1` (publish).
/// The frame stops at that record, exactly like [`PUBLISH_BAD_RECORD`].
pub const PUBLISH_HOST_ERROR: i32 = 4;

/// A panic was caught at the boundary. The frame is incomplete and the caller
/// must treat the publication as failed; nothing else is promised.
///
/// The barrier exists because the host calls this from inside a step: an unwind
/// through a foreign frame is undefined behaviour, so a bug in the driver must
/// end as a status code, not as a process-level crash.
pub const PUBLISH_PANIC: i32 = 5;

/// A host-side refusal, produced before the entry point is called: the arena
/// spans more than one mapping.
///
/// The v1 publisher addresses one contiguous buffer (`arena`, `arena_bytes`), and
/// a segmented arena is several allocations. The library cannot detect that — it
/// only sees the pointer it was given — so the host must refuse to delegate and
/// keep its in-tree publisher for that arena. A v2 contract would carry the
/// segment table instead.
pub const PUBLISH_SPLIT_LAYOUT: i32 = 6;

/// The per-body record a host fills for one arena slot.
///
/// Plain data on purpose: the host may build it in a stack variable, one per
/// body, and the library copies what it needs. The fields are exactly the ones
/// the library cannot derive, and nothing else — in particular **no change bit**:
/// [`flags`](Self::flags) carries the bits the host wants published and the
/// library ORs in the bit that says "this payload differs from the previous
/// published frame", because only the library has the slot's previous bytes to
/// compare against.
///
/// The record is zeroable: a host starts from [`Self::ZEROED`] and fills what it
/// knows, and a field it leaves zero publishes as zero. That is what makes a
/// future field additive without a new size.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MpsBodySlotV1 {
    /// Arena slot index this record belongs to. The library writes the slot the
    /// host names, not the walk position, so a host may order its bodies however
    /// it likes; the published count must still cover every index it writes.
    pub index: u32,
    /// The wire encoding of the body kind (the flavour's own numbering; `mps-core`
    /// uses 0=dynamic, 1=fixed, 2=kinematic-velocity, 3=kinematic-position).
    pub body_type: u32,
    /// The wire encoding of the sleep state: 0=awake, 1=sleeping.
    pub sleeping: u32,
    /// Bytes of [`tail`](Self::tail) that belong to this record, `0..=BODY_TAIL_CAPACITY`.
    /// Must be a whole number of 4-byte words and must fit in the slot's
    /// unmodelled region (see [`BODY_TAIL_OFFSET`] for the exact rule), which
    /// spans the flags word rather than stopping in front of it.
    pub tail_len: u32,
    /// The flags word the host wants published, with every change bit clear: the
    /// library computes those. The body-slot layout reserves bits 1..31 and
    /// publishes them as zero, so a v1 host passes 0.
    pub flags: u32,
    /// Must be zero. Present so the 8-byte-aligned fields start at offset 24 and
    /// so a future 4-byte field has a home in this version's size.
    pub reserved: u32,
    /// The host's per-body opaque value (the body slot's `user_data` word).
    pub user_data: u64,
    /// Body position, world frame, `(x, y, z)`.
    pub position: [f64; 3],
    /// Linear velocity, `(x, y, z)`.
    pub linvel: [f64; 3],
    /// Angular velocity, `(x, y, z)`.
    pub angvel: [f64; 3],
    /// The flavour's opaque bytes, published verbatim into the slot's unmodelled
    /// region: the bytes in front of the flags word first, then the bytes behind
    /// it (see [`BODY_TAIL_OFFSET`]). The library never reads them.
    pub tail: [u8; BODY_TAIL_CAPACITY],
}

impl MpsBodySlotV1 {
    /// A record with every field zero: the starting point a host fills.
    ///
    /// A zeroed record is valid (index 0, no tail, no flags), so a host that
    /// leaves a field alone publishes zero there instead of uninitialised memory.
    pub const ZEROED: Self = Self {
        index: 0,
        body_type: 0,
        sleeping: 0,
        tail_len: 0,
        flags: 0,
        reserved: 0,
        user_data: 0,
        position: [0.0; 3],
        linvel: [0.0; 3],
        angvel: [0.0; 3],
        tail: [0; BODY_TAIL_CAPACITY],
    };
}

/// The per-collider record a host fills for one collider slot.
///
/// The collider twin of [`MpsBodySlotV1`], with one honest difference: the
/// collider slot has **no** `user_data` word of its own, so this record has none
/// either. Every word the slot carries — including the parent body index, which is
/// the identity word a collider has instead of a user value — travels in
/// [`tail`](Self::tail), because the library must not learn what a collider is.
/// The record is therefore `index` + the flags word the host supplies + the opaque
/// payload, and the driver's fixed prefix rule does not apply to it at all.
///
/// A record that is not published (the callback answers "skip") leaves the slot
/// exactly as the previous frame left it, so a host may skip a collider whose
/// bytes it already knows its reader has.
///
/// The record is zeroable: a host starts from [`Self::ZEROED`] and fills what it
/// knows, and a field it leaves zero publishes as zero.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MpsColliderSlotV1 {
    /// Arena slot index this record belongs to. The library writes the slot the
    /// host names, not the walk position, so a host may order its colliders
    /// however it likes; the published count must still cover every index it
    /// writes.
    pub index: u32,
    /// The flags word the host wants published, with the changed bit clear: the
    /// library computes that one. The collider slot publishes nothing else in this
    /// word — bits 1..31 are reserved and published as zero — so a v3 host passes
    /// 0, exactly like the body record.
    pub flags: u32,
    /// Bytes of [`tail`](Self::tail) that belong to this record,
    /// `0..=COLLIDER_TAIL_CAPACITY`. Must be a whole number of 4-byte words and
    /// must fit the slot's unmodelled region (see [`COLLIDER_TAIL_OFFSET`]).
    pub tail_len: u32,
    /// Must be zero. Present so the tail starts at offset 16 instead of at the
    /// unaligned byte 12.
    pub reserved: u32,
    /// The collider payload, published verbatim into the slot's unmodelled
    /// region: the bytes in front of the flags word first, then the bytes behind
    /// it (see [`COLLIDER_TAIL_OFFSET`]). The library never reads them.
    pub tail: [u8; COLLIDER_TAIL_CAPACITY],
}

impl MpsColliderSlotV1 {
    /// A record with every field zero: the starting point a host fills.
    pub const ZEROED: Self = Self {
        index: 0,
        flags: 0,
        tail_len: 0,
        reserved: 0,
        tail: [0; COLLIDER_TAIL_CAPACITY],
    };
}

/// The per-joint record a host fills for one joint record slot.
///
/// The joint twin of [`MpsColliderSlotV1`], and opaque for the same reason: the
/// library does not know what a joint is, so the handle, the kind tag, both body
/// handles, both local anchors, the impulse and the degree-of-freedom count all
/// travel in [`tail`](Self::tail). Joints are few — a scene holds far fewer joints
/// than bodies — so the driver walks them one record at a time rather than
/// building a second index.
///
/// [`flags`](Self::flags) is the one place the joint record differs from the
/// collider record's shape: the joint slot's flags word already carries the
/// payload's own bits (the "enabled" bit, and whatever "this record holds a
/// published joint" bit the flavour publishes), so the host supplies those and the
/// library adds only its computed changed bit. A host that passes zero publishes a
/// record whose payload bits are all clear, which is what an absent joint slot
/// reads as on the other side.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MpsJointSlotV1 {
    /// Arena slot index this record belongs to (the walk position is the index the
    /// callback was asked for; this field names the slot, and the published count
    /// must cover it).
    pub index: u32,
    /// The flags word the host wants published, with the changed bit clear: the
    /// library computes that one. Unlike the collider slot, this word is not
    /// reserved: the joint record's own bits belong here.
    pub flags: u32,
    /// Bytes of [`tail`](Self::tail) that belong to this record,
    /// `0..=JOINT_TAIL_CAPACITY`. Must be a whole number of 4-byte words and must
    /// fit the slot's unmodelled region (see [`JOINT_TAIL_OFFSET`]).
    pub tail_len: u32,
    /// Must be zero. Present so the tail starts at offset 16 instead of at the
    /// unaligned byte 12.
    pub reserved: u32,
    /// The joint payload, published verbatim into the slot's unmodelled region:
    /// the bytes in front of the flags word first, then the bytes behind it (see
    /// [`JOINT_TAIL_OFFSET`]). The library never reads them.
    pub tail: [u8; JOINT_TAIL_CAPACITY],
}

impl MpsJointSlotV1 {
    /// A record with every field zero: the starting point a host fills.
    pub const ZEROED: Self = Self {
        index: 0,
        flags: 0,
        tail_len: 0,
        reserved: 0,
        tail: [0; JOINT_TAIL_CAPACITY],
    };
}

/// The layout the library must write, as the host sees it.
///
/// Every number here is a byte count or the capacity of one region: a host that
/// built the arena knows these values from its own constants, and a host that maps
/// an arena someone else created reads them from the header it already parses. The
/// library never derives one from another, which is the point — the header size and
/// the strides have grown several times in this protocol's life, and every growth
/// would otherwise be a silent misread.
///
/// The three regions are described the same way — a base, a stride, a flags word, a
/// count word and a capacity — with one difference of history: the body region's
/// base is [`header_bytes`](Self::header_bytes), because version 1 established that
/// the body slots follow the header, while the two regions version 3 added state
/// their base explicitly.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MpsPublisherConfigV1 {
    /// [`PUBLISHER_ABI_VERSION`]. Any other value is [`PUBLISH_BAD_CONFIG`].
    pub abi_version: u32,
    /// The flavour tag, [`FLAVOUR_OPAQUE`] or a value the host defines
    /// ([`FLAVOUR_RIGID_BODIES`] for `mps-core`). Advisory: the library reports it
    /// and never switches on it.
    pub flavour: u32,
    /// Bytes of the arena header: the body slots start here. The frame-generation
    /// and body-count words must lie inside it.
    pub header_bytes: u32,
    /// Bytes per body slot (the published `body_slot_stride`).
    pub body_slot_stride: u32,
    /// Slot offset of the flags word the library writes the change bit into.
    pub flags_offset: u32,
    /// Arena offset (from the arena base, not from the slots) of the `u64` frame
    /// counter: odd while a frame is open, even when it is closed.
    pub frame_generation_offset: u32,
    /// Arena offset (from the arena base) of the `u32` body count.
    pub body_count_offset: u32,
    /// Must be zero.
    pub reserved0: u32,
    /// Must be zero. Reserved words so a future additive field keeps this
    /// version's size instead of forcing a `…V2`.
    pub reserved: [u64; 2],
    /// Arena offset (from the arena base, not from the slots) of collider slot 0.
    ///
    /// A **zero `collider_slot_stride` means this host has no collider region**,
    /// and the library then publishes none and runs no collider callback; the
    /// remaining collider words are ignored in that case. A declared region is
    /// described completely — base, stride, flags word, count word, capacity — so
    /// the library derives no collider offset from anything it remembers.
    pub collider_slots_offset: u64,
    /// Bytes per collider slot (the published `collider_slot_stride`). Zero = no
    /// collider region.
    pub collider_slot_stride: u32,
    /// Collider-slot offset of the flags word the library writes the changed bit
    /// into. Ignored when the stride is zero.
    pub collider_flags_offset: u32,
    /// Arena offset (from the arena base) of the `u32` collider count.
    pub collider_count_offset: u32,
    /// Collider slots the region holds: the bound every collider walk and every
    /// reclaim obeys. Ignored when the stride is zero.
    pub collider_capacity: u32,
    /// Arena offset (from the arena base) of joint record 0. A **zero
    /// `joint_slot_stride` means this host has no joint region**, with the same
    /// consequence as the collider case.
    pub joint_slots_offset: u64,
    /// Bytes per joint record (the published `joint_slot_stride`). Zero = no joint
    /// region.
    pub joint_slot_stride: u32,
    /// Joint-record offset of the flags word the changed bit belongs to. Ignored
    /// when the stride is zero.
    pub joint_flags_offset: u32,
    /// Arena offset (from the arena base) of the `u32` joint count.
    pub joint_count_offset: u32,
    /// Joint records the region holds (the joint capacity is not a header word in
    /// every flavour, so the host states it). Ignored when the stride is zero.
    pub joint_capacity: u32,
    /// Must be zero. The reserved tail version 3 ends with, so a future additive
    /// field keeps this version's size.
    pub reserved_v3: [u64; 2],
}

/// The host's callbacks: how the library asks for the records of one frame.
///
/// The `context` pointer is the one the host passed to the entry point, handed
/// back unchanged to every callback: the host may carry whatever state it needs
/// there (a snapshot, an iterator, a lock guard), and the library never
/// dereferences it. A callback that must not run is null
/// ([`frame_begin`](Self::frame_begin), [`frame_end`](Self::frame_end)). The two
/// body callbacks are always required and a null one is [`PUBLISH_BAD_CONFIG`]; the
/// four optional ones are required exactly when the configuration declares their
/// region, and an undeclared region never calls them — so a version-2 host that
/// passes null for all four still publishes a version-2 frame.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct MpsPublisherHostV1 {
    /// Called once before the first `body_count`, so the host can build whatever
    /// index its callbacks need. Null means "nothing to prepare".
    pub frame_begin: Option<extern "C" fn(context: *mut c_void)>,
    /// Called once after the last slot write, whatever the outcome. Null means
    /// "nothing to release".
    pub frame_end: Option<extern "C" fn(context: *mut c_void)>,
    /// Ask for the number of records this frame carries: `0` on success, anything
    /// else is [`PUBLISH_HOST_ERROR`]. Required.
    pub body_count: Option<extern "C" fn(context: *mut c_void, out: *mut u32) -> i32>,
    /// Ask for the record at walk position `index`: `1` = publish it, `0` = skip
    /// it (the slot keeps its previous bytes), anything else is
    /// [`PUBLISH_HOST_ERROR`]. The record's own `index` field names the slot.
    /// Required.
    pub body_slot:
        Option<extern "C" fn(context: *mut c_void, index: u32, out: *mut MpsBodySlotV1) -> i32>,
    /// Must be zero. Reserved words so a future additive callback keeps this
    /// version's size.
    pub reserved: [u64; 2],
    /// Ask for the number of collider records this frame carries: `0` on success,
    /// anything else is [`PUBLISH_HOST_ERROR`]. Required **only** when the
    /// configuration declares a collider region (a non-zero
    /// [`collider_slot_stride`](MpsPublisherConfigV1::collider_slot_stride)); a
    /// declared region without both collider callbacks is [`PUBLISH_BAD_CONFIG`],
    /// and an undeclared region never calls them.
    pub collider_count: Option<extern "C" fn(context: *mut c_void, out: *mut u32) -> i32>,
    /// Ask for the collider record at walk position `index`: `1` = publish it,
    /// `0` = skip it (the slot keeps its previous bytes), anything else is
    /// [`PUBLISH_HOST_ERROR`]. The record's own `index` field names the slot.
    pub collider_slot:
        Option<extern "C" fn(context: *mut c_void, index: u32, out: *mut MpsColliderSlotV1) -> i32>,
    /// Ask for the number of joint records this frame carries, under the same rule
    /// as [`collider_count`](Self::collider_count): required only when the
    /// configuration declares a joint region.
    pub joint_count: Option<extern "C" fn(context: *mut c_void, out: *mut u32) -> i32>,
    /// Ask for the joint record at walk position `index`, under the same rule as
    /// [`collider_slot`](Self::collider_slot).
    pub joint_slot:
        Option<extern "C" fn(context: *mut c_void, index: u32, out: *mut MpsJointSlotV1) -> i32>,
    /// Must be zero. The reserved tail version 3 ends with.
    pub reserved_v3: [u64; 2],
}

/// A short English description of a `PUBLISH_*` code, for reports and test
/// failure messages.
///
/// A name, not an error message: the host formats its own diagnostics around it,
/// exactly like [`super::status_text`] for the descriptor codes.
pub fn publish_status_text(status: i32) -> &'static str {
    match status {
        PUBLISH_OK => "ok",
        PUBLISH_NULL_POINTER => "null pointer",
        PUBLISH_BAD_CONFIG => "bad config",
        PUBLISH_BAD_RECORD => "bad record",
        PUBLISH_HOST_ERROR => "host error",
        PUBLISH_PANIC => "panic",
        PUBLISH_SPLIT_LAYOUT => "split layout",
        _ => "unknown status",
    }
}

// The wire layout is part of the contract, so a silent change is a compile error
// rather than a wrong read on the other side.
//
// MpsBodySlotV1: 4 + 4 + 4 + 4 + 4 + 4 + 8 + 24 + 24 + 24 + 160.
const _: () = assert!(core::mem::size_of::<MpsBodySlotV1>() == 264);
// MpsColliderSlotV1: 4 + 4 + 4 + 4 + 96.
const _: () = assert!(core::mem::size_of::<MpsColliderSlotV1>() == 112);
// MpsJointSlotV1: 4 + 4 + 4 + 4 + 128.
const _: () = assert!(core::mem::size_of::<MpsJointSlotV1>() == 144);
// MpsPublisherConfigV1: 7 × 4 + 4 + 2 × 8 + 8 + 4 × 4 + 8 + 4 × 4 + 2 × 8.
const _: () = assert!(core::mem::size_of::<MpsPublisherConfigV1>() == 112);
// MpsPublisherHostV1: 4 × 8 + 2 × 8 + 4 × 8 + 2 × 8.
const _: () = assert!(core::mem::size_of::<MpsPublisherHostV1>() == 96);

// The offsets the record stores sit at are implied by their order, and the
// driver that writes them starts from one 4-byte word per slot word, so the
// record's arrays must be word-aligned inside the struct and the tail must be
// the last field.
const _: () = {
    assert!(core::mem::offset_of!(MpsBodySlotV1, user_data) == 24);
    assert!(core::mem::offset_of!(MpsBodySlotV1, position) == 32);
    assert!(core::mem::offset_of!(MpsBodySlotV1, linvel) == 56);
    assert!(core::mem::offset_of!(MpsBodySlotV1, angvel) == 80);
    assert!(core::mem::offset_of!(MpsBodySlotV1, tail) == 104);
    assert!(core::mem::offset_of!(MpsColliderSlotV1, flags) == 4);
    assert!(core::mem::offset_of!(MpsColliderSlotV1, tail) == 16);
    assert!(core::mem::offset_of!(MpsJointSlotV1, flags) == 4);
    assert!(core::mem::offset_of!(MpsJointSlotV1, tail) == 16);
    // Version 2's words: every one of them has to keep its offset, because that
    // is what "additive" meant when version 3 appended behind them.
    assert!(core::mem::offset_of!(MpsPublisherConfigV1, reserved) == 32);
    assert!(core::mem::offset_of!(MpsPublisherConfigV1, collider_slots_offset) == 48);
    assert!(core::mem::offset_of!(MpsPublisherConfigV1, joint_slots_offset) == 72);
    assert!(core::mem::offset_of!(MpsPublisherConfigV1, reserved_v3) == 96);
    assert!(core::mem::offset_of!(MpsPublisherHostV1, reserved) == 32);
    assert!(core::mem::offset_of!(MpsPublisherHostV1, collider_count) == 48);
    assert!(core::mem::offset_of!(MpsPublisherHostV1, joint_slot) == 72);
    assert!(core::mem::offset_of!(MpsPublisherHostV1, reserved_v3) == 80);
};

// The tail starts where the shared body-slot prefix ends, and a 160-byte tail
// must still fit in front of a flags word at the end of the biggest slot this
// protocol has (a 256-byte flavour record leaves 56 bytes of tail room, which is
// what the rule below refuses rather than truncates).
const _: () = assert!(BODY_TAIL_OFFSET == 96);
const _: () = assert!(BODY_TAIL_CAPACITY.is_multiple_of(4));
// The two opaque regions start at the byte behind the seqlock generation, and
// their capacities are whole slot words because a tail is published as words.
const _: () = assert!(COLLIDER_TAIL_OFFSET == 8);
const _: () = assert!(JOINT_TAIL_OFFSET == 8);
const _: () = assert!(COLLIDER_TAIL_CAPACITY.is_multiple_of(4));
const _: () = assert!(JOINT_TAIL_CAPACITY.is_multiple_of(4));

// The status codes are a closed set: a host that receives something else is
// reading a newer library, and two codes must never collapse onto one value.
const _: () = assert!(
    PUBLISH_OK != PUBLISH_NULL_POINTER
        && PUBLISH_NULL_POINTER != PUBLISH_BAD_CONFIG
        && PUBLISH_BAD_CONFIG != PUBLISH_BAD_RECORD
        && PUBLISH_BAD_RECORD != PUBLISH_HOST_ERROR
        && PUBLISH_HOST_ERROR != PUBLISH_PANIC
        && PUBLISH_PANIC != PUBLISH_SPLIT_LAYOUT
);
