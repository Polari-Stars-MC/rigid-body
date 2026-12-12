//! `mps_arena::publish` — the record-driven publisher, and the mode library's
//! second exported entry.
//!
//! # Why this module exists
//!
//! `mps-arena` owns the arena protocol: the header wire format, the slot writers
//! and the seqlock windows. The *payload* — reading `RigidBodySet` (or a cosmos
//! world) and deciding what the numbers are — stayed in the payload crate,
//! because that state is private to it. The consequence was that a host built
//! without the publisher could not hand the job to a library that had one: there
//! was no seam to hand anything across.
//!
//! This module is that seam, from the protocol side. The host fills a stream of
//! plain [`MpsBodySlotV1`] records through the [`MpsPublisherHostV1`] vtable and
//! this driver does everything else: it addresses the slot from a base pointer
//! and a stride, builds the payload words in the slot's own word order, publishes
//! them inside the seqlock window with the changed bit computed against the
//! slot's previous bytes, writes the body count, reclaims the slots a shrunken
//! frame left behind, and moves the frame counter around the whole thing.
//!
//! The contract lives in [`mps_mode_abi::publish`] — structs, status codes and
//! the symbol name — because a host that has never heard of this crate links it
//! too. What is here is the *behaviour*: the one place that turns records into
//! slot bytes, so "publish through the library" is the same writer the in-tree
//! path uses rather than a second implementation of it.
//!
//! # It is a driver, not a payload
//!
//! The driver knows three things: the shared body-slot prefix (position at 8,
//! the velocities after it, the kind/sleep words, `user_data`, then the flavour's
//! tail at [`BODY_TAIL_OFFSET`]), the geometry every region of the frame is
//! described by (a base, a stride, a flags word, a count word and a capacity), and
//! the number of steps a frame has. The tail fills the slot's unmodelled region,
//! which spans the flags word — the bytes in front of it first, then the bytes
//! behind it — so a flavour whose payload straddles its flags word is expressible
//! without the library knowing what any of those bytes mean.
//!
//! The collider and joint regions are even less interpreted than that: the driver
//! writes **no** word of them itself, so their records' tails start at
//! [`COLLIDER_TAIL_OFFSET`] / [`JOINT_TAIL_OFFSET`], the byte behind the seqlock
//! generation, and the host's payload is the whole record. What the driver still
//! does own for every region is the seqlock window, the computed changed bit, the
//! published count and the reclaim of the slots a shrunken frame left behind — so
//! all three regions go dirty only through the same [`
//! publish_slot`](crate::holes::publish_slot) rule.
//!
//! The cold body records, the body handle map, the event ring, the force-report
//! regions and the integration parameters are **not** in the contract at all, so a
//! host that delegates its publisher still publishes those itself. Saying so here
//! is deliberate: a publisher that silently skipped a region would produce a frame
//! whose bytes differ from the in-tree one, which is exactly what this contract
//! exists to prevent.
//!
//! # The frame, the count, and the order of the steps
//!
//! 1. Move `frame_generation` to **odd** (via the host's `frame_begin` hook, if
//!    it has one, and the counter itself).
//! 2. Walk the bodies the host yields, then its colliders, then its joints — each
//!    region only when the configuration declares it — writing every slot through
//!    the shared [`publish_slot`](crate::holes::publish_slot) writer. The change
//!    bit is computed there, against the bytes the slot holds *now* — one arena,
//!    one region, one writer, so those bytes are the previous published frame's.
//!    A record the host answers "skip" for is left exactly as it was.
//! 3. Publish the three counts and reclaim the slots the previous, longer frame
//!    filled, in the same order the in-tree [`crate::Arena::finish_body_flush`] /
//!    `finish_collider_flush` / `finish_joint_flush` use, then move
//!    `frame_generation` back to **even**.
//!
//! The counts are published only when the whole frame was written: a refused
//! record stops the frame before any count moves, so a reader never sees "three
//! hundred colliders" pointing at a region whose tail records were not published.
//! The previous counts are read from the header words the configuration names, not
//! from library-side state: the word the host reads is the word that says what the
//! previous frame published, so the reclaim range is `[active .. previous)` no
//! matter which side wrote it last. That is also why a library-driven frame and an
//! in-tree frame interleave correctly on one arena.
//!
//! The previous count is read from the header word at [`MpsPublisherConfigV1`]'s
//! `body_count_offset`, not from library-side state: the word the host reads is
//! the word that says what the previous frame published, so the reclaim range is
//! `[active .. previous)` no matter which side wrote it last. That is also why a
//! library-driven frame and an in-tree frame interleave correctly on one arena.
//!
//! # One contiguous buffer
//!
//! `arena` + `arena_bytes` describe **one** mapping, and every slot address is
//! `arena + header_bytes + index * body_slot_stride`. A segmented arena is
//! several allocations, and the v1 contract has no segment table, so a host with
//! one must not delegate ([`PUBLISH_SPLIT_LAYOUT`](mps_mode_abi::publish::PUBLISH_SPLIT_LAYOUT) is the code it reports before
//! calling this driver).
//!
//! # Panics
//!
//! The exported entry is called from inside the host's step, so an unwind through
//! the host's frame would be undefined behaviour. The entry therefore catches
//! every panic and answers [`PUBLISH_PANIC`]; the frame it was in the middle of is
//! left incomplete, which the code states instead of hiding.

use core::ffi::c_void;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

// The contract is `mps_mode_abi::publish`'s, and it is re-exported here because
// this is the module that *implements* it: a host that links this crate can name
// the structs it has to fill and the codes it has to handle without also naming
// the contract crate, and there is still exactly one definition of each type.
pub use mps_mode_abi::publish::{
    BODY_TAIL_CAPACITY, BODY_TAIL_OFFSET, COLLIDER_TAIL_CAPACITY, COLLIDER_TAIL_OFFSET,
    FLAVOUR_OPAQUE, FLAVOUR_RIGID_BODIES, JOINT_TAIL_CAPACITY, JOINT_TAIL_OFFSET, MpsBodySlotV1,
    MpsColliderSlotV1, MpsJointSlotV1, MpsPublisherConfigV1, MpsPublisherHostV1,
    PUBLISH_BAD_CONFIG, PUBLISH_BAD_RECORD, PUBLISH_HOST_ERROR, PUBLISH_NULL_POINTER, PUBLISH_OK,
    PUBLISH_PANIC, PUBLISH_SPLIT_LAYOUT, PUBLISHER_ABI_VERSION, publish_status_text,
};

use crate::header::{
    BODY_SLOT_FLAG_CHANGED, COLLIDER_SLOT_FLAG_CHANGED, JOINT_FLAG_CHANGED, OFF_MAX_BODIES,
    REGION_HEADER_BYTES,
};
use crate::holes::{SlotPayload, publish_slot, push_narrow, push_wide};

/// Slot offset of the first published payload word: the seqlock generation word
/// is the only thing in front of it, in all three regions.
const SLOT_PAYLOAD_OFFSET: usize = 8;

/// The widest payload plan this driver can build.
///
/// A plan's word count is `(flags_offset - 8) / 4 + (stride - flags_offset - 4) /
/// 4`. The rigid-body slot (flags 128, stride 144) needs 33 words, the collider
/// record (flags 80, stride 96) 21, the joint record (flags 20, stride 128) 29, and
/// the widest record in the workspace (a 256-byte slot with the flags word at 152)
/// needs 61, so 64 words is room for all of them plus a little. A configuration
/// above it is refused with [`PUBLISH_BAD_CONFIG`] rather than truncated.
const MAX_PAYLOAD_WORDS: usize = 64;

/// One record region of a frame: where its slots are, how wide they are, which
/// word carries the changed bit, and where its published count lives.
///
/// One type describes all three regions — the hot body slots, the collider slots
/// and the joint records — because the only thing that differs between them is
/// *which bytes the record format owns*, which [`tail_offset`](Self::tail_offset)
/// states: the body region keeps a fixed prefix the driver writes itself, the two
/// opaque regions hand the whole payload to the host.
#[derive(Clone, Copy)]
struct Region {
    /// Arena byte offset of slot 0.
    slots_offset: usize,
    /// Bytes per slot.
    slot_stride: usize,
    /// Slot byte offset of the flags word the changed bit belongs to.
    flags_offset: usize,
    /// Slot byte offset where the record's opaque tail starts.
    tail_offset: usize,
    /// Arena byte offset of the region's `u32` published count.
    count_offset: usize,
    /// Slots the region holds: the bound every walk and every reclaim obeys.
    capacity: u32,
    /// The changed bit of this region's records.
    changed_bit: u32,
}

impl Region {
    /// The compared payload plan of one slot of this region.
    ///
    /// Only valid once [`region_status`] accepted the geometry, because the plan's
    /// arithmetic subtracts the two offsets it is given.
    const fn plan(self) -> SlotPayload {
        SlotPayload::new(SLOT_PAYLOAD_OFFSET, self.flags_offset, self.slot_stride)
    }

    /// Bytes an opaque tail may place in front of the flags word.
    ///
    /// Called only after [`region_status`] established `tail_offset <=
    /// flags_offset`, so the subtraction cannot underflow.
    const fn before_room(self) -> usize {
        self.flags_offset - self.tail_offset
    }

    /// Bytes an opaque tail may place behind the flags word.
    const fn after_room(self) -> usize {
        self.slot_stride - self.flags_offset - 4
    }

    /// Whether a 4-byte-word tail of `tail_len` bytes fits one whole slot.
    const fn accepts_tail(self, tail_len: usize) -> bool {
        tail_len.is_multiple_of(4) && tail_len <= self.before_room() + self.after_room()
    }

    /// Arena byte offset of slot `index`.
    fn slot_offset(self, index: u32) -> usize {
        self.slots_offset + index as usize * self.slot_stride
    }

    /// Arena byte offset one past the region's last slot.
    fn end(self) -> u64 {
        self.slots_offset as u64 + self.slot_stride as u64 * u64::from(self.capacity)
    }
}

/// What the driver needs from one record, whichever region it belongs to.
///
/// The walk, the validation and the slot write are one implementation for all
/// three regions; a region joins it by saying what its record carries, never by
/// restating the seqlock window, the count or the reclaim.
trait RegionRecord {
    /// Ceiling on this record's `tail_len`, from the contract.
    const TAIL_CAPACITY: usize;

    /// A record with every field zero, the starting point a host callback fills.
    fn zeroed() -> Self;

    /// Arena slot index this record names.
    fn index(&self) -> u32;

    /// The flags word the host supplies, without the changed bit.
    fn flags(&self) -> u32;

    /// The record's opaque bytes.
    fn tail(&self) -> &[u8];

    /// How many of [`tail`](Self::tail) belong to this record.
    fn tail_len(&self) -> usize;

    /// Push the words the record format owns in front of the tail.
    ///
    /// The body slot has a fixed prefix the driver writes itself; the collider and
    /// joint records have none, because the library interprets no word of them.
    /// `tail_word` is the word index the tail must start at, so an implementation
    /// that pushes a prefix and one that pushes nothing are both checked against
    /// the configuration's geometry.
    fn push_prefix(&self, next: &mut [u32], cursor: &mut usize, tail_word: usize);
}

impl RegionRecord for MpsBodySlotV1 {
    const TAIL_CAPACITY: usize = BODY_TAIL_CAPACITY;

    fn zeroed() -> Self {
        Self::ZEROED
    }

    fn index(&self) -> u32 {
        self.index
    }

    fn flags(&self) -> u32 {
        self.flags
    }

    fn tail(&self) -> &[u8] {
        &self.tail
    }

    fn tail_len(&self) -> usize {
        self.tail_len as usize
    }

    fn push_prefix(&self, next: &mut [u32], cursor: &mut usize, tail_word: usize) {
        for value in self.position {
            push_wide(next, cursor, value.to_bits());
        }
        for value in self.linvel {
            push_wide(next, cursor, value.to_bits());
        }
        for value in self.angvel {
            push_wide(next, cursor, value.to_bits());
        }
        push_narrow(next, cursor, self.body_type);
        push_narrow(next, cursor, self.sleeping);
        push_wide(next, cursor, self.user_data);
        debug_assert_eq!(
            *cursor, tail_word,
            "the fixed prefix has to end where the flavour tail starts",
        );
    }
}

impl RegionRecord for MpsColliderSlotV1 {
    const TAIL_CAPACITY: usize = COLLIDER_TAIL_CAPACITY;

    fn zeroed() -> Self {
        Self::ZEROED
    }

    fn index(&self) -> u32 {
        self.index
    }

    fn flags(&self) -> u32 {
        self.flags
    }

    fn tail(&self) -> &[u8] {
        &self.tail
    }

    fn tail_len(&self) -> usize {
        self.tail_len as usize
    }

    fn push_prefix(&self, _next: &mut [u32], cursor: &mut usize, tail_word: usize) {
        // The collider slot's first payload byte is the tail's first byte.
        debug_assert_eq!(*cursor, tail_word);
        debug_assert_eq!(tail_word, 0, "no collider word belongs to the driver");
    }
}

impl RegionRecord for MpsJointSlotV1 {
    const TAIL_CAPACITY: usize = JOINT_TAIL_CAPACITY;

    fn zeroed() -> Self {
        Self::ZEROED
    }

    fn index(&self) -> u32 {
        self.index
    }

    fn flags(&self) -> u32 {
        self.flags
    }

    fn tail(&self) -> &[u8] {
        &self.tail
    }

    fn tail_len(&self) -> usize {
        self.tail_len as usize
    }

    fn push_prefix(&self, _next: &mut [u32], cursor: &mut usize, tail_word: usize) {
        // The joint record's first payload byte is the tail's first byte.
        debug_assert_eq!(*cursor, tail_word);
        debug_assert_eq!(tail_word, 0, "no joint word belongs to the driver");
    }
}

/// One whole publication frame, from records the host yields.
///
/// # Safety
///
/// `arena` must point at `arena_bytes` writable bytes that are the arena the
/// configuration describes, and it must be the only writer for the duration of
/// the call (the seqlock the driver uses says "stable to a reader", not "safe
/// against a second writer"). `config` and `host` must point at initialised
/// values that live for the call, and every callback in `host` must obey the
/// same rule for `context`. The caller keeps all of them alive; the driver
/// copies what it needs and never retains a pointer.
///
/// `arena_bytes` shorter than `config.header_bytes` is refused with
/// [`PUBLISH_BAD_CONFIG`] before any header word is read, so a host that
/// describes an empty or truncated mapping cannot make the driver read past the
/// bytes it described.
unsafe fn publish_frame(
    arena: *mut u8,
    arena_bytes: u64,
    config: *const MpsPublisherConfigV1,
    host: *const MpsPublisherHostV1,
    context: *mut c_void,
) -> i32 {
    // SAFETY: the caller guarantees both pointers are valid and live for the call.
    let config = unsafe { &*config };
    let host = unsafe { &*host };

    let status = config_status(config);
    if status != PUBLISH_OK {
        return status;
    }
    // The buffer has to cover the header before the driver reads one header word:
    // `header_bytes` is the length the layout was built with, but `arena_bytes` is
    // the length the caller actually mapped. A call with a shorter (or zero)
    // length would otherwise read `max_bodies` below past the end of the buffer
    // the caller described. The regional bounds checked further down cannot cover
    // this, because they are computed from the capacities this read supplies.
    if arena_bytes < u64::from(config.header_bytes) {
        return PUBLISH_BAD_CONFIG;
    }
    let (Some(body_count), Some(body_slot)) = (host.body_count, host.body_slot) else {
        // A vtable without the two body callbacks cannot produce a frame, however
        // the optional regions are described.
        return PUBLISH_BAD_CONFIG;
    };
    // The optional regions: a configuration that declares one must be served by
    // both of its callbacks, and one that declares none is not served at all — the
    // frame is then exactly the frame version 2 published.
    let collider_callbacks = match (
        collider_region(config),
        host.collider_count,
        host.collider_slot,
    ) {
        (None, _, _) => None,
        (Some(region), Some(count), Some(slot)) => Some((region, count, slot)),
        (Some(_), _, _) => return PUBLISH_BAD_CONFIG,
    };
    let joint_callbacks = match (joint_region(config), host.joint_count, host.joint_slot) {
        (None, _, _) => None,
        (Some(region), Some(count), Some(slot)) => Some((region, count, slot)),
        (Some(_), _, _) => return PUBLISH_BAD_CONFIG,
    };

    // The body capacity comes from the arena's own header: it is the word the
    // layout was built from, so it is the only honest bound on how many body slots
    // exist. The two optional regions state their capacities in the configuration,
    // because not every flavour publishes a capacity word for them.
    // SAFETY: `header_bytes` was validated to be at least the regional header, so
    // the `max_bodies` word is inside the arena.
    let max_bodies = unsafe { read_u32(arena, OFF_MAX_BODIES) };
    let body_region = body_region(config, max_bodies);

    // The whole frame, including the reclaim tail of every region, must fit in the
    // buffer the caller described.
    let regions = core::iter::once(body_region)
        .chain(collider_callbacks.map(|(region, ..)| region))
        .chain(joint_callbacks.map(|(region, ..)| region));
    for region in regions {
        if region.end() > arena_bytes {
            return PUBLISH_BAD_CONFIG;
        }
    }

    // Step 1: the frame is open (odd) for as long as this driver writes slots.
    if let Some(frame_begin) = host.frame_begin {
        frame_begin(context);
    }
    // SAFETY: the caller guarantees the buffer contains the counter word.
    unsafe {
        bump_frame(arena, config);
    }

    // Step 2, in the order a reader needs it: bodies, then colliders, then joints.
    // A region the host does not yield stops the frame where it stopped, and the
    // counts below are then not published at all.
    // SAFETY: every region passed the buffer check above, and this driver is the
    // only writer for the duration of the frame.
    let (body_active, mut status) =
        unsafe { walk_region(arena, body_region, context, body_count, body_slot) };
    let mut collider_active = 0u32;
    let mut joint_active = 0u32;
    if status == PUBLISH_OK
        && let Some((region, count, slot)) = collider_callbacks
    {
        let (active, code) = unsafe { walk_region(arena, region, context, count, slot) };
        collider_active = active;
        status = code;
    }
    if status == PUBLISH_OK
        && let Some((region, count, slot)) = joint_callbacks
    {
        let (active, code) = unsafe { walk_region(arena, region, context, count, slot) };
        joint_active = active;
        status = code;
    }

    if status == PUBLISH_OK {
        // SAFETY: every region here passed the buffer check above, and this driver
        // is the only writer for the duration of the frame.
        unsafe {
            publish_count(arena, body_region, body_active);
            if let Some((region, ..)) = collider_callbacks {
                publish_count(arena, region, collider_active);
            }
            if let Some((region, ..)) = joint_callbacks {
                publish_count(arena, region, joint_active);
            }
        }
    }

    // Step 3 always runs: a frame counter left odd would make every host reader
    // retry forever, so the frame is closed even when the frame itself failed.
    // SAFETY: the caller guarantees the buffer contains the counter word.
    unsafe {
        bump_frame(arena, config);
    }
    if let Some(frame_end) = host.frame_end {
        frame_end(context);
    }
    status
}

/// The one symbol `mps-arena` exports for the publisher:
/// `fn(*mut u8, u64, *const MpsPublisherConfigV1, *const MpsPublisherHostV1,
/// *mut c_void) -> i32`.
///
/// The name is in [`mps_mode_abi::publish::ARENA_PUBLISH_SYMBOL`] (with the
/// trailing `NUL` a `dlsym`-shaped lookup wants), and it is distinct from
/// `mps_arena_mode_descriptor_v1` for the same reason the two mode descriptors
/// are distinct: this crate's `rlib` and its `cdylib` carry the same names, and a
/// host resolves the entry it needs by name.
///
/// Returns one of the `PUBLISH_*` codes from [`mps_mode_abi::publish`]:
/// [`PUBLISH_OK`] when the whole frame was published, and otherwise the first
/// thing that stopped it, with the frame counter left closed (even).
///
/// # Safety
///
/// The C signature has no notion of `unsafe`, so a host that resolves the symbol
/// owes exactly the contract's invariant: `arena` must point at `arena_bytes`
/// writable bytes of the arena the configuration describes, `config` and `host`
/// must point at initialised values, and every callback in `host` must be valid
/// for `context`. The marker is on the Rust signature because a Rust caller must
/// uphold the same rule, and no amount of checking inside can prove it from a
/// bare pointer.
///
/// # Why there is no `ffi_guard` here
///
/// The repository rule is that an `extern "C"` entry may not let a panic cross
/// the boundary, and every entry that does work is wrapped in `ffi_guard` for it.
/// That helper belongs to `mps-core` (it writes that crate's thread-local error
/// slot); this crate depends on nothing, so the barrier is the `catch_unwind`
/// below, which is the same mechanism: a panic anywhere in the driver ends as
/// [`PUBLISH_PANIC`] instead of unwinding into the host's step.
///
/// The barrier covers this crate's own code. A panic *inside a host callback*
/// cannot be caught here at all: the callback is an `extern "C" fn`, and Rust
/// aborts a panic that would unwind through one. That is why the provider in
/// `mps-core` wraps each of its callbacks in `ffi_guard` — the barrier belongs on
/// the side that owns the code which might panic.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_arena_publish_frame_v1(
    arena: *mut u8,
    arena_bytes: u64,
    config: *const MpsPublisherConfigV1,
    host: *const MpsPublisherHostV1,
    context: *mut c_void,
) -> i32 {
    let outcome = catch_unwind(AssertUnwindSafe(|| {
        if arena.is_null() || config.is_null() || host.is_null() {
            return PUBLISH_NULL_POINTER;
        }
        // SAFETY: the three pointers were just checked non-null, and the rest of
        // the invariant is this function's `# Safety` section.
        unsafe { publish_frame(arena, arena_bytes, config, host, context) }
    }));
    match outcome {
        Ok(status) => status,
        Err(_) => PUBLISH_PANIC,
    }
}

/// Whether the configuration describes a slot this driver can write at all.
///
/// Pure arithmetic over the configuration: no pointer is touched, so the host can
/// call it before it maps anything (the mirror tests use it that way). The one
/// thing it cannot check is the body capacity, which is a header word: that is
/// checked by [`body_region`]'s caller along with the buffer bound of every
/// region.
fn config_status(config: &MpsPublisherConfigV1) -> i32 {
    if config.abi_version != PUBLISHER_ABI_VERSION {
        return PUBLISH_BAD_CONFIG;
    }
    // The body count is read from the regional header, so a configuration that
    // does not even have one cannot be published into.
    if (config.header_bytes as usize) < REGION_HEADER_BYTES
        || !config.header_bytes.is_multiple_of(8)
    {
        return PUBLISH_BAD_CONFIG;
    }
    // A word is the unit of the plan: the flags word, the stride and the tail all
    // have to be whole 4-byte words for `SlotPayload`'s arithmetic to describe
    // this slot.
    if !config.flags_offset.is_multiple_of(4)
        || !config.body_slot_stride.is_multiple_of(4)
        || !config.body_count_offset.is_multiple_of(4)
        || !config.frame_generation_offset.is_multiple_of(8)
    {
        return PUBLISH_BAD_CONFIG;
    }
    // The tail starts at 96 and the flags word has to be behind it, inside the
    // slot.
    if (config.flags_offset as usize) < BODY_TAIL_OFFSET
        || config.flags_offset + 4 > config.body_slot_stride
    {
        return PUBLISH_BAD_CONFIG;
    }
    // The frame counter and the count must lie inside the header: a
    // configuration that names a word outside it would write into a slot.
    if config.frame_generation_offset + 8 > config.header_bytes
        || config.body_count_offset + 4 > config.header_bytes
    {
        return PUBLISH_BAD_CONFIG;
    }
    let plan = SlotPayload::new(
        SLOT_PAYLOAD_OFFSET,
        config.flags_offset as usize,
        config.body_slot_stride as usize,
    );
    if plan.words() > MAX_PAYLOAD_WORDS {
        return PUBLISH_BAD_CONFIG;
    }
    // The optional regions, each of them all-or-nothing: a declared one has to
    // describe a whole slot, and its count word has to live inside the header.
    for region in [collider_region(config), joint_region(config)]
        .into_iter()
        .flatten()
    {
        if region_status(region, config.header_bytes) != PUBLISH_OK {
            return PUBLISH_BAD_CONFIG;
        }
    }
    PUBLISH_OK
}

/// Whether one region's geometry describes slots this driver can write.
///
/// The body region is built after the header's capacity word is read, so this has
/// to work for it too: it is pure over the numbers a [`Region`] carries.
fn region_status(region: Region, header_bytes: u32) -> i32 {
    if !region.slot_stride.is_multiple_of(4)
        || !region.flags_offset.is_multiple_of(4)
        || !region.tail_offset.is_multiple_of(4)
        || !region.count_offset.is_multiple_of(4)
    {
        return PUBLISH_BAD_CONFIG;
    }
    // The tail has to start at or in front of the flags word, and the flags word
    // has to be the last word of the slot at the earliest.
    if region.flags_offset < region.tail_offset || region.flags_offset + 4 > region.slot_stride {
        return PUBLISH_BAD_CONFIG;
    }
    if region.plan().words() > MAX_PAYLOAD_WORDS {
        return PUBLISH_BAD_CONFIG;
    }
    // The count word is a header word: one outside the header would be a slot.
    if region.count_offset + 4 > header_bytes as usize {
        return PUBLISH_BAD_CONFIG;
    }
    PUBLISH_OK
}

/// The hot body region: the one region whose base the header size states and whose
/// capacity comes from the arena header's own `max_bodies` word.
///
/// Called only after [`config_status`] accepted the body words, so `flags_offset
/// >= BODY_TAIL_OFFSET` and the plan arithmetic cannot underflow.
fn body_region(config: &MpsPublisherConfigV1, max_bodies: u32) -> Region {
    Region {
        slots_offset: config.header_bytes as usize,
        slot_stride: config.body_slot_stride as usize,
        flags_offset: config.flags_offset as usize,
        tail_offset: BODY_TAIL_OFFSET,
        count_offset: config.body_count_offset as usize,
        capacity: max_bodies,
        changed_bit: BODY_SLOT_FLAG_CHANGED,
    }
}

/// The collider region the configuration describes, or `None` when it declares
/// none (a zero stride).
fn collider_region(config: &MpsPublisherConfigV1) -> Option<Region> {
    if config.collider_slot_stride == 0 {
        return None;
    }
    Some(Region {
        slots_offset: config.collider_slots_offset as usize,
        slot_stride: config.collider_slot_stride as usize,
        flags_offset: config.collider_flags_offset as usize,
        tail_offset: COLLIDER_TAIL_OFFSET,
        count_offset: config.collider_count_offset as usize,
        capacity: config.collider_capacity,
        changed_bit: COLLIDER_SLOT_FLAG_CHANGED,
    })
}

/// The joint region the configuration describes, or `None` when it declares none
/// (a zero stride).
fn joint_region(config: &MpsPublisherConfigV1) -> Option<Region> {
    if config.joint_slot_stride == 0 {
        return None;
    }
    Some(Region {
        slots_offset: config.joint_slots_offset as usize,
        slot_stride: config.joint_slot_stride as usize,
        flags_offset: config.joint_flags_offset as usize,
        tail_offset: JOINT_TAIL_OFFSET,
        count_offset: config.joint_count_offset as usize,
        capacity: config.joint_capacity,
        changed_bit: JOINT_FLAG_CHANGED,
    })
}

/// Whether one record may be published as it stands.
fn validate_record<R: RegionRecord>(region: Region, record: &R, active: u32) -> Result<(), i32> {
    let tail_len = record.tail_len();
    if tail_len > R::TAIL_CAPACITY || !region.accepts_tail(tail_len) {
        return Err(PUBLISH_BAD_RECORD);
    }
    // The published count has to cover every slot the frame writes: a record
    // beyond it would be a slot no host reads as part of this frame.
    if record.index() >= active {
        return Err(PUBLISH_BAD_RECORD);
    }
    Ok(())
}

/// Walk one region: ask the host for its records and publish the ones it yields.
///
/// Answers the number of records the frame covers and the status of the walk. A
/// callback that answers "skip" leaves the slot untouched; anything but `0` or `1`
/// is [`PUBLISH_HOST_ERROR`], and a record the slot cannot carry is
/// [`PUBLISH_BAD_RECORD`] — both stop the walk at that record, exactly like the
/// in-tree writer stops at the arena's capacity.
///
/// # Safety
///
/// `arena` must point at `arena_bytes` writable bytes whose header and all three
/// regions the configuration describes, and `region.end()` must be inside it.
unsafe fn walk_region<R: RegionRecord>(
    arena: *mut u8,
    region: Region,
    context: *mut c_void,
    count: extern "C" fn(context: *mut c_void, out: *mut u32) -> i32,
    slot: extern "C" fn(context: *mut c_void, index: u32, out: *mut R) -> i32,
) -> (u32, i32) {
    let mut total = 0u32;
    if count(context, &mut total) != 0 {
        return (0, PUBLISH_HOST_ERROR);
    }
    // The in-tree loops stop at the region's capacity and publish the truncated
    // count; the driver does the same instead of refusing a frame a host could have
    // fixed by capping its own list.
    let active = total.min(region.capacity);
    for index in 0..active {
        let mut record = R::zeroed();
        match slot(context, index, &mut record) {
            0 => continue,
            1 => {}
            _ => return (active, PUBLISH_HOST_ERROR),
        }
        if let Err(code) = validate_record(region, &record, active) {
            return (active, code);
        }
        // SAFETY: the record was validated against this region's geometry, and the
        // buffer covers the region (checked before the frame was opened).
        unsafe {
            write_record(arena, region, &record);
        }
    }
    (active, PUBLISH_OK)
}

/// Build the payload words of one record and publish them through the shared
/// slot writer.
///
/// # Safety
///
/// The record must have passed [`validate_record`], and `arena` must point at
/// `arena_bytes` writable bytes whose header and slots the configuration
/// describes.
unsafe fn write_record<R: RegionRecord>(arena: *mut u8, region: Region, record: &R) {
    let plan = region.plan();

    // The payload this frame publishes, in the slot's own word order. The push
    // order is the ascending slot-offset order the plan describes, which is why
    // the buffer the comparison and the write share cannot drift from the plan.
    let mut next = [0u32; MAX_PAYLOAD_WORDS];
    let mut cursor = 0usize;
    // The word the tail has to start at: the configuration says where the record
    // format's part of the slot ends, so an implementation whose prefix is too long
    // or too short is caught in a debug build.
    let tail_word = (region.tail_offset - SLOT_PAYLOAD_OFFSET) / 4;
    record.push_prefix(&mut next, &mut cursor, tail_word);
    fill_tail(
        &mut next,
        &mut cursor,
        plan,
        record.tail(),
        record.tail_len(),
    );
    debug_assert_eq!(cursor, plan.words());

    // SAFETY: the slot index was validated against the region's capacity, the
    // caller's buffer covers that many whole slots, and this driver is the only
    // writer for the duration of the frame.
    let slot = unsafe { arena.add(region.slot_offset(record.index())) };
    // The host's bit(s) belong in the flags word; the change bit does not, because
    // only this writer has the previous bytes to compare against.
    unsafe {
        publish_slot(
            slot,
            plan,
            &next[..plan.words()],
            record.flags() & !region.changed_bit,
            region.changed_bit,
        );
    }
}

/// Fill a record's unmodelled region with its opaque tail, zeroing the rest.
///
/// The tail is published in slot order: the bytes in front of the flags word
/// first, then the bytes behind it, so a record whose payload straddles the flags
/// word is expressible. Every slot byte the tail does not name — in front of the
/// flags word or behind it — is published as zero, so a host never reads a previous
/// record's leftovers there.
fn fill_tail(
    next: &mut [u32],
    cursor: &mut usize,
    plan: SlotPayload,
    tail: &[u8],
    tail_len: usize,
) {
    let before_words = plan.before_flags_words();
    // Bytes the tail may place in front of the flags word: the room the
    // configuration leaves it, which is what `region_status` validated.
    let before_take = tail_len.min((before_words - *cursor) * 4);
    let mut offset = 0usize;
    while offset < before_take {
        push_tail_word(next, cursor, tail, offset);
        offset += 4;
    }
    while *cursor < before_words {
        push_narrow(next, cursor, 0);
    }
    debug_assert_eq!(*cursor, before_words);
    // The part of the tail behind the flags word, then zeros to the stride.
    while offset < tail_len {
        push_tail_word(next, cursor, tail, offset);
        offset += 4;
    }
    while *cursor < plan.words() {
        push_narrow(next, cursor, 0);
    }
}

/// Append the four `tail` bytes at `offset` as one slot word.
///
/// The counterpart of [`push_narrow`] for the opaque tail: the bytes are copied
/// verbatim, in the slot's native byte order, and the driver never looks at what
/// they mean.
fn push_tail_word(buffer: &mut [u32], cursor: &mut usize, tail: &[u8], offset: usize) {
    push_narrow(
        buffer,
        cursor,
        u32::from_ne_bytes([
            tail[offset],
            tail[offset + 1],
            tail[offset + 2],
            tail[offset + 3],
        ]),
    );
}

/// Publish one region's count and reclaim the slots the previous frame filled.
///
/// The order is the in-tree [`crate::Arena::finish_body_flush`]'s: the count goes
/// out first, then `[active .. previous)` is cleared to generation 0, so a slot
/// that left the region has no stale payload and no stale position in the window.
/// `previous` is read from the published count word, which is what makes a
/// library-driven frame and an in-tree frame interchangeable on one arena.
///
/// # Safety
///
/// `arena` must point at least `region.end()` writable bytes, and no other writer
/// may run concurrently.
unsafe fn publish_count(arena: *mut u8, region: Region, active: u32) {
    // SAFETY: the count word was validated to lie inside the header.
    let previous = unsafe { read_u32(arena, region.count_offset) };
    // SAFETY: the same word, inside the header; `Release` matches the in-tree
    // `set_header_u32`.
    unsafe {
        (*(arena.add(region.count_offset) as *const AtomicU32)).store(active, Ordering::Release);
    }
    let mut index = active;
    let last = previous.min(region.capacity);
    while index < last {
        // SAFETY: `index < capacity`, so the slot is inside the buffer the caller
        // described.
        unsafe {
            let slot = arena.add(region.slot_offset(index));
            // Generation 0 is what a host reads as "empty slot"; `Release` matches
            // the in-tree `clear_body_slot`.
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
        index += 1;
    }
}

/// Move the frame counter one step: odd while a frame is being written, even when
/// it is closed.
///
/// A plain `fetch_add` on the published word, matching
/// [`crate::Arena::begin_frame`] / [`Arena::end_frame`]
/// exactly, so a frame published through this driver and one published in-tree
/// are indistinguishable to a host reading the counter.
///
/// # Safety
///
/// `arena` must point at a writable buffer that contains the counter word the
/// configuration names.
unsafe fn bump_frame(arena: *mut u8, config: &MpsPublisherConfigV1) {
    // SAFETY: the counter word was validated to lie inside the header.
    unsafe {
        (*(arena.add(config.frame_generation_offset as usize) as *const AtomicU64))
            .fetch_add(1, Ordering::Release);
    }
}

/// Read one `u32` header word, `Acquire` like [`crate::Arena::header_u32`].
///
/// # Safety
///
/// `arena` must point at a readable buffer containing `offset .. offset + 4`.
unsafe fn read_u32(arena: *mut u8, offset: usize) -> u32 {
    // SAFETY: the caller guarantees the word is inside the buffer.
    unsafe { (&*(arena.add(offset) as *const AtomicU32)).load(Ordering::Acquire) }
}

const _: () = {
    // The driver writes the shared body-slot prefix, so the plan start has to be
    // the byte after the seqlock generation and the tail has to start at the end
    // of that prefix.
    assert!(SLOT_PAYLOAD_OFFSET == core::mem::size_of::<u64>());
    assert!(BODY_TAIL_OFFSET == 96);
    // The rigid-body flavour fits: 33 words, a 32-byte tail and flags at 128.
    assert!(BODY_TAIL_CAPACITY >= 32);
    // The two opaque regions start right behind the generation word, because the
    // driver writes none of their words: a tail that started later would leave
    // bytes no one publishes.
    assert!(COLLIDER_TAIL_OFFSET == SLOT_PAYLOAD_OFFSET);
    assert!(JOINT_TAIL_OFFSET == SLOT_PAYLOAD_OFFSET);
};
