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
//! tail at [`BODY_TAIL_OFFSET`]), the flags word offset the configuration
//! supplies, and the frame/count words the configuration supplies. The tail fills
//! the slot's unmodelled region, which spans the flags word — the bytes in front
//! of it first, then the bytes behind it — so a flavour whose payload straddles
//! its flags word is expressible without the library knowing what any of those
//! bytes mean. The driver does not know what a body is, what a flavour's tail
//! means, or where the collider, joint and cold regions are — the latter three are
//! **not in contract v1 at all**, so a host that strips its publisher must keep
//! those regions host-side. Saying so here is deliberate: a publisher that
//! silently skipped a region would produce a frame whose bytes differ from the
//! in-tree one, which is exactly what this contract exists to prevent.
//!
//! # The frame, the count, and the order of the three steps
//!
//! 1. Move `frame_generation` to **odd** (via the host's `frame_begin` hook, if
//!    it has one, and the counter itself).
//! 2. Walk the bodies the host yields, writing each slot through the shared
//!    [`publish_slot`](crate::holes::publish_slot) writer. The change bit is
//!    computed there, against the bytes the slot holds *now* — one arena, one
//!    region, one writer, so those bytes are the previous published frame's.
//! 3. Publish the count and reclaim the slots the previous, longer frame filled,
//!    in the same order the in-tree [`crate::Arena::finish_body_flush`] uses, then move
//!    `frame_generation` back to **even**.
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
    BODY_TAIL_CAPACITY, BODY_TAIL_OFFSET, FLAVOUR_OPAQUE, FLAVOUR_RIGID_BODIES, MpsBodySlotV1,
    MpsPublisherConfigV1, MpsPublisherHostV1, PUBLISH_BAD_CONFIG, PUBLISH_BAD_RECORD,
    PUBLISH_HOST_ERROR, PUBLISH_NULL_POINTER, PUBLISH_OK, PUBLISH_PANIC, PUBLISH_SPLIT_LAYOUT,
    PUBLISHER_ABI_VERSION, publish_status_text,
};

use crate::header::{BODY_SLOT_FLAG_CHANGED, OFF_MAX_BODIES, REGION_HEADER_BYTES};
use crate::holes::{SlotPayload, publish_slot, push_narrow, push_wide};

/// Slot offset of the first published payload word: the seqlock generation word
/// is the only thing in front of it.
const BODY_SLOT_PAYLOAD: usize = 8;

/// The widest payload plan this driver can build.
///
/// A plan's word count is `(flags_offset - 8) / 4 + (stride - flags_offset - 4) /
/// 4`. The rigid-body slot (flags 128, stride 144) needs 33 words and the widest
/// record in the workspace (a 256-byte slot with the flags word at 152) needs 61,
/// so 64 words is room for both plus a little. A configuration above it is
/// refused with [`PUBLISH_BAD_CONFIG`] rather than truncated.
const MAX_PAYLOAD_WORDS: usize = 64;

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
    let (Some(body_count), Some(body_slot)) = (host.body_count, host.body_slot) else {
        // A vtable without the two data callbacks cannot produce a frame.
        return PUBLISH_BAD_CONFIG;
    };
    // The capacity comes from the arena's own header: it is the word the layout
    // was built from, so it is the only honest bound on how many slots exist.
    // SAFETY: `header_bytes` was validated to be at least the regional header, so
    // the `max_bodies` word is inside the arena.
    let max_bodies = unsafe { read_u32(arena, OFF_MAX_BODIES) };

    // The whole frame, including the reclaim tail, must fit in the buffer the
    // caller described.
    let slots_end =
        config.header_bytes as u64 + config.body_slot_stride as u64 * u64::from(max_bodies);
    if slots_end > arena_bytes {
        return PUBLISH_BAD_CONFIG;
    }

    // Step 1: the frame is open (odd) for as long as this driver writes slots.
    if let Some(frame_begin) = host.frame_begin {
        frame_begin(context);
    }
    // SAFETY: the caller guarantees the buffer contains the counter word.
    unsafe {
        bump_frame(arena, config);
    }

    let mut status = PUBLISH_OK;
    let mut count = 0u32;
    let count_status = body_count(context, &mut count);
    if count_status != 0 {
        status = PUBLISH_HOST_ERROR;
    } else {
        // The in-tree loop stops at the arena's capacity and publishes the
        // truncated count; the driver does the same instead of refusing a frame a
        // host could have fixed by capping its own list.
        let active = count.min(max_bodies);
        for index in 0..active {
            let mut record = MpsBodySlotV1::ZEROED;
            let answer = body_slot(context, index, &mut record);
            match answer {
                0 => continue,
                1 => {}
                _ => {
                    status = PUBLISH_HOST_ERROR;
                    break;
                }
            }
            if let Err(code) = validate_record(config, &record, active) {
                status = code;
                break;
            }
            // SAFETY: the record was validated against the configuration and the
            // arena's capacity, and the buffer is at least `slots_end` long.
            unsafe {
                write_record(arena, config, &record);
            }
        }
        if status == PUBLISH_OK {
            // SAFETY: `slots_end` bounds every slot this touches.
            unsafe {
                publish_count(arena, config, active, max_bodies);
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
/// call it before it maps anything (the mirror tests use it that way).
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
    let plan = slot_plan(config);
    if plan.words() > MAX_PAYLOAD_WORDS {
        return PUBLISH_BAD_CONFIG;
    }
    PUBLISH_OK
}

/// The slot's payload plan: everything after the generation word is compared and
/// published, the flags word is the one word the change bit belongs to.
fn slot_plan(config: &MpsPublisherConfigV1) -> SlotPayload {
    SlotPayload::new(
        BODY_SLOT_PAYLOAD,
        config.flags_offset as usize,
        config.body_slot_stride as usize,
    )
}

/// Whether one record may be published as it stands.
fn validate_record(
    config: &MpsPublisherConfigV1,
    record: &MpsBodySlotV1,
    active: u32,
) -> Result<(), i32> {
    // `config_status` already established `96 <= flags_offset` and
    // `flags_offset + 4 <= body_slot_stride`, so neither subtraction underflows:
    // the unmodelled region is what is left of the slot on both sides of the
    // flags word.
    let before_room = config.flags_offset as usize - BODY_TAIL_OFFSET;
    let after_room = config.body_slot_stride as usize - config.flags_offset as usize - 4;
    let tail_len = record.tail_len as usize;
    if tail_len > BODY_TAIL_CAPACITY
        || !tail_len.is_multiple_of(4)
        || tail_len > before_room + after_room
    {
        return Err(PUBLISH_BAD_RECORD);
    }
    // The published count has to cover every slot the frame writes: a record
    // beyond it would be a slot no host reads as part of this frame.
    if record.index >= active {
        return Err(PUBLISH_BAD_RECORD);
    }
    Ok(())
}

/// Build the payload words of one record and publish them through the shared
/// slot writer.
///
/// # Safety
///
/// The record must have passed [`validate_record`], and `arena` must point at
/// `arena_bytes` writable bytes whose header and slots the configuration
/// describes.
unsafe fn write_record(arena: *mut u8, config: &MpsPublisherConfigV1, record: &MpsBodySlotV1) {
    let plan = slot_plan(config);

    // The payload this frame publishes, in the slot's own word order. The push
    // order is the ascending slot-offset order the plan describes, which is why
    // the buffer the comparison and the write share cannot drift from the plan.
    let mut next = [0u32; MAX_PAYLOAD_WORDS];
    let mut cursor = 0usize;
    for value in record.position {
        push_wide(&mut next, &mut cursor, value.to_bits());
    }
    for value in record.linvel {
        push_wide(&mut next, &mut cursor, value.to_bits());
    }
    for value in record.angvel {
        push_wide(&mut next, &mut cursor, value.to_bits());
    }
    push_narrow(&mut next, &mut cursor, record.body_type);
    push_narrow(&mut next, &mut cursor, record.sleeping);
    push_wide(&mut next, &mut cursor, record.user_data);
    debug_assert_eq!(
        cursor * 4 + BODY_SLOT_PAYLOAD,
        BODY_TAIL_OFFSET,
        "the fixed prefix has to end where the flavour tail starts",
    );
    // The flavour's bytes, verbatim: this driver does not know what they mean.
    // They fill the slot's unmodelled region, which spans the flags word — the
    // bytes in front of it first, then the bytes behind it — and `validate_record`
    // established that `tail_len` fits between the two rooms.
    let tail_len = record.tail_len as usize;
    let before_room = config.flags_offset as usize - BODY_TAIL_OFFSET;
    let before_take = tail_len.min(before_room);
    let mut offset = 0usize;
    while offset < before_take {
        push_tail_word(&mut next, &mut cursor, &record.tail, offset);
        offset += 4;
    }
    // Everything the tail does not name in front of the flags word is published
    // as zero, so a host never reads a previous record's leftovers there.
    while cursor < plan.before_flags_words() {
        push_narrow(&mut next, &mut cursor, 0);
    }
    debug_assert_eq!(cursor, plan.before_flags_words());
    // The part of the tail behind the flags word, then zeros to the stride.
    while offset < tail_len {
        push_tail_word(&mut next, &mut cursor, &record.tail, offset);
        offset += 4;
    }
    while cursor < plan.words() {
        push_narrow(&mut next, &mut cursor, 0);
    }
    debug_assert_eq!(cursor, plan.words());

    // SAFETY: the slot index was validated against the arena's capacity, the
    // caller's buffer covers that many whole slots, and this driver is the only
    // writer for the duration of the frame.
    let slot = unsafe {
        arena.add(
            config.header_bytes as usize + record.index as usize * config.body_slot_stride as usize,
        )
    };
    // The host's bit(s) belong in the flags word; the change bit does not, because
    // only this writer has the previous bytes to compare against.
    unsafe {
        publish_slot(
            slot,
            plan,
            &next[..plan.words()],
            record.flags & !BODY_SLOT_FLAG_CHANGED,
            BODY_SLOT_FLAG_CHANGED,
        );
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

/// Publish the count and reclaim the slots the previous frame filled.
///
/// The order is the in-tree [`crate::Arena::finish_body_flush`]'s: the count goes out
/// first, then `[active .. previous)` is cleared to generation 0, so a slot that
/// left the body set has no stale payload and no stale position in the window.
/// `previous` is read from the published count word, which is what makes a
/// library-driven frame and an in-tree frame interchangeable on one arena.
///
/// # Safety
///
/// `arena` must point at at least `header_bytes + stride * max_bodies` writable
/// bytes and no other writer may run concurrently.
unsafe fn publish_count(
    arena: *mut u8,
    config: &MpsPublisherConfigV1,
    active: u32,
    max_bodies: u32,
) {
    // SAFETY: the body-count word was validated to lie inside the header.
    let previous = unsafe { read_u32(arena, config.body_count_offset as usize) };
    // SAFETY: the same word, inside the header; `Release` matches the in-tree
    // `set_header_u32`.
    unsafe {
        (*(arena.add(config.body_count_offset as usize) as *const AtomicU32))
            .store(active, Ordering::Release);
    }
    let mut index = active;
    let last = previous.min(max_bodies);
    while index < last {
        // SAFETY: `index < max_bodies`, so the slot is inside the buffer the
        // caller described.
        unsafe {
            let slot = arena.add(
                config.header_bytes as usize + index as usize * config.body_slot_stride as usize,
            );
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
    assert!(BODY_SLOT_PAYLOAD == core::mem::size_of::<u64>());
    assert!(BODY_TAIL_OFFSET == 96);
    // The rigid-body flavour fits: 33 words, a 32-byte tail and flags at 128.
    assert!(BODY_TAIL_CAPACITY >= 32);
};
