//! `mps_arena::holes` — body slots, collider slots, joint records, the body
//! handle map and the per-force-type breakdown.
//!
//! The "holes" naming: the body and collider slot arrays and the joint-record
//! array are the variably-populated "holes" inside the arena's contiguous
//! layout, written by the engine after each step and read by the host with no
//! FFI call at all.
//!
//! # Slot writers are wire-format code, not physics
//!
//! Everything here takes plain numbers (`f64`, `u32`, `u64`) and writes them at
//! fixed offsets. Reading rapier's (or cosmos's) state and deciding what those
//! numbers are is the payload crate's job: an arena that carries a coordinate
//! index in its slot instead of a pose uses the same seqlock protocol and the
//! same bookkeeping with different field widths.
//!
//! # Seqlock protocol
//!
//! Every slot starts with an 8-byte generation counter.  The writer bumps it to
//! odd *before* writing the payload and back to even *after* writing, both with
//! `SeqCst` stores, and it puts a `SeqCst` fence between the odd marker and the
//! first payload word; a host reads `gen_before` → payload → `gen_after`, and
//! `gen_before == gen_after && even` means "consistent".  A cleared slot has
//! generation 0.
//!
//! The odd marker is not a `Release` store, and that is deliberate: `Release`
//! only stops the writes that come *before* it from moving after it, and the
//! payload writes are the ones that come *after* it.  On a weakly-ordered target
//! (ARM64) they may become visible before the odd marker, so a host that reads
//! an even generation can still be looking at a half-written payload.  The fence
//! is what holds the payload behind the marker; the payload words stay `Relaxed`
//! because both of their edges are already ordered — behind the odd marker by
//! the fence, in front of the even marker by that store's own release half.
//!
//! # Optional regions
//!
//! Collider slots, the body handle map, the force report and the joint region
//! are optional: an arena that has none of them publishes offset 0 for the
//! region and reserves no bytes for it (see [`crate::segments::LayoutSpec`]).
//! The writers below are inert in that case — they return instead of writing
//! into the header at offset 0 — so a payload crate never has to ask whether a
//! region exists.
//!
//! # Body slot layout
//!
//! ```text
//! Offset  Size   Field
//! 0       8      generation (u64) — even = stable, odd = writing
//! 8       8      pos_x (f64)
//! 16      8      pos_y (f64)
//! 24      8      pos_z (f64)
//! 32      8      vel_x (f64)
//! 40      8      vel_y (f64)
//! 48      8      vel_z (f64)
//! 56      8      angvel_x (f64)
//! 64      8      angvel_y (f64)
//! 72      8      angvel_z (f64)
//! 80      4      body_type (u32: 0=Dynamic, 1=Fixed, 2=KinematicVelocity, 3=KinematicPosition)
//! 84      4      sleeping (u32: 0=awake, 1=sleeping)
//! 88      8      user_data (u64, low 64 bits of u128)
//! 96      32     quat x, y, z, w (4 × f64, unit quaternion in (x, y, z, w) order)
//! 128     4      flags (u32: bit0 = BODY_SLOT_FLAG_CHANGED, bits 1..31 zero)
//! 132     12     reserved (always zero)
//! ```
//!
//! The hot slot is [`BODY_SLOT_BYTES`] (144) bytes; every field up to the
//! rotation keeps the offset it had when the slot was 96 bytes and when it was
//! 128, so the rotation and then the flags word were appended rather than
//! squeezed in.
//!
//! # The changed bit, and why it costs no memory
//!
//! The arena holds **one** region, so the bytes in a slot are the payload the
//! previous published frame carried — there is no second copy to diff against.
//! [`Arena::flush_body`] therefore reads the slot's current payload back into a
//! small stack buffer, compares it with the payload it is about to write, and
//! publishes the answer as [`BODY_SLOT_FLAG_CHANGED`] in the same seqlock window
//! as that payload. The consequence a reader has to know is documented on the
//! bit itself: it means "differs from the frame published before the one I am
//! reading", not "changed at all".
//!
//! Every record in this arena answers the same question the same way, through
//! the one [`SlotPayload`] plan and the one `publish_slot` writer: the collider
//! slot's flags word carries
//! [`COLLIDER_SLOT_FLAG_CHANGED`](crate::header::COLLIDER_SLOT_FLAG_CHANGED),
//! the joint record's carries
//! [`JOINT_FLAG_CHANGED`](crate::header::JOINT_FLAG_CHANGED), and the body cold
//! record's carries
//! [`BODY_COLD_FLAG_CHANGED`](crate::header::BODY_COLD_FLAG_CHANGED). They are
//! one definition — "differs from the frame published immediately before the one
//! you are reading" — not three similar ones, so a host can use any of them to
//! skip the re-upload of a record it already holds.
//!
//! Both are public for the same reason: the other arena crate's record
//! (`mps-cosmos`'s 256-byte body slot) is described by one [`SlotPayload`] and
//! published by the same [`publish_slot`], so its change bit is literally this
//! definition rather than a re-implementation of it.
//!
//! # Body cold record layout
//!
//! A per-body field a per-frame loop almost never reads does not belong in the
//! hot slot: every body would pay for it on every frame. Those fields live in a
//! separate, optional cold region holding one record per body slot, laid out
//! **last** in the arena (after the joint region), so switching it on moves no
//! offset a host already reads:
//!
//! ```text
//! Offset  Size   Field
//! 0       8      generation (u64) — even = stable, odd = writing, 0 = empty
//! 8       8      handle (u64, the payload crate's body handle)
//! 16      8      mass (f64)
//! 24      8      inv_mass (f64)
//! 32      8      linear_damping (f64)
//! 40      8      angular_damping (f64)
//! 48      8      gravity_scale (f64)
//! 56      4      locked_axes (u32, the payload crate's own bit numbering)
//! 60      4      flags (u32: bit0 = ccd_enabled, bit1 = enabled,
//!                bit2 = BODY_COLD_FLAG_CHANGED)
//! ```
//!
//! A cold record is seqlock-guarded exactly like a hot slot, so a host reads it
//! with the same `generation → payload → generation` loop. It is reached through
//! the header's published `body_cold_slots` base, which is why a host that wants
//! one of these fields pays a second lookup **only** when it actually wants it.

use std::sync::atomic::{self, AtomicU32, AtomicU64, Ordering};

use crate::Arena;
use crate::header::{
    BODY_COLD_SLOT_BYTES, BODY_SLOT_BYTES, BODY_SLOT_FLAG_CHANGED, BODY_SLOT_FLAGS_OFFSET,
    COLLIDER_SLOT_BYTES, COLLIDER_SLOT_FLAG_CHANGED, COLLIDER_SLOT_FLAGS_OFFSET,
    FORCE_REPORT_SLOT_SIZE, FORCE_REPORT_SLOTS, JOINT_FLAG_CHANGED, JOINT_FLAG_VALID,
    JOINT_SLOT_BYTES, OFF_BODY_COLD_FLAGS, OFF_BODY_COUNT, OFF_COLLIDER_COUNT, OFF_FORCE_LAW_COUNT,
    OFF_JOINT_FLAGS,
};
use crate::segments::HANDLE_ENTRY_BYTES;

/// Body-slot offset of the first payload word: everything after the seqlock
/// generation and before the flags word is one contiguous payload block.
const BODY_SLOT_PAYLOAD: usize = 8;

/// Collider-slot offset of the first payload word: everything after the seqlock
/// generation.
const COLLIDER_SLOT_PAYLOAD: usize = 8;

/// Joint-record offset of the first payload word: everything after the seqlock
/// generation.
const JOINT_SLOT_PAYLOAD: usize = 8;

/// Body-cold-record offset of the first payload word.
const BODY_COLD_SLOT_PAYLOAD: usize = 8;

/// One slot's payload plan: where its compared payload starts, where the flags
/// word that carries the change bit sits, and how wide the whole record is.
///
/// The comparison a slot writer makes covers "everything except the generation
/// word and the flags word itself": the payload block in front of the flags word
/// plus the reserved tail behind it. Every record in this arena has that same
/// shape, so one plan type describes all of them and the writers below share the
/// comparison instead of each growing its own copy.
///
/// The plan is public because the records of the *other* arena crate have the
/// same shape and must not grow a second comparison: `mps-cosmos`'s 256-byte
/// body slot (payload `8..152` and `156..256`, flags word at 152, no quaternion)
/// is described by one `SlotPayload::new` call in that crate and gets the same
/// change bit from the same [`publish_slot`]. A field offset here is a *slot*
/// offset, never a payload index, so the [word offsets](Self::word_offset) are
/// the single mapping between a payload buffer and the bytes it publishes.
#[derive(Clone, Copy)]
pub struct SlotPayload {
    /// Byte offset of the first compared payload word.
    start: usize,
    /// Byte offset of the `flags` word, which the comparison excludes.
    flags: usize,
    /// Whole record size in bytes. The tail behind the flags word is compared
    /// too, so the plan covers every payload byte.
    bytes: usize,
}

impl SlotPayload {
    /// Describe one record: payload start, flags-word offset and record size.
    ///
    /// `start` and `flags` are byte offsets inside the record, `bytes` is the
    /// whole record width (the stride, not the payload length); the plan derives
    /// the payload word count from those three numbers alone.
    pub const fn new(start: usize, flags: usize, bytes: usize) -> Self {
        Self {
            start,
            flags,
            bytes,
        }
    }

    /// Number of compared payload words in front of the flags word.
    pub const fn before_flags_words(self) -> usize {
        (self.flags - self.start) / 4
    }

    /// Number of compared payload words: the block before the flags word, then
    /// the reserved tail behind it.
    pub const fn words(self) -> usize {
        self.before_flags_words() + (self.bytes - self.flags - 4) / 4
    }

    /// Slot byte offset of compared payload word `index`.
    ///
    /// The buffer the writer builds and the buffer it compares are walked with
    /// this one function, so the comparison can never disagree with the write.
    pub const fn word_offset(self, index: usize) -> usize {
        if index < self.before_flags_words() {
            self.start + index * 4
        } else {
            self.flags + 4 + (index - self.before_flags_words()) * 4
        }
    }
}

/// The hot body slot's plan: payload `8..128`, flags word at 128, twelve zero
/// reserved bytes behind it.
const BODY_SLOT: SlotPayload =
    SlotPayload::new(BODY_SLOT_PAYLOAD, BODY_SLOT_FLAGS_OFFSET, BODY_SLOT_BYTES);

/// The body cold record's plan: payload `8..60`, flags word at 60, no tail.
const BODY_COLD_SLOT: SlotPayload = SlotPayload::new(
    BODY_COLD_SLOT_PAYLOAD,
    OFF_BODY_COLD_FLAGS,
    BODY_COLD_SLOT_BYTES,
);

/// The collider slot's plan: payload `8..80`, flags word at 80, twelve zero
/// reserved bytes behind it.
const COLLIDER_SLOT: SlotPayload = SlotPayload::new(
    COLLIDER_SLOT_PAYLOAD,
    COLLIDER_SLOT_FLAGS_OFFSET,
    COLLIDER_SLOT_BYTES,
);

/// The joint record's plan: payload `8..20`, flags word at 20, then the bodies,
/// the anchors, the impulse, `dof_count` and the twelve reserved bytes.
const JOINT_SLOT: SlotPayload =
    SlotPayload::new(JOINT_SLOT_PAYLOAD, OFF_JOINT_FLAGS, JOINT_SLOT_BYTES);

/// Report whether the payload the slot publishes right now differs from `next`,
/// word for word.
///
/// This is the read half of the change bit, and it is the *only* implementation
/// of it: the arena holds one region, so the bytes in the slot are the payload
/// the previous published frame carried and no second copy is needed. The read is
/// safe without the seqlock because the writer is the only writer: between two
/// flushes nobody else touches the slot, so its bytes cannot tear against
/// themselves. A caller that flushed one arena from two threads would have to
/// serialise those calls — the seqlock does not make the comparison atomic.
fn payload_differs(slot: *mut u8, plan: SlotPayload, next: &[u32]) -> bool {
    debug_assert_eq!(
        next.len(),
        plan.words(),
        "the payload buffer has to be the words the plan describes",
    );
    next.iter().enumerate().any(|(word, expected)| {
        let previous = unsafe {
            (&*(slot.add(plan.word_offset(word)) as *const AtomicU32)).load(Ordering::Relaxed)
        };
        previous != *expected
    })
}

/// Publish `next` in the slot, together with the flags word the change bit
/// belongs to.
///
/// The order is the one the module documents: compare first (outside the seqlock
/// window), then take the seqlock (generation to odd), write the payload and the
/// computed bit, and release it (generation back to even). The bit is therefore
/// always published *inside* the window that describes the payload it belongs to.
///
/// The odd marker is `SeqCst` and is followed by a `SeqCst` fence; that fence,
/// not the store's own ordering, is what keeps the `Relaxed` payload writes from
/// becoming visible before the marker on a weakly-ordered target. See the module
/// docs for the full argument.
///
/// `flags` is the word the record publishes besides the change bit (a body slot
/// publishes zero there, a cold record its CCD/enabled bits, a joint its
/// enabled/valid bits); `changed_bit` is OR-ed in when the comparison found a
/// difference. That single call is what makes "differs from the previous
/// published frame" literally one rule for the body slot, the cold record, the
/// collider slot and the joint record.
///
/// It is unsafe because it dereferences the caller's slot pointer, and it is public for the same reason [SlotPayload] is: a payload crate that
/// ships its own record layout (`mps-cosmos`'s 256-byte body slot) hands this
/// function its plan and its payload buffer, and inherits the comparison, the
/// ordering and the seqlock window instead of restating them. Nothing about the
/// It is `unsafe` because it dereferences the caller's slot pointer, and it is public for the same reason [`SlotPayload`] is: a payload crate that
///
/// # Safety
///
/// `slot` must point at the first byte of a record whose layout `plan`
/// describes, inside a region the caller exclusively owns for writing, and
/// `next` must hold exactly `plan.words()` words. The record must be at least
/// `plan` record widths wide (that is the stride, not the payload length).
pub unsafe fn publish_slot(
    slot: *mut u8,
    plan: SlotPayload,
    next: &[u32],
    flags: u32,
    changed_bit: u32,
) {
    let changed = if payload_differs(slot, plan, next) {
        changed_bit
    } else {
        0
    };
    unsafe {
        // Increment generation to odd (writing).
        //
        // The two markers are `SeqCst` and the fence below is the load-bearing
        // part: `Release` stores only order the writes *before* them, and the
        // payload writes come *after* the odd marker.  On a weakly-ordered
        // target (ARM64) a relaxed payload store may therefore become visible
        // before the odd marker, which lets a host read an even generation and
        // still observe a half-written payload.  A `SeqCst` fence is a full
        // barrier — no store sequenced after it can be observed before it — so
        // the payload stays inside the window; the payload words themselves can
        // then stay `Relaxed`, because the fence closes their leading edge and
        // the closing store's release half closes their trailing edge.
        let gen_ptr = &*(slot as *const AtomicU64);
        let current_gen = gen_ptr.load(Ordering::Relaxed);
        gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::SeqCst);
        atomic::fence(Ordering::SeqCst);

        // Write data (atomic stores, so the seqlock payload is not a Rust data
        // race on weakly-ordered targets) plus the bit that describes it.
        for (word, value) in next.iter().enumerate() {
            (&*(slot.add(plan.word_offset(word)) as *const AtomicU32))
                .store(*value, Ordering::Relaxed);
        }
        (&*(slot.add(plan.flags) as *const AtomicU32)).store(flags | changed, Ordering::Relaxed);

        // Increment generation to even (done writing).
        gen_ptr.store(current_gen.wrapping_add(2), Ordering::SeqCst);
    }
}

/// Split a 64-bit word into the two 32-bit words the slot payload is built from.
///
/// The arena is a native-endian wire format (every payload word is stored as its
/// bit pattern), so the split is the target's own byte order rather than a fixed
/// one: a host reads the `f64` it expects on the machine the arena was written on.
fn split_word(value: u64) -> (u32, u32) {
    let bytes = value.to_ne_bytes();
    (
        u32::from_ne_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]),
        u32::from_ne_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]),
    )
}

/// Append the two 32-bit words of a 64-bit payload value.
///
/// Public because building the payload buffer is the caller's half of the
/// contract: a payload crate outside this one fills the buffer that
/// [`publish_slot`] compares and writes, and it must fill it with exactly these
/// two helpers so its word order cannot drift from the plan's.
pub fn push_wide(buffer: &mut [u32], cursor: &mut usize, value: u64) {
    let (low, high) = split_word(value);
    buffer[*cursor] = low;
    buffer[*cursor + 1] = high;
    *cursor += 2;
}

/// Append one 32-bit payload value.
pub fn push_narrow(buffer: &mut [u32], cursor: &mut usize, value: u32) {
    buffer[*cursor] = value;
    *cursor += 1;
}

impl Arena {
    // -----------------------------------------------------------------------
    // Body slot access
    // -----------------------------------------------------------------------

    /// Get a pointer to a body slot (the caller guarantees `index` is in range).
    pub fn body_slot_ptr(&self, index: u32) -> *mut u8 {
        self.at(self.body_slots_offset + index as usize * self.spec.body_slot_stride as usize)
    }

    /// Flush a single body's state to its arena slot.
    ///
    /// `body_type` and `sleeping` are the wire encoding the header documents
    /// (see the module docs); the payload crate maps its own body kinds onto
    /// them. The four `quat_*` components are the body's orientation as a unit
    /// quaternion in `(x, y, z, w)` order — the order every quaternion in this
    /// ABI uses — and they are appended **after** every pre-existing field, so
    /// widening the slot from 96 to 128 bytes moved no offset a host already
    /// reads, and so did appending the flags word that took it to 144.
    ///
    /// # The order of the three steps, and why it is that order
    ///
    /// The slot's `flags` word carries [`BODY_SLOT_FLAG_CHANGED`]: "the payload I
    /// publish differs from the payload the previous published frame carried".
    /// The arena holds **one** region, so the bytes in the slot *are* the previous
    /// frame's payload and no second copy is needed. That fixes the order:
    ///
    /// 1. **Read** the slot's current payload bytes — everything except the
    ///    8-byte generation word at offset 0 and the flags word itself — into
    ///    this function's stack buffer. This is safe without
    ///    the seqlock because this writer is the only writer: between two flushes
    ///    nobody else touches the slot, so the bytes cannot tear against
    ///    themselves. A caller that flushed the same arena from two threads would
    ///    have to serialise those calls; the seqlock below does not make the
    ///    comparison atomic.
    /// 2. **Compare** them with the payload this flush is about to publish, in the
    ///    same word order and width, and remember the answer as one bit.
    /// 3. **Take the seqlock** (generation to odd, `SeqCst`, then a `SeqCst`
    ///    fence), write the payload and the computed flags bit, and release it
    ///    (generation back to even, `SeqCst`). See [`publish_slot`] for why the
    ///    marker is not merely `Release`.
    ///
    /// The comparison therefore happens *before* the seqlock window, and the bit
    /// is published *inside* it together with the payload it describes. A reader
    /// that then reads the slot under the documented generation loop sees the bit
    /// that describes exactly the payload it just read.
    ///
    /// # What the bit does and does not mean
    ///
    /// It means "differs from the frame published **before** the one this slot
    /// holds now". It does **not** mean "changed at all", and it is not a
    /// movement flag:
    ///
    /// - the bit is recomputed from scratch on every flush, so a body that had
    ///   changed once and then stops reads 0 on the next frame — which is the
    ///   whole point, because a host uses it to skip the upload of a body whose
    ///   payload it already has;
    /// - it compares every payload field, so a change that is not movement
    ///   (`user_data`, `body_type`, the sleeping word, an exactly-reversed pose)
    ///   flips it just the same;
    /// - a body whose payload returns to byte-for-byte the previous frame's value
    ///   clears it, so it can never be read as "this body has ever moved".
    ///
    /// The cold record's [`BODY_COLD_FLAG_CHANGED`](crate::header::BODY_COLD_FLAG_CHANGED)
    /// carries the same answer for the rarely-read fields, computed the same way.
    #[allow(clippy::too_many_arguments)] // layout-frozen slot writer
    pub fn flush_body(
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
        quat_x: f64,
        quat_y: f64,
        quat_z: f64,
        quat_w: f64,
    ) {
        if index >= self.max_bodies {
            return;
        }
        debug_assert!(
            self.spec.body_slot_stride as usize >= BODY_SLOT_BYTES,
            "the body slot stride has to hold at least one whole record",
        );

        let slot = self.body_slot_ptr(index);

        // Step 2 of the documented order: the payload this flush publishes, in
        // the slot's own word widths. One place states the field order, and the
        // buffer is both what is compared and what is written, so the comparison
        // can never disagree with the write.
        let mut next = [0u32; BODY_SLOT.words()];
        let mut cursor = 0usize;
        for component in [
            pos_x, pos_y, pos_z, vel_x, vel_y, vel_z, angvel_x, angvel_y, angvel_z,
        ] {
            push_wide(&mut next, &mut cursor, component.to_bits());
        }
        push_narrow(&mut next, &mut cursor, body_type);
        push_narrow(&mut next, &mut cursor, sleeping);
        push_wide(&mut next, &mut cursor, user_data);
        for component in [quat_x, quat_y, quat_z, quat_w] {
            push_wide(&mut next, &mut cursor, component.to_bits());
        }
        debug_assert_eq!(cursor, BODY_SLOT.before_flags_words());
        // The reserved tail is published as zero on every flush, so a host never
        // reads a previous record's leftovers there.
        while cursor < next.len() {
            push_narrow(&mut next, &mut cursor, 0);
        }

        // Steps 1 and 3: compare the payload the slot publishes right now — which
        // is the payload the previous frame published, because this writer owns
        // the slot — then publish the payload and the computed bit inside one
        // seqlock window. See `publish_slot` for the shared implementation.
        unsafe {
            publish_slot(slot, BODY_SLOT, &next, 0, BODY_SLOT_FLAG_CHANGED);
        }
    }

    /// Mark a body slot as empty (no longer in use).
    pub fn clear_body_slot(&self, index: u32) {
        if index >= self.max_bodies {
            return;
        }
        let slot = self.body_slot_ptr(index);
        unsafe {
            // Generation 0 is what the host treats as "empty slot".
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
    }

    // -----------------------------------------------------------------------
    // Body handle map — arena index → the owning crate's body handle
    // -----------------------------------------------------------------------

    /// Write a body handle into the handle map.
    ///
    /// The handle is opaque here: the payload crate packs its own handle type
    /// into the `u64` the map stores, which is what lets a host correlate the
    /// body it inserted with its arena slot without knowing the handle layout.
    pub fn write_body_handle(&self, index: u32, handle_raw: u64) {
        if self.body_handle_map_offset == 0 || index >= self.max_bodies {
            return;
        }
        unsafe {
            let slot = self.at(self.body_handle_map_offset + index as usize * HANDLE_ENTRY_BYTES);
            (&*(slot as *const AtomicU64)).store(handle_raw, Ordering::Relaxed);
        }
    }

    /// Publish the number of bodies the caller just flushed and reclaim the
    /// slots that the previous flush filled but this one did not.
    ///
    /// The tail is not zeroed unconditionally: slots `[active .. max_bodies]`
    /// were already generation 0 when the first flush allocated them
    /// (`alloc_zeroed` covers it), so only the `[active .. previous]` range — the
    /// part that "was filled last time and shrank this time" — has to be
    /// cleared.  In the steady state (unchanged count) that is no write at all,
    /// which is the whole point: a 1000-active / 4096-capacity arena used to
    /// spend ~24 KB of write bandwidth per tick zeroing slots nobody reads.
    pub fn finish_body_flush(&self, active: u32) {
        self.set_header_u32(OFF_BODY_COUNT, active);
        let prev = self.prev_body_active_count.load(Ordering::Relaxed);
        if active < prev {
            for i in active..prev {
                self.clear_body_slot(i);
            }
        }
        self.prev_body_active_count.store(active, Ordering::Relaxed);
    }

    // -----------------------------------------------------------------------
    // Body cold records — one record per body slot, in the last region
    // -----------------------------------------------------------------------

    /// Get a pointer to a body cold record (the caller guarantees `index` is in
    /// range).
    pub fn body_cold_slot_ptr(&self, index: u32) -> *mut u8 {
        self.at(
            self.body_cold_slots_offset + index as usize * self.spec.body_cold_slot_stride as usize
        )
    }

    /// Flush one body's cold record, seqlock-guarded exactly like the hot slot.
    ///
    /// The record is [`BODY_COLD_SLOT_BYTES`] bytes; the field table is in
    /// [`crate::header`]. These are the per-body fields a per-frame loop almost
    /// never reads, so they live in their own region and cost the hot path
    /// nothing: a host pays for this second lookup only when it actually wants
    /// one of these values.
    ///
    /// `ccd_enabled` and `enabled` are the payload's own body flags; this writer
    /// turns them into [`crate::header::BODY_COLD_FLAG_CCD_ENABLED`] and
    /// [`crate::header::BODY_COLD_FLAG_ENABLED`], so the bit numbering stays in
    /// one place and the payload never has to remember it.
    ///
    /// # The changed bit
    ///
    /// The flags word also carries
    /// [`BODY_COLD_FLAG_CHANGED`](crate::header::BODY_COLD_FLAG_CHANGED), the
    /// cold-record twin of the hot slot's changed bit: it is computed the same
    /// way, from the record's own bytes. The writer reads the payload the record
    /// publishes right now (`8..60`, i.e. everything except the generation word
    /// and the flags word itself) into a stack buffer, compares it with the
    /// payload it is about to publish, and then takes the seqlock (generation to
    /// odd), writes the payload plus the computed flag word, and releases it. The
    /// same consequence holds: the bit means "differs from the frame published
    /// before the one this record holds now", not "changed at all". Because the
    /// comparison excludes the flags word, flipping `ccd_enabled` or `enabled`
    /// alone does not set it — the two body-flag bits are published beside it.
    #[allow(clippy::too_many_arguments)] // layout-frozen record writer
    pub fn flush_body_cold(
        &self,
        index: u32,
        handle: u64,
        mass: f64,
        inv_mass: f64,
        linear_damping: f64,
        angular_damping: f64,
        gravity_scale: f64,
        locked_axes: u32,
        ccd_enabled: bool,
        enabled: bool,
    ) {
        if !self.has_body_cold() || index >= self.max_bodies {
            return;
        }
        debug_assert!(
            self.spec.body_cold_slot_stride as usize >= BODY_COLD_SLOT_BYTES,
            "the cold stride has to hold at least one whole record",
        );
        let mut flags = 0u32;
        if ccd_enabled {
            flags |= crate::header::BODY_COLD_FLAG_CCD_ENABLED;
        }
        if enabled {
            flags |= crate::header::BODY_COLD_FLAG_ENABLED;
        }
        let slot = self.body_cold_slot_ptr(index);

        // The payload this flush publishes, in the record's own word widths.
        let mut next = [0u32; BODY_COLD_SLOT.words()];
        let mut cursor = 0usize;
        for component in [
            handle,
            mass.to_bits(),
            inv_mass.to_bits(),
            linear_damping.to_bits(),
            angular_damping.to_bits(),
            gravity_scale.to_bits(),
        ] {
            push_wide(&mut next, &mut cursor, component);
        }
        push_narrow(&mut next, &mut cursor, locked_axes);
        debug_assert_eq!(cursor, BODY_COLD_SLOT.words());

        // Compare against the record's current bytes (the previous frame's, for
        // the same one-region reason as the hot slot), then publish the payload
        // and the bit in one seqlock window.
        unsafe {
            publish_slot(
                slot,
                BODY_COLD_SLOT,
                &next,
                flags,
                crate::header::BODY_COLD_FLAG_CHANGED,
            );
        }
    }

    /// Mark a body cold record as empty (generation 0, which is what a host
    /// treats as "no cold record in this slot").
    pub fn clear_body_cold_slot(&self, index: u32) {
        if !self.has_body_cold() || index >= self.max_bodies {
            return;
        }
        let slot = self.body_cold_slot_ptr(index);
        unsafe {
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
    }

    /// Publish the number of cold records the caller just flushed and reclaim the
    /// records the previous flush filled but this one did not.
    ///
    /// Same shape as [`Arena::finish_body_flush`]: only `[active .. previous]` is
    /// cleared, so a stable body count costs no write bandwidth at all.
    pub fn finish_body_cold_flush(&self, active: u32) {
        if !self.has_body_cold() {
            return;
        }
        let prev = self.prev_body_cold_active_count.load(Ordering::Relaxed);
        if active < prev {
            for i in active..prev {
                self.clear_body_cold_slot(i);
            }
        }
        self.prev_body_cold_active_count
            .store(active, Ordering::Relaxed);
    }

    // -----------------------------------------------------------------------
    // Force report — per-force-type contributions
    // -----------------------------------------------------------------------
    /// Write one force-report contribution slot.
    ///
    /// `type_tag` is the payload crate's own force-type tag; this crate only
    /// stores it.  The region holds up to [`FORCE_REPORT_SLOTS`] entries of
    /// [`FORCE_REPORT_SLOT_SIZE`] bytes: `total_force(24) + body_count(4) +
    /// type_tag(4)`.
    pub fn write_force_contribution(
        &self,
        slot: u32,
        total_force: [f64; 3],
        body_count: u32,
        type_tag: u32,
    ) {
        if self.force_report_offset == 0 || slot as usize >= FORCE_REPORT_SLOTS {
            return;
        }
        let offset = self.force_report_offset + slot as usize * FORCE_REPORT_SLOT_SIZE;
        unsafe {
            (&*(self.at(offset) as *const AtomicU64))
                .store(total_force[0].to_bits(), Ordering::Relaxed);
            (&*(self.at(offset + 8) as *const AtomicU64))
                .store(total_force[1].to_bits(), Ordering::Relaxed);
            (&*(self.at(offset + 16) as *const AtomicU64))
                .store(total_force[2].to_bits(), Ordering::Relaxed);
            (&*(self.at(offset + 24) as *const AtomicU32)).store(body_count, Ordering::Relaxed);
            (&*(self.at(offset + 28) as *const AtomicU32)).store(type_tag, Ordering::Relaxed);
        }
    }

    /// Zero the force-report slots the caller did not fill, then publish how
    /// many it did fill.
    ///
    /// Clearing the tail is not cosmetic: a host that reads
    /// `force_law_count` entries would otherwise see last step's contributions
    /// for a force type that is no longer active.
    pub fn finish_force_report(&self, count: u32) {
        if self.force_report_offset == 0 {
            return;
        }
        self.set_header_u32(OFF_FORCE_LAW_COUNT, count);
        for slot in count as usize..FORCE_REPORT_SLOTS {
            let offset = self.force_report_offset + slot * FORCE_REPORT_SLOT_SIZE;
            unsafe {
                (self.at(offset) as *mut f64).write_unaligned(0.0);
                (self.at(offset + 8) as *mut f64).write_unaligned(0.0);
                (self.at(offset + 16) as *mut f64).write_unaligned(0.0);
                (self.at(offset + 24) as *mut u32).write_unaligned(0);
            }
        }
    }

    // -----------------------------------------------------------------------
    // Collider slot access
    // -----------------------------------------------------------------------

    fn collider_slot_ptr(&self, index: u32) -> *mut u8 {
        self.at(
            self.collider_slots_offset + index as usize * self.spec.collider_slot_stride as usize
        )
    }

    /// Flush a single collider's state.  Layout (96 bytes, arena version 7):
    ///   offset 0 : generation (u64)
    ///   offset 8 : parent_body_index (u32) + reserved (4, always zero)
    ///   offset 16: pos_x, pos_y, pos_z (3 × f64)
    ///   offset 40: friction (f64)
    ///   offset 48: restitution (f64)
    ///   offset 56: density (f64)
    ///   offset 64: sensor (u32), active_events (u32)
    ///   offset 72: collision_groups_memberships (u32), filter (u32)
    ///   offset 80: flags (u32: bit0 = `COLLIDER_SLOT_FLAG_CHANGED`)
    ///   offset 84: reserved (12, always zero)
    ///
    /// # The changed bit
    ///
    /// The flags word carries
    /// [`COLLIDER_SLOT_FLAG_CHANGED`](crate::header::COLLIDER_SLOT_FLAG_CHANGED),
    /// the collider-side twin of the hot body slot's changed bit: it is computed
    /// by the same helper, from the slot's own bytes — the payload this flush is
    /// about to publish is built in a stack buffer, compared word for word with
    /// what the slot holds now (which *is* the previous published frame, one
    /// arena, one region, one writer), and then published together with the
    /// payload inside one seqlock window. The same consequence holds: the bit
    /// means "differs from the frame published before the one this slot holds
    /// now", not "changed at all" and not "the collider moved".
    #[allow(clippy::too_many_arguments)] // layout-frozen slot writer
    pub fn flush_collider(
        &self,
        index: u32,
        parent_body_index: u32,
        pos_x: f64,
        pos_y: f64,
        pos_z: f64,
        friction: f64,
        restitution: f64,
        density: f64,
        sensor: u32,
        active_events: u32,
        collision_groups_memberships: u32,
        collision_groups_filter: u32,
    ) {
        if !self.has_collider_slots() || index >= self.max_colliders {
            return;
        }
        debug_assert!(
            self.spec.collider_slot_stride as usize >= COLLIDER_SLOT_BYTES,
            "the collider slot stride has to hold at least one whole record",
        );
        let slot = self.collider_slot_ptr(index);

        // The payload this flush publishes, in the record's own word widths. The
        // four padding bytes behind `parent_body_index` are part of the compared
        // payload, so they are published as zero on every flush instead of being
        // left to whatever the allocation happened to hold.
        let mut next = [0u32; COLLIDER_SLOT.words()];
        let mut cursor = 0usize;
        push_narrow(&mut next, &mut cursor, parent_body_index);
        push_narrow(&mut next, &mut cursor, 0);
        for component in [pos_x, pos_y, pos_z, friction, restitution, density] {
            push_wide(&mut next, &mut cursor, component.to_bits());
        }
        push_narrow(&mut next, &mut cursor, sensor);
        push_narrow(&mut next, &mut cursor, active_events);
        push_narrow(&mut next, &mut cursor, collision_groups_memberships);
        push_narrow(&mut next, &mut cursor, collision_groups_filter);
        debug_assert_eq!(cursor, COLLIDER_SLOT.before_flags_words());
        // The reserved tail behind the flags word is zero on every flush.
        while cursor < next.len() {
            push_narrow(&mut next, &mut cursor, 0);
        }

        unsafe {
            publish_slot(slot, COLLIDER_SLOT, &next, 0, COLLIDER_SLOT_FLAG_CHANGED);
        }
    }

    /// Mark a collider slot as empty.
    pub fn clear_collider_slot(&self, index: u32) {
        if !self.has_collider_slots() || index >= self.max_colliders {
            return;
        }
        let slot = self.collider_slot_ptr(index);
        unsafe {
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
    }

    /// Publish the number of colliders the caller just flushed and reclaim the
    /// slots the previous flush filled but this one did not.
    ///
    /// Same shape as [`Arena::finish_body_flush`]: only the `[active ..
    /// previous]` range is cleared, so a stable collider count costs no write
    /// bandwidth at all.
    pub fn finish_collider_flush(&self, active: u32) {
        self.set_header_u32(OFF_COLLIDER_COUNT, active);
        let prev = self.prev_collider_active_count.load(Ordering::Relaxed);
        if active < prev {
            for i in active..prev {
                self.clear_collider_slot(i);
            }
        }
        self.prev_collider_active_count
            .store(active, Ordering::Relaxed);
    }

    // -----------------------------------------------------------------------
    // Joint records — arena index → one 128-byte record per joint
    // -----------------------------------------------------------------------

    /// Get a pointer to a joint record (the caller guarantees `index` is in
    /// range).
    pub fn joint_slot_ptr(&self, index: u32) -> *mut u8 {
        self.at(self.joint_slots_offset + index as usize * self.spec.joint_slot_stride as usize)
    }

    /// Flush one joint record, seqlock-guarded exactly like a body slot.
    ///
    /// The record is [`JOINT_SLOT_BYTES`] bytes; the field table is in
    /// [`crate::header`].  Everything here is a plain number, and that is on
    /// purpose: what a joint *is* — how its kind is tagged, how its handle is
    /// packed, what its impulse means — belongs to the payload crate, so this
    /// crate never learns what a joint is.
    ///
    /// `flags` carries the payload's own bits (bit 0 is "enabled"); this writer
    /// adds [`JOINT_FLAG_VALID`] so a published record says so without the
    /// payload having to remember, and
    /// [`JOINT_FLAG_CHANGED`](crate::header::JOINT_FLAG_CHANGED) when the payload
    /// differs from the one the previous published frame carried. That bit lives
    /// in the flags word the record already had, so the record keeps its 128
    /// bytes and its reserved tail stays zero. The comparison is the shared
    /// `publish_slot` rule: build the payload this flush publishes, compare it
    /// word for word with the record's current bytes (the previous frame's — one
    /// arena, one region, one writer), then publish the payload and the flags
    /// word inside one seqlock window.
    #[allow(clippy::too_many_arguments)] // layout-frozen record writer
    pub fn flush_joint(
        &self,
        index: u32,
        handle: u64,
        kind: u32,
        flags: u32,
        body1: u64,
        body2: u64,
        anchor1: [f64; 3],
        anchor2: [f64; 3],
        impulse: [f64; 3],
        dof_count: u32,
    ) {
        if !self.has_joint_slots() || index >= self.spec.max_joints {
            return;
        }
        debug_assert!(
            self.spec.joint_slot_stride as usize >= JOINT_SLOT_BYTES,
            "the joint record stride has to hold at least one whole record",
        );
        let slot = self.joint_slot_ptr(index);

        // The payload this flush publishes, in the record's own word widths: the
        // shared prefix in front of the flags word, then everything behind it.
        let mut next = [0u32; JOINT_SLOT.words()];
        let mut cursor = 0usize;
        push_wide(&mut next, &mut cursor, handle);
        push_narrow(&mut next, &mut cursor, kind);
        debug_assert_eq!(cursor, JOINT_SLOT.before_flags_words());
        push_wide(&mut next, &mut cursor, body1);
        push_wide(&mut next, &mut cursor, body2);
        for value in anchor1 {
            push_wide(&mut next, &mut cursor, value.to_bits());
        }
        for value in anchor2 {
            push_wide(&mut next, &mut cursor, value.to_bits());
        }
        for value in impulse {
            push_wide(&mut next, &mut cursor, value.to_bits());
        }
        push_narrow(&mut next, &mut cursor, dof_count);
        // The reserved tail is published as zero, so a host never reads a
        // previous record's leftovers there.
        while cursor < next.len() {
            push_narrow(&mut next, &mut cursor, 0);
        }

        unsafe {
            publish_slot(
                slot,
                JOINT_SLOT,
                &next,
                flags | JOINT_FLAG_VALID,
                JOINT_FLAG_CHANGED,
            );
        }
    }

    /// Mark a joint record as empty (generation 0, which is what a host treats
    /// as "no joint in this slot").
    pub fn clear_joint_slot(&self, index: u32) {
        if !self.has_joint_slots() || index >= self.spec.max_joints {
            return;
        }
        let slot = self.joint_slot_ptr(index);
        unsafe {
            (&*(slot as *const AtomicU64)).store(0, Ordering::Release);
        }
    }

    /// Publish the number of joints the caller just flushed and reclaim the
    /// records the previous flush filled but this one did not.
    ///
    /// Same shape as [`Arena::finish_body_flush`]: only `[active .. previous]` is
    /// cleared, so a stable joint count costs no write bandwidth at all.
    pub fn finish_joint_flush(&self, active: u32) {
        if !self.has_joint_slots() {
            return;
        }
        self.set_joint_count(active);
        let prev = self.prev_joint_active_count.load(Ordering::Relaxed);
        if active < prev {
            for i in active..prev {
                self.clear_joint_slot(i);
            }
        }
        self.prev_joint_active_count
            .store(active, Ordering::Relaxed);
    }
}
