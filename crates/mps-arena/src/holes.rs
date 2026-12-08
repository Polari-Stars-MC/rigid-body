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
//! `Release` stores; a host reads `gen_before` → payload → `gen_after`, and
//! `gen_before == gen_after && even` means "consistent".  A cleared slot has
//! generation 0.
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

use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use crate::Arena;
use crate::header::{
    BODY_COLD_SLOT_BYTES, BODY_SLOT_BYTES, BODY_SLOT_FLAG_CHANGED, BODY_SLOT_FLAGS_OFFSET,
    FORCE_REPORT_SLOT_SIZE, FORCE_REPORT_SLOTS, JOINT_FLAG_VALID, JOINT_SLOT_BYTES,
    OFF_BODY_COLD_FLAGS, OFF_BODY_COLD_GENERATION, OFF_BODY_COLD_HANDLE, OFF_BODY_COUNT,
    OFF_COLLIDER_COUNT, OFF_FORCE_LAW_COUNT, OFF_JOINT_ANCHOR1, OFF_JOINT_ANCHOR2, OFF_JOINT_BODY1,
    OFF_JOINT_BODY2, OFF_JOINT_DOF_COUNT, OFF_JOINT_FLAGS, OFF_JOINT_HANDLE, OFF_JOINT_IMPULSE,
    OFF_JOINT_KIND, OFF_JOINT_RESERVED,
};
use crate::segments::HANDLE_ENTRY_BYTES;

/// Body-slot offset of the first payload word: everything after the seqlock
/// generation and before the flags word is one contiguous payload block.
const BODY_SLOT_PAYLOAD: usize = 8;

/// Words of a `u32` payload block: the payload itself, then the reserved tail
/// behind the flags word. `(128 - 8) / 4 + (144 - 128 - 4) / 4 = 30 + 3 = 33`.
const BODY_SLOT_PAYLOAD_WORDS: usize = (BODY_SLOT_FLAGS_OFFSET - BODY_SLOT_PAYLOAD) / 4
    + (BODY_SLOT_BYTES - BODY_SLOT_FLAGS_OFFSET - 4) / 4;

/// Number of payload words in front of the flags word.
const BODY_SLOT_BEFORE_FLAGS_WORDS: usize = (BODY_SLOT_FLAGS_OFFSET - BODY_SLOT_PAYLOAD) / 4;

/// Words of a `u32` payload block in the body cold record: everything except
/// the generation word and the flags word. `(60 - 8) / 4 = 13`.
const BODY_COLD_PAYLOAD_WORDS: usize = (OFF_BODY_COLD_FLAGS - 8) / 4;

/// Slot byte offset of compared payload word `index`.
///
/// The comparison covers "everything except the generation word and the flags
/// word itself": the payload block `8..128` and the reserved tail `132..144`.
/// The tail is published as zero on every flush, so it can never carry a stale
/// previous record; including it in the comparison costs nothing and keeps the
/// rule honest if a later field takes one of those bytes.
const fn body_payload_word_offset(index: usize) -> usize {
    if index < BODY_SLOT_BEFORE_FLAGS_WORDS {
        BODY_SLOT_PAYLOAD + index * 4
    } else {
        BODY_SLOT_FLAGS_OFFSET + 4 + (index - BODY_SLOT_BEFORE_FLAGS_WORDS) * 4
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
fn push_wide(buffer: &mut [u32], cursor: &mut usize, value: u64) {
    let (low, high) = split_word(value);
    buffer[*cursor] = low;
    buffer[*cursor + 1] = high;
    *cursor += 2;
}

/// Append one 32-bit payload value.
fn push_narrow(buffer: &mut [u32], cursor: &mut usize, value: u32) {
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
    /// 3. **Take the seqlock** (generation to odd, `Release`), write the payload
    ///    and the computed flags bit, and release it (generation back to even,
    ///    `Release`).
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
        let mut next = [0u32; BODY_SLOT_PAYLOAD_WORDS];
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
        debug_assert_eq!(cursor, BODY_SLOT_BEFORE_FLAGS_WORDS);
        // The reserved tail is published as zero on every flush, so a host never
        // reads a previous record's leftovers there.
        while cursor < BODY_SLOT_PAYLOAD_WORDS {
            push_narrow(&mut next, &mut cursor, 0);
        }

        // Step 1: the payload the slot publishes right now — which is the payload
        // the previous frame published, because this writer owns the slot.
        let mut previous = [0u32; BODY_SLOT_PAYLOAD_WORDS];
        unsafe {
            for (word, value) in previous.iter_mut().enumerate() {
                *value = (&*(slot.add(body_payload_word_offset(word)) as *const AtomicU32))
                    .load(Ordering::Relaxed);
            }
        }
        let flags = if previous == next {
            0
        } else {
            BODY_SLOT_FLAG_CHANGED
        };

        unsafe {
            // Step 3: increment generation to odd (writing).
            let gen_ptr = &*(slot as *const AtomicU64);
            let current_gen = gen_ptr.load(Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::Release);

            // Write data (atomic stores, so the seqlock payload is not a Rust
            // data race on weakly-ordered targets) plus the bit that describes it.
            for (word, value) in next.iter().enumerate() {
                (&*(slot.add(body_payload_word_offset(word)) as *const AtomicU32))
                    .store(*value, Ordering::Relaxed);
            }
            (&*(slot.add(BODY_SLOT_FLAGS_OFFSET) as *const AtomicU32))
                .store(flags, Ordering::Relaxed);

            // Increment generation to even (done writing).
            gen_ptr.store(current_gen.wrapping_add(2), Ordering::Release);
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
        let mut next = [0u32; BODY_COLD_PAYLOAD_WORDS];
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
        debug_assert_eq!(cursor, BODY_COLD_PAYLOAD_WORDS);

        // The payload the record publishes right now — the previous frame's, for
        // the same one-region reason as the hot slot.
        let mut previous = [0u32; BODY_COLD_PAYLOAD_WORDS];
        unsafe {
            for (word, value) in previous.iter_mut().enumerate() {
                *value = (&*(slot.add(OFF_BODY_COLD_HANDLE + word * 4) as *const AtomicU32))
                    .load(Ordering::Relaxed);
            }
        }
        if previous != next {
            flags |= crate::header::BODY_COLD_FLAG_CHANGED;
        }

        unsafe {
            let gen_ptr = &*(slot.add(OFF_BODY_COLD_GENERATION) as *const AtomicU64);
            let current_gen = gen_ptr.load(Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::Release);

            for (word, value) in next.iter().enumerate() {
                (&*(slot.add(OFF_BODY_COLD_HANDLE + word * 4) as *const AtomicU32))
                    .store(*value, Ordering::Relaxed);
            }
            (&*(slot.add(OFF_BODY_COLD_FLAGS) as *const AtomicU32)).store(flags, Ordering::Relaxed);

            gen_ptr.store(current_gen.wrapping_add(2), Ordering::Release);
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

    /// Flush a single collider's state.  Layout (80 bytes):
    ///   offset 0 : generation (u64)
    ///   offset 8 : parent_body_index (u32) + padding (4)
    ///   offset 16: pos_x, pos_y, pos_z (3 × f64)
    ///   offset 40: friction (f64)
    ///   offset 48: restitution (f64)
    ///   offset 56: density (f64)
    ///   offset 64: sensor (u32), active_events (u32)
    ///   offset 72: collision_groups_memberships (u32), filter (u32)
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
        let slot = self.collider_slot_ptr(index);
        unsafe {
            let gen_ptr = &*(slot as *const AtomicU64);
            let current_gen = gen_ptr.load(Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::Release);

            (&*(slot.add(8) as *const AtomicU32)).store(parent_body_index, Ordering::Relaxed);
            (&*(slot.add(16) as *const AtomicU64)).store(pos_x.to_bits(), Ordering::Relaxed);
            (&*(slot.add(24) as *const AtomicU64)).store(pos_y.to_bits(), Ordering::Relaxed);
            (&*(slot.add(32) as *const AtomicU64)).store(pos_z.to_bits(), Ordering::Relaxed);
            (&*(slot.add(40) as *const AtomicU64)).store(friction.to_bits(), Ordering::Relaxed);
            (&*(slot.add(48) as *const AtomicU64)).store(restitution.to_bits(), Ordering::Relaxed);
            (&*(slot.add(56) as *const AtomicU64)).store(density.to_bits(), Ordering::Relaxed);
            (&*(slot.add(64) as *const AtomicU32)).store(sensor, Ordering::Relaxed);
            (&*(slot.add(68) as *const AtomicU32)).store(active_events, Ordering::Relaxed);
            (&*(slot.add(72) as *const AtomicU32))
                .store(collision_groups_memberships, Ordering::Relaxed);
            (&*(slot.add(76) as *const AtomicU32))
                .store(collision_groups_filter, Ordering::Relaxed);

            gen_ptr.store(current_gen.wrapping_add(2), Ordering::Release);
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
    /// payload having to remember.  The reserved tail is written as zero, so a
    /// host never reads a previous record's leftovers there.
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
        let slot = self.joint_slot_ptr(index);
        unsafe {
            let gen_ptr = &*(slot as *const AtomicU64);
            let current_gen = gen_ptr.load(Ordering::Relaxed);
            gen_ptr.store(current_gen.wrapping_add(1) | 1, Ordering::Release);

            (&*(slot.add(OFF_JOINT_HANDLE) as *const AtomicU64)).store(handle, Ordering::Relaxed);
            (&*(slot.add(OFF_JOINT_KIND) as *const AtomicU32)).store(kind, Ordering::Relaxed);
            (&*(slot.add(OFF_JOINT_FLAGS) as *const AtomicU32))
                .store(flags | JOINT_FLAG_VALID, Ordering::Relaxed);
            (&*(slot.add(OFF_JOINT_BODY1) as *const AtomicU64)).store(body1, Ordering::Relaxed);
            (&*(slot.add(OFF_JOINT_BODY2) as *const AtomicU64)).store(body2, Ordering::Relaxed);
            for (axis, value) in anchor1.iter().enumerate() {
                (&*(slot.add(OFF_JOINT_ANCHOR1 + axis * 8) as *const AtomicU64))
                    .store(value.to_bits(), Ordering::Relaxed);
            }
            for (axis, value) in anchor2.iter().enumerate() {
                (&*(slot.add(OFF_JOINT_ANCHOR2 + axis * 8) as *const AtomicU64))
                    .store(value.to_bits(), Ordering::Relaxed);
            }
            for (axis, value) in impulse.iter().enumerate() {
                (&*(slot.add(OFF_JOINT_IMPULSE + axis * 8) as *const AtomicU64))
                    .store(value.to_bits(), Ordering::Relaxed);
            }
            (&*(slot.add(OFF_JOINT_DOF_COUNT) as *const AtomicU32))
                .store(dof_count, Ordering::Relaxed);
            for offset in (OFF_JOINT_RESERVED..JOINT_SLOT_BYTES).step_by(4) {
                (&*(slot.add(offset) as *const AtomicU32)).store(0, Ordering::Relaxed);
            }

            gen_ptr.store(current_gen.wrapping_add(2), Ordering::Release);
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
