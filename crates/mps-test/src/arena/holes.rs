//! Mirror of `mps-arena/src/holes.rs` — body/collider/joint slots, the handle map
//! and the force-report breakdown.
//!
//! The interesting rules here are the ones a refactor can silently break: the
//! seqlock generation counter around a slot write, the handle map that
//! translates an arena index into the payload crate's opaque handle, and the
//! tail-reclaim rule that makes a shrinking body set cost one write per freed
//! slot instead of `max_bodies` writes per frame.

#[cfg(test)]
mod tests {
    use mps_arena::header::{
        BODY_COLD_FLAG_CCD_ENABLED, BODY_COLD_FLAG_CHANGED, BODY_COLD_FLAG_ENABLED,
        BODY_COLD_SLOT_BYTES, BODY_SLOT_BYTES, BODY_SLOT_FLAG_CHANGED, BODY_SLOT_FLAGS_OFFSET,
        COLLIDER_SLOT_BYTES, COLLIDER_SLOT_FLAG_CHANGED, COLLIDER_SLOT_FLAGS_OFFSET,
        EVENT_SLOT_BYTES, FORCE_REPORT_SLOT_SIZE, FORCE_REPORT_SLOTS, JOINT_FLAG_CHANGED,
        JOINT_FLAG_ENABLED, JOINT_FLAG_VALID, JOINT_SLOT_BYTES, OFF_BODY_COLD_ANGULAR_DAMPING,
        OFF_BODY_COLD_FLAGS, OFF_BODY_COLD_GENERATION, OFF_BODY_COLD_GRAVITY_SCALE,
        OFF_BODY_COLD_HANDLE, OFF_BODY_COLD_INV_MASS, OFF_BODY_COLD_LINEAR_DAMPING,
        OFF_BODY_COLD_LOCKED_AXES, OFF_BODY_COLD_MASS, OFF_BODY_COLD_SLOTS, OFF_BODY_COUNT,
        OFF_BODY_HANDLE_MAP, OFF_COLLIDER_COUNT, OFF_COLLIDER_SLOTS, OFF_EVENT_RING,
        OFF_FORCE_LAW_COUNT, OFF_FORCE_REPORT, OFF_JOINT_ANCHOR1, OFF_JOINT_ANCHOR2,
        OFF_JOINT_BODY1, OFF_JOINT_BODY2, OFF_JOINT_COUNT, OFF_JOINT_DOF_COUNT, OFF_JOINT_FLAGS,
        OFF_JOINT_HANDLE, OFF_JOINT_IMPULSE, OFF_JOINT_KIND, OFF_JOINT_RESERVED, OFF_JOINT_SLOTS,
    };
    use mps_arena::layout::{CMD_ARG_STRIDE, CMD_OFF_ARG0};
    use mps_arena::{Arena, ArenaSpec, CMD_ARG_COUNT};

    /// The wire parameters `mps-core` supplies today.
    fn spec() -> ArenaSpec {
        ArenaSpec {
            magic: 0x4D50535F4152454E,
            version: 7,
            header_size: 176,
            body_slot_stride: 144,
            collider_slot_stride: 96,
            cmd_slot_stride: 64,
            event_slot_stride: 64,
            max_bodies: 100_000_000,
            max_colliders: 100_000_000,
            collider_side: true,
            max_events: 100_000_000,
            max_commands: 100_000_000,
            max_joints: 16_384,
            joint_slot_stride: 128,
            body_cold_slot_stride: 64,
            segment_bytes: 1024 * 1024 * 1024,
            max_segments: 1024,
            max_total_bytes: 1024 * 1024 * 1024 * 1024,
            flag_segmented: 1,
        }
    }

    fn generation(slot: *mut u8) -> u64 {
        unsafe { (slot as *const u64).read_unaligned() }
    }

    /// A slot write publishes the documented words and brackets them with an
    /// even generation counter (odd while writing, even when stable).
    #[test]
    fn a_body_slot_write_is_bracketed_by_the_generation_counter() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let slot = arena.body_slot_ptr(0);
        assert_eq!(generation(slot), 0, "a fresh arena starts with empty slots");

        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 2, 1, 42, 0.0, 0.0, 0.0, 1.0,
        );
        let after_first = generation(slot);
        assert_eq!(
            after_first % 2,
            0,
            "a finished write leaves an even generation"
        );
        assert!(after_first > 0);

        unsafe {
            assert!((((slot.add(8)) as *const f64).read_unaligned() - 1.0).abs() < 1e-12);
            assert!((((slot.add(24)) as *const f64).read_unaligned() - 3.0).abs() < 1e-12);
            assert!((((slot.add(48)) as *const f64).read_unaligned() - 0.3).abs() < 1e-12);
            assert!((((slot.add(72)) as *const f64).read_unaligned() - 0.03).abs() < 1e-12);
            assert_eq!((slot.add(80) as *const u32).read_unaligned(), 2);
            assert_eq!((slot.add(84) as *const u32).read_unaligned(), 1);
            assert_eq!((slot.add(88) as *const u64).read_unaligned(), 42);
        }

        arena.flush_body(
            0, 9.0, 8.0, 7.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        assert!(
            generation(slot) > after_first,
            "the generation advances on every write"
        );
        assert_eq!(generation(slot) % 2, 0);

        // An out-of-range index is ignored instead of writing past the array.
        arena.flush_body(
            7, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
    }

    /// The rotation is the **appended** tail of the hot slot: it lands at
    /// 96..128 and every pre-existing field kept the offset it had when the slot
    /// was 96 bytes wide.
    ///
    /// This is the whole point of the widening — a host that read a pose before
    /// keeps reading it at the same offset, and only has to learn that the slot
    /// is now 32 bytes longer and ends with four `f64`.
    #[test]
    fn the_body_rotation_lands_at_96_and_nothing_else_moved() {
        let arena = Arena::new(spec(), 2, 0, 0, 0).expect("arena creation failed");
        // A quaternion whose four components are all distinct, so a shifted read
        // cannot produce a matching tuple.
        let quat = [0.25, -0.5, 0.75, 0.5];
        arena.flush_body(
            0,
            1.0,
            2.0,
            3.0,
            4.0,
            5.0,
            6.0,
            7.0,
            8.0,
            9.0,
            2,
            1,
            0xDEAD_BEEF,
            quat[0],
            quat[1],
            quat[2],
            quat[3],
        );

        let slot = arena.body_slot_ptr(0);
        unsafe {
            // The pre-existing fields, at the offsets they always had.
            assert_eq!((slot.add(8) as *const f64).read_unaligned(), 1.0);
            assert_eq!((slot.add(16) as *const f64).read_unaligned(), 2.0);
            assert_eq!((slot.add(24) as *const f64).read_unaligned(), 3.0);
            assert_eq!((slot.add(32) as *const f64).read_unaligned(), 4.0);
            assert_eq!((slot.add(40) as *const f64).read_unaligned(), 5.0);
            assert_eq!((slot.add(48) as *const f64).read_unaligned(), 6.0);
            assert_eq!((slot.add(56) as *const f64).read_unaligned(), 7.0);
            assert_eq!((slot.add(64) as *const f64).read_unaligned(), 8.0);
            assert_eq!((slot.add(72) as *const f64).read_unaligned(), 9.0);
            assert_eq!((slot.add(80) as *const u32).read_unaligned(), 2);
            assert_eq!((slot.add(84) as *const u32).read_unaligned(), 1);
            assert_eq!(
                (slot.add(88) as *const u64).read_unaligned(),
                0xDEAD_BEEF,
                "user_data kept offset 88"
            );
            // The appended rotation.
            for (index, expected) in quat.iter().enumerate() {
                let value = (slot.add(96 + index * 8) as *const f64).read_unaligned();
                assert_eq!(
                    value, *expected,
                    "quat component {index} at 96 + {index} * 8"
                );
            }
            // The rotation is the appended tail of the 128-byte payload, and the
            // flags word was appended after it: the slot is 144 bytes and the next
            // slot starts exactly there.
            assert_eq!(
                spec().body_slot_stride,
                144,
                "the hot slot is 144 bytes: 96 of pose block, 32 of rotation, the flags word and 12 reserved"
            );
            assert_eq!(BODY_SLOT_BYTES, 144);
            assert_eq!(BODY_SLOT_FLAGS_OFFSET, 128);
            assert_eq!(
                (slot.add(BODY_SLOT_FLAGS_OFFSET) as *const u32).read_unaligned(),
                BODY_SLOT_FLAG_CHANGED,
                "a first flush into the zeroed slot publishes a payload that differs from it"
            );
            // The 12 reserved bytes behind the flags word are zero, always.
            for offset in (BODY_SLOT_FLAGS_OFFSET + 4..BODY_SLOT_BYTES).step_by(4) {
                assert_eq!(
                    (slot.add(offset) as *const u32).read_unaligned(),
                    0,
                    "reserved byte {offset} of the hot slot is not zero"
                );
            }
            assert_eq!(
                (slot.add(BODY_SLOT_BYTES) as *const u64).read_unaligned(),
                0,
                "byte 144 belongs to the next slot, which was never written"
            );
            let second = arena.body_slot_ptr(1);
            assert_eq!(
                second,
                slot.add(BODY_SLOT_BYTES),
                "slots are one stride apart"
            );
        }
    }

    /// The flags word is what lets a host skip re-uploading a body that did not
    /// change: it is set when the payload differs from the one the previous
    /// published frame carried and cleared when the payload is byte-for-byte the
    /// same.
    ///
    /// The arena holds one region, so the slot's own bytes are the previous
    /// frame's payload; that is why the writer can answer the question without a
    /// second copy. The generation stays even after every flush, so the bit is
    /// always published inside a closed seqlock window.
    #[test]
    fn the_changed_bit_tracks_the_previous_published_payload() {
        let arena = Arena::new(spec(), 2, 0, 0, 0).expect("arena creation failed");
        let slot = arena.body_slot_ptr(0);
        let flags = |slot: *mut u8| unsafe {
            (slot.add(BODY_SLOT_FLAGS_OFFSET) as *const u32).read_unaligned()
        };

        // First frame: the slot was zeroed, the payload is not, so it differs.
        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.5, 0.25, 0.125, 0.0, 0.0, 0.0, 0, 0, 7, 0.0, 0.0, 0.0, 1.0,
        );
        assert_eq!(generation(slot) % 2, 0);
        assert_eq!(
            flags(slot),
            BODY_SLOT_FLAG_CHANGED,
            "the first payload differs from the zeroed slot it replaced"
        );

        // Second frame, byte-for-byte the same payload: the bit clears, because
        // nothing in the slot changed since the frame the host already has.
        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.5, 0.25, 0.125, 0.0, 0.0, 0.0, 0, 0, 7, 0.0, 0.0, 0.0, 1.0,
        );
        assert_eq!(generation(slot) % 2, 0, "still an even generation");
        assert_eq!(
            flags(slot),
            0,
            "an identical payload must clear the changed bit"
        );

        // One different word — and it is not movement, it is `user_data` — sets
        // it again: the comparison covers every payload byte, not the pose.
        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.5, 0.25, 0.125, 0.0, 0.0, 0.0, 0, 0, 8, 0.0, 0.0, 0.0, 1.0,
        );
        assert_eq!(flags(slot), BODY_SLOT_FLAG_CHANGED);

        // A one-bit change deep in the rotation tail is enough as well.
        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.5, 0.25, 0.125, 0.0, 0.0, 0.0, 0, 0, 8, 0.0, 0.0, 0.0, 1.5,
        );
        assert_eq!(flags(slot), BODY_SLOT_FLAG_CHANGED);

        // Going back to an older payload still counts as a change, because the
        // comparison is against the frame published immediately before this one
        // (which carried 1.5), not against any earlier frame. A host that skipped
        // that write would keep showing the 1.5 orientation.
        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.5, 0.25, 0.125, 0.0, 0.0, 0.0, 0, 0, 8, 0.0, 0.0, 0.0, 1.0,
        );
        assert_eq!(
            flags(slot),
            BODY_SLOT_FLAG_CHANGED,
            "a payload that differs from the immediately previous frame is a change, \
             even when an older frame carried the same bytes"
        );

        // Repeating that payload clears it: the bit is recomputed from scratch on
        // every flush, never latched.
        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.5, 0.25, 0.125, 0.0, 0.0, 0.0, 0, 0, 8, 0.0, 0.0, 0.0, 1.0,
        );
        assert_eq!(flags(slot), 0);

        // The reserved bytes behind the flags word are part of the record and
        // stay zero through every one of those flushes.
        unsafe {
            for offset in (BODY_SLOT_FLAGS_OFFSET + 4..BODY_SLOT_BYTES).step_by(4) {
                assert_eq!(
                    (slot.add(offset) as *const u32).read_unaligned(),
                    0,
                    "reserved byte {offset} of the hot slot is not zero"
                );
            }
        }
    }

    /// A slot the arena handed to a different body must never let a reader
    /// mistake the new tenant for the old one: replacing the body changes the
    /// payload the slot carries, so the changed bit is set.
    #[test]
    fn a_reused_slot_reports_the_new_tenant_as_changed() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let slot = arena.body_slot_ptr(2);
        let flags = |slot: *mut u8| unsafe {
            (slot.add(BODY_SLOT_FLAGS_OFFSET) as *const u32).read_unaligned()
        };

        // The old tenant, published twice so the slot is in its settled state:
        // the second frame reports "unchanged".
        for _ in 0..2 {
            arena.flush_body(
                2, 4.0, 5.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0xAA, 0.0, 0.0, 0.0, 1.0,
            );
        }
        assert_eq!(flags(slot), 0, "the old tenant settled to unchanged");

        // The slot is freed and reused by a different body.
        arena.clear_body_slot(2);
        assert_eq!(generation(slot), 0, "a freed slot is generation 0");
        arena.flush_body(
            2, 9.0, 9.0, 9.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0xBB, 0.0, 0.0, 0.0, 1.0,
        );
        assert_eq!(
            flags(slot),
            BODY_SLOT_FLAG_CHANGED,
            "a new tenant's payload differs from the one the slot last published, so a reader \
             can never mistake it for the old body"
        );
    }

    /// The cold record answers the same question with the flags word it already
    /// had: bit2 is "differs from the previous published frame", computed the
    /// same way against the record's own bytes, so the cold region needs no new
    /// field and no new bytes.
    #[test]
    fn the_cold_changed_bit_tracks_the_previous_published_payload() {
        let arena = Arena::new(spec(), 2, 0, 0, 0).expect("arena creation failed");
        let record = arena.body_cold_slot_ptr(0);
        let flags = |record: *mut u8| unsafe {
            (record.add(OFF_BODY_COLD_FLAGS) as *const u32).read_unaligned()
        };

        arena.flush_body_cold(0, 0x11, 2.0, 0.5, 0.0, 0.0, 1.0, 0, false, true);
        assert_eq!(generation(record) % 2, 0);
        assert_eq!(
            flags(record),
            BODY_COLD_FLAG_ENABLED | BODY_COLD_FLAG_CHANGED,
            "the first record differs from the zeroed slot it replaced"
        );

        // Identical payload: the body flags survive, the changed bit clears.
        arena.flush_body_cold(0, 0x11, 2.0, 0.5, 0.0, 0.0, 1.0, 0, false, true);
        assert_eq!(generation(record) % 2, 0);
        assert_eq!(
            flags(record),
            BODY_COLD_FLAG_ENABLED,
            "an identical cold payload must clear the changed bit"
        );

        // One payload word moves: mass, damping and locked axes are all covered.
        arena.flush_body_cold(0, 0x11, 3.0, 0.5, 0.0, 0.0, 1.0, 0, false, true);
        assert_eq!(
            flags(record),
            BODY_COLD_FLAG_ENABLED | BODY_COLD_FLAG_CHANGED
        );
        arena.flush_body_cold(0, 0x11, 3.0, 0.5, 0.0, 0.0, 1.0, 0b10, false, true);
        assert_eq!(
            flags(record),
            BODY_COLD_FLAG_ENABLED | BODY_COLD_FLAG_CHANGED,
            "locked_axes is part of the compared payload"
        );

        // The two body-flag bits live in the same word but are *not* part of the
        // comparison: flipping only those does not claim the payload changed.
        arena.flush_body_cold(0, 0x11, 3.0, 0.5, 0.0, 0.0, 1.0, 0b10, true, true);
        assert_eq!(
            flags(record),
            BODY_COLD_FLAG_CCD_ENABLED | BODY_COLD_FLAG_ENABLED,
            "the changed bit compares the payload, and the flags word is not part of it"
        );
    }

    /// Clearing a slot is what tells the host the body is gone (generation 0).
    #[test]
    fn clearing_a_slot_resets_its_generation() {
        let arena = Arena::new(spec(), 2, 0, 0, 0).expect("arena creation failed");
        arena.flush_body(
            1, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        assert!(generation(arena.body_slot_ptr(1)) > 0);

        arena.clear_body_slot(1);
        assert_eq!(generation(arena.body_slot_ptr(1)), 0);
        // Out of range stays a no-op.
        arena.clear_body_slot(9);
    }

    /// The tail-reclaim rule: only `[active .. previous]` is cleared, so a
    /// stable count writes nothing at all and a shrinking one frees exactly the
    /// slots it stopped filling.
    #[test]
    fn the_body_tail_reclaim_only_touches_the_shrunken_range() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        for index in 0..3 {
            arena.flush_body(
                index,
                index as f64,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0,
                0,
                0,
                0.0,
                0.0,
                0.0,
                1.0,
            );
        }
        arena.finish_body_flush(3);
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 3);
        let kept = generation(arena.body_slot_ptr(0));

        // Shrink to one live body: slots 1 and 2 are reclaimed, slot 0 is not
        // rewritten and slot 3 (never filled) stays generation 0.
        arena.finish_body_flush(1);
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 1);
        assert_eq!(generation(arena.body_slot_ptr(0)), kept);
        assert_eq!(generation(arena.body_slot_ptr(1)), 0);
        assert_eq!(generation(arena.body_slot_ptr(2)), 0);
        assert_eq!(generation(arena.body_slot_ptr(3)), 0);

        // The freed slots are reusable: a later flush simply writes them again.
        arena.flush_body(
            1, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        arena.finish_body_flush(2);
        let reused = generation(arena.body_slot_ptr(1));
        assert!(reused > 0 && reused.is_multiple_of(2));
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 2);
    }

    // -----------------------------------------------------------------------
    // Body cold records: 64 bytes per body, seqlock-guarded, last region
    // -----------------------------------------------------------------------

    /// Every cold field lands on the offset the published table claims, and the
    /// record is bracketed by its own even generation counter — the same seqlock
    /// rule the hot slot follows, so a host can read one cold field without
    /// tearing against the next step's flush.
    ///
    /// The values are distinct per field, so a record shifted by one field would
    /// read its neighbour's number instead of its own.
    #[test]
    fn a_body_cold_record_lands_on_the_published_offsets() {
        assert_eq!(BODY_COLD_SLOT_BYTES, 64);
        assert_eq!(
            OFF_BODY_COLD_GENERATION, 0,
            "the seqlock word comes first in a cold record"
        );
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let base = arena.header_u64(OFF_BODY_COLD_SLOTS) as usize;
        assert!(base > 0, "the cold region offset is published");

        // A freshly created arena: the record exists (it is inside the region)
        // but holds no body, so its generation is the "idle" even value 0.
        let fresh = arena.body_cold_slot_ptr(0);
        assert_eq!(generation(fresh), 0, "an unwritten record is idle");
        assert_eq!(
            generation(fresh) % 2,
            0,
            "the idle generation is even, so a reader can accept it as stable"
        );

        arena.flush_body_cold(
            0,
            0xDEAD_BEEF_0000_0001,
            2.5,
            0.4,
            0.125,
            0.25,
            -9.81,
            0b101,
            true,
            false,
        );

        let record = arena.body_cold_slot_ptr(0);
        assert_eq!(
            record,
            arena.as_ptr().cast_mut().wrapping_add(base),
            "cold record 0 starts at the published base"
        );
        let written = generation(record);
        assert_eq!(written % 2, 0, "a finished write leaves an even generation");
        assert!(written > 0, "a published record is not generation 0");
        unsafe {
            assert_eq!(
                (record.add(OFF_BODY_COLD_HANDLE) as *const u64).read_unaligned(),
                0xDEAD_BEEF_0000_0001
            );
            assert_eq!(
                (record.add(OFF_BODY_COLD_MASS) as *const f64).read_unaligned(),
                2.5
            );
            assert_eq!(
                (record.add(OFF_BODY_COLD_INV_MASS) as *const f64).read_unaligned(),
                0.4
            );
            assert_eq!(
                (record.add(OFF_BODY_COLD_LINEAR_DAMPING) as *const f64).read_unaligned(),
                0.125
            );
            assert_eq!(
                (record.add(OFF_BODY_COLD_ANGULAR_DAMPING) as *const f64).read_unaligned(),
                0.25
            );
            assert_eq!(
                (record.add(OFF_BODY_COLD_GRAVITY_SCALE) as *const f64).read_unaligned(),
                -9.81
            );
            assert_eq!(
                (record.add(OFF_BODY_COLD_LOCKED_AXES) as *const u32).read_unaligned(),
                0b101
            );
            let flags = (record.add(OFF_BODY_COLD_FLAGS) as *const u32).read_unaligned();
            assert_eq!(
                flags & BODY_COLD_FLAG_CCD_ENABLED,
                BODY_COLD_FLAG_CCD_ENABLED,
                "ccd_enabled is flag bit 0"
            );
            assert_eq!(
                flags & BODY_COLD_FLAG_ENABLED,
                0,
                "a disabled body says so: enabled is flag bit 1"
            );
            // The record is 64 bytes and the next one starts exactly there.
            assert_eq!(BODY_COLD_SLOT_BYTES, spec().body_cold_slot_stride as usize);
            assert_eq!(
                arena.body_cold_slot_ptr(1),
                record.add(BODY_COLD_SLOT_BYTES),
                "cold records are one stride apart"
            );
        }

        // The next write advances the seqlock and overwrites in place.
        arena.flush_body_cold(
            0,
            0xDEAD_BEEF_0000_0002,
            0.0,
            0.0,
            0.0,
            0.0,
            1.0,
            0,
            false,
            true,
        );
        let next = generation(record);
        assert!(next > written, "the generation advances on every write");
        assert_eq!(next % 2, 0);
        unsafe {
            let flags = (record.add(OFF_BODY_COLD_FLAGS) as *const u32).read_unaligned();
            assert_eq!(flags & BODY_COLD_FLAG_CCD_ENABLED, 0);
            assert_eq!(flags & BODY_COLD_FLAG_ENABLED, BODY_COLD_FLAG_ENABLED);
        }

        // Out-of-range indices and a region-less arena are inert: never a write
        // past the region, never a write into the header.
        arena.flush_body_cold(9, 1, 1.0, 1.0, 0.0, 0.0, 1.0, 0, false, true);
        let mut no_cold = spec();
        no_cold.body_cold_slot_stride = 0;
        let bare = Arena::new(no_cold, 4, 0, 0, 0).expect("arena creation failed");
        bare.flush_body_cold(0, 1, 1.0, 1.0, 0.0, 0.0, 1.0, 0, false, true);
        assert_eq!(bare.header_u64(OFF_BODY_COLD_SLOTS), 0);
        assert_eq!(bare.body_cold_slot_stride(), 0);
        bare.finish_body_cold_flush(2);
    }

    /// The cold tail reclaim only touches the records a shorter flush stopped
    /// filling, exactly like the hot slots: a stable body count costs no write.
    #[test]
    fn the_body_cold_tail_reclaim_only_touches_the_shrunken_range() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        for index in 0..3u32 {
            arena.flush_body_cold(
                index,
                u64::from(index),
                f64::from(index) + 1.0,
                1.0,
                0.0,
                0.0,
                1.0,
                0,
                false,
                true,
            );
        }
        arena.finish_body_cold_flush(3);
        let kept = generation(arena.body_cold_slot_ptr(0));

        arena.finish_body_cold_flush(1);
        assert_eq!(
            generation(arena.body_cold_slot_ptr(0)),
            kept,
            "a record that is still published is not rewritten"
        );
        for index in 1..3 {
            assert_eq!(
                generation(arena.body_cold_slot_ptr(index)),
                0,
                "record {index} should have been reclaimed to generation 0"
            );
        }
        assert_eq!(
            generation(arena.body_cold_slot_ptr(3)),
            0,
            "a record that was never filled stays empty"
        );

        // Explicit clearing is the same sentinel, and out of range stays a no-op.
        arena.flush_body_cold(1, 7, 1.0, 1.0, 0.0, 0.0, 1.0, 0, false, true);
        assert!(generation(arena.body_cold_slot_ptr(1)) > 0);
        arena.clear_body_cold_slot(1);
        assert_eq!(generation(arena.body_cold_slot_ptr(1)), 0);
        arena.clear_body_cold_slot(9);
    }

    /// The handle map stores the payload crate's handle as an opaque `u64`
    /// beside the slot, one entry per body index.
    #[test]
    fn the_handle_map_translates_an_arena_index_to_a_handle() {
        let arena = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let map = arena.header_u64(OFF_BODY_HANDLE_MAP) as usize;
        assert!(map > 0);

        arena.write_body_handle(2, 0xDEAD_BEEF_0000_0001);
        arena.write_body_handle(0, 0x0000_0000_0000_0007);
        unsafe {
            let entry = |index: usize| {
                let address = arena.as_ptr().add(map + index * 8) as *const u64;
                address.read_unaligned()
            };
            assert_eq!(entry(0), 7);
            assert_eq!(entry(1), 0, "an unwritten entry stays zero");
            assert_eq!(entry(2), 0xDEAD_BEEF_0000_0001);
        }

        // Out of range is ignored rather than writing into the next region.
        arena.write_body_handle(9, u64::MAX);
    }

    /// Collider slots follow the same seqlock shape with their own layout.
    #[test]
    fn a_collider_slot_write_and_tail_reclaim() {
        let arena = Arena::new(spec(), 0, 4, 0, 0).expect("arena creation failed");
        arena.flush_collider(0, 3, 1.0, 2.0, 3.0, 0.5, 0.25, 1.5, 1, 8, 4, 2);

        let offset = arena.header_u64(OFF_COLLIDER_SLOTS) as usize;
        let slot = arena.as_ptr().cast_mut().wrapping_add(offset);
        assert_eq!(generation(slot) % 2, 0);
        assert!(generation(slot) > 0);
        unsafe {
            assert_eq!((slot.add(8) as *const u32).read_unaligned(), 3);
            assert!(((slot.add(16) as *const f64).read_unaligned() - 1.0).abs() < 1e-12);
            assert!(((slot.add(40) as *const f64).read_unaligned() - 0.5).abs() < 1e-12);
            assert!(((slot.add(48) as *const f64).read_unaligned() - 0.25).abs() < 1e-12);
            assert!(((slot.add(56) as *const f64).read_unaligned() - 1.5).abs() < 1e-12);
            assert_eq!((slot.add(64) as *const u32).read_unaligned(), 1);
            assert_eq!((slot.add(68) as *const u32).read_unaligned(), 8);
            assert_eq!((slot.add(72) as *const u32).read_unaligned(), 4);
            assert_eq!((slot.add(76) as *const u32).read_unaligned(), 2);
        }

        arena.finish_collider_flush(1);
        assert_eq!(arena.header_u32(OFF_COLLIDER_COUNT), 1);
        arena.flush_collider(1, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0);
        arena.finish_collider_flush(2);
        arena.finish_collider_flush(1);
        let second = arena
            .as_ptr()
            .cast_mut()
            .wrapping_add(offset + spec().collider_slot_stride as usize);
        assert_eq!(
            generation(second),
            0,
            "the freed collider slot is reclaimed"
        );
        assert_eq!(arena.header_u32(OFF_COLLIDER_COUNT), 1);
    }

    /// The collider slot answers the same question as the body slot with the
    /// flags word arena version 7 appended at `+80`: set when the payload differs
    /// from the one the previous published frame carried, cleared when the payload
    /// is byte-for-byte the same.
    ///
    /// The reserved twelve bytes behind the word stay zero through every flush,
    /// and the record is 96 bytes, so the next collider starts exactly there.
    #[test]
    fn the_collider_changed_bit_tracks_the_previous_published_payload() {
        assert_eq!(COLLIDER_SLOT_BYTES, 96);
        assert_eq!(COLLIDER_SLOT_FLAGS_OFFSET, 80);
        assert_eq!(spec().collider_slot_stride as usize, COLLIDER_SLOT_BYTES);

        let arena = Arena::new(spec(), 0, 2, 0, 0).expect("arena creation failed");
        let base = arena.header_u64(OFF_COLLIDER_SLOTS) as usize;
        assert!(base > 0, "the collider region offset is published");
        let slot = arena.as_ptr().cast_mut().wrapping_add(base);
        let flags = |slot: *mut u8| unsafe {
            (slot.add(COLLIDER_SLOT_FLAGS_OFFSET) as *const u32).read_unaligned()
        };

        // First frame: the slot was zeroed, the payload is not, so it differs.
        arena.flush_collider(0, 3, 1.0, 2.0, 3.0, 0.5, 0.25, 1.5, 1, 8, 4, 2);
        assert_eq!(generation(slot) % 2, 0, "a finished write is stable");
        assert_eq!(
            flags(slot),
            COLLIDER_SLOT_FLAG_CHANGED,
            "the first payload differs from the zeroed slot it replaced"
        );

        // Second frame, byte-for-byte the same payload: the bit clears, because
        // the host's copy of this collider is already up to date.
        arena.flush_collider(0, 3, 1.0, 2.0, 3.0, 0.5, 0.25, 1.5, 1, 8, 4, 2);
        assert_eq!(
            flags(slot),
            0,
            "an identical payload must clear the collider's changed bit"
        );

        // A word that is not movement — the collision-group filter — sets it
        // again: the comparison covers every payload word, not the position.
        arena.flush_collider(0, 3, 1.0, 2.0, 3.0, 0.5, 0.25, 1.5, 1, 8, 4, 3);
        assert_eq!(flags(slot), COLLIDER_SLOT_FLAG_CHANGED);

        // A moved collider sets it too, and the parent index is part of the
        // compared payload as well.
        arena.flush_collider(0, 3, 9.0, 2.0, 3.0, 0.5, 0.25, 1.5, 1, 8, 4, 3);
        assert_eq!(flags(slot), COLLIDER_SLOT_FLAG_CHANGED);
        arena.flush_collider(0, 4, 9.0, 2.0, 3.0, 0.5, 0.25, 1.5, 1, 8, 4, 3);
        assert_eq!(flags(slot), COLLIDER_SLOT_FLAG_CHANGED);

        // Repeating the payload clears it: the bit is recomputed from scratch,
        // never latched.
        arena.flush_collider(0, 4, 9.0, 2.0, 3.0, 0.5, 0.25, 1.5, 1, 8, 4, 3);
        assert_eq!(flags(slot), 0);

        // The reserved bytes behind the flags word are zero through every one of
        // those flushes, and the record is one 96-byte access unit.
        unsafe {
            for offset in (COLLIDER_SLOT_FLAGS_OFFSET + 4..COLLIDER_SLOT_BYTES).step_by(4) {
                assert_eq!(
                    (slot.add(offset) as *const u32).read_unaligned(),
                    0,
                    "reserved byte {offset} of the collider slot is not zero"
                );
            }
        }
        let second = arena
            .as_ptr()
            .cast_mut()
            .wrapping_add(base + COLLIDER_SLOT_BYTES);
        assert_eq!(
            generation(second),
            0,
            "byte 96 belongs to the next collider, which was never written"
        );
    }

    /// The force breakdown publishes a count and zeroes the slots that the
    /// current step did not fill, so a stale contribution cannot be read.
    #[test]
    fn the_force_breakdown_zeroes_its_unused_slots() {
        let arena = Arena::new(spec(), 0, 0, 0, 0).expect("arena creation failed");
        let base = arena.header_u64(OFF_FORCE_REPORT) as usize;
        assert!(base > 0);

        arena.write_force_contribution(0, [1.0, 2.0, 3.0], 7, 5);
        arena.write_force_contribution(1, [4.0, 5.0, 6.0], 8, 6);
        arena.finish_force_report(2);
        assert_eq!(arena.header_u32(OFF_FORCE_LAW_COUNT), 2,);

        unsafe {
            let entry = |slot: usize, at: usize| {
                let address = arena
                    .as_ptr()
                    .add(base + slot * FORCE_REPORT_SLOT_SIZE + at);
                (address as *const f64).read_unaligned()
            };
            assert!((entry(0, 0) - 1.0).abs() < 1e-12);
            assert!((entry(0, 16) - 3.0).abs() < 1e-12);
            assert!((entry(1, 8) - 5.0).abs() < 1e-12);
            let body_count = (arena.as_ptr().add(base + 24) as *const u32).read_unaligned();
            assert_eq!(body_count, 7);
            let type_tag = (arena.as_ptr().add(base + 28) as *const u32).read_unaligned();
            assert_eq!(type_tag, 5);
        }

        // A frame with one contribution clears the second slot again.
        arena.finish_force_report(1);
        assert_eq!(arena.header_u32(OFF_FORCE_LAW_COUNT), 1);
        unsafe {
            let second = arena.as_ptr().add(base + FORCE_REPORT_SLOT_SIZE) as *const f64;
            assert_eq!(second.read_unaligned(), 0.0);
            let second_count = arena.as_ptr().add(base + FORCE_REPORT_SLOT_SIZE + 24) as *const u32;
            assert_eq!(second_count.read_unaligned(), 0);
        }

        // Out-of-range slots are ignored instead of running past the region.
        arena.write_force_contribution(FORCE_REPORT_SLOTS as u32, [9.0, 9.0, 9.0], 1, 1);
    }

    // -----------------------------------------------------------------------
    // Joint records: 128 bytes, seqlock-guarded like a body slot
    // -----------------------------------------------------------------------

    /// The wire parameters with a small joint region, so the tests can address
    /// individual records.
    fn joints_spec(capacity: u32) -> ArenaSpec {
        let mut spec = spec();
        spec.max_joints = capacity;
        spec
    }

    /// Write one joint record through the shared writer, then read the raw bytes
    /// back at the offsets the published table claims. A moved field would make
    /// exactly one of these reads return its neighbour's value.
    #[test]
    fn a_joint_record_lands_on_the_published_offsets() {
        assert_eq!(JOINT_SLOT_BYTES, 128);
        let arena = Arena::new(joints_spec(4), 0, 0, 0, 0).expect("arena creation failed");
        assert!(arena.header_u64(OFF_JOINT_SLOTS) > 0);

        arena.flush_joint(
            0,
            0xDEAD_BEEF_0000_0001,
            1,
            JOINT_FLAG_ENABLED,
            0x11,
            0x22,
            [1.5, 2.5, 3.5],
            [-1.5, -2.5, -3.5],
            [0.25, 0.5, 0.75],
            1,
        );

        let slot = arena.joint_slot_ptr(0);
        let generation = unsafe { (slot as *const u64).read_unaligned() };
        assert_eq!(
            generation % 2,
            0,
            "a finished write leaves an even generation"
        );
        assert!(generation > 0, "a published record is not generation 0");
        unsafe {
            assert_eq!(
                (slot.add(OFF_JOINT_HANDLE) as *const u64).read_unaligned(),
                0xDEAD_BEEF_0000_0001
            );
            assert_eq!((slot.add(OFF_JOINT_KIND) as *const u32).read_unaligned(), 1);
            let flags = (slot.add(OFF_JOINT_FLAGS) as *const u32).read_unaligned();
            assert_eq!(flags & JOINT_FLAG_ENABLED, JOINT_FLAG_ENABLED);
            assert_eq!(
                flags & JOINT_FLAG_VALID,
                JOINT_FLAG_VALID,
                "the writer marks a published record valid"
            );
            assert_eq!(
                (slot.add(OFF_JOINT_BODY1) as *const u64).read_unaligned(),
                0x11
            );
            assert_eq!(
                (slot.add(OFF_JOINT_BODY2) as *const u64).read_unaligned(),
                0x22
            );
            for (axis, expected) in [1.5f64, 2.5, 3.5].iter().enumerate() {
                let value = (slot.add(OFF_JOINT_ANCHOR1 + axis * 8) as *const f64).read_unaligned();
                assert!((value - expected).abs() < 1e-12, "anchor1 axis {axis}");
            }
            for (axis, expected) in [-1.5f64, -2.5, -3.5].iter().enumerate() {
                let value = (slot.add(OFF_JOINT_ANCHOR2 + axis * 8) as *const f64).read_unaligned();
                assert!((value - expected).abs() < 1e-12, "anchor2 axis {axis}");
            }
            for (axis, expected) in [0.25f64, 0.5, 0.75].iter().enumerate() {
                let value = (slot.add(OFF_JOINT_IMPULSE + axis * 8) as *const f64).read_unaligned();
                assert!((value - expected).abs() < 1e-12, "impulse axis {axis}");
            }
            assert_eq!(
                (slot.add(OFF_JOINT_DOF_COUNT) as *const u32).read_unaligned(),
                1
            );
            // The reserved tail is zero, always: it is not free scratch space for
            // a later field without a new layout version.
            for offset in (OFF_JOINT_RESERVED..JOINT_SLOT_BYTES).step_by(4) {
                assert_eq!(
                    (slot.add(offset) as *const u32).read_unaligned(),
                    0,
                    "reserved byte {offset} is not zero"
                );
            }
        }

        // The next write advances the seqlock and overwrites in place.
        arena.flush_joint(
            0,
            0xDEAD_BEEF_0000_0002,
            0,
            0,
            0x33,
            0x44,
            [0.0; 3],
            [0.0; 3],
            [0.0; 3],
            0,
        );
        let next = unsafe { (slot as *const u64).read_unaligned() };
        assert!(next > generation, "the generation advances on every write");
        assert_eq!(next % 2, 0);
        unsafe {
            assert_eq!(
                (slot.add(OFF_JOINT_HANDLE) as *const u64).read_unaligned(),
                0xDEAD_BEEF_0000_0002
            );
            let flags = (slot.add(OFF_JOINT_FLAGS) as *const u32).read_unaligned();
            assert_eq!(flags & JOINT_FLAG_ENABLED, 0, "a disabled joint says so");
        }

        // Out-of-range indices and a region-less arena are inert, never a write
        // past the region or into the header.
        arena.flush_joint(9, 1, 1, 0, 0, 0, [0.0; 3], [0.0; 3], [0.0; 3], 0);
        let mut no_joints = spec();
        no_joints.max_joints = 0;
        no_joints.joint_slot_stride = 0;
        let bare = Arena::new(no_joints, 0, 0, 0, 0).expect("arena creation failed");
        bare.flush_joint(0, 1, 1, 0, 0, 0, [0.0; 3], [0.0; 3], [0.0; 3], 0);
        assert_eq!(bare.header_u64(OFF_JOINT_SLOTS), 0);
        assert_eq!(bare.joint_count(), 0);
    }

    /// Clearing a record is generation 0, and the tail reclaim only touches the
    /// records a shorter flush stopped filling.
    #[test]
    fn the_joint_tail_reclaim_only_touches_the_shrunken_range() {
        let arena = Arena::new(joints_spec(4), 0, 0, 0, 0).expect("arena creation failed");
        for index in 0..3u32 {
            arena.flush_joint(
                index,
                u64::from(index),
                1,
                JOINT_FLAG_ENABLED,
                0,
                0,
                [0.0; 3],
                [0.0; 3],
                [0.0; 3],
                1,
            );
        }
        arena.finish_joint_flush(3);
        assert_eq!(arena.header_u32(OFF_JOINT_COUNT), 3);
        assert_eq!(arena.joint_count(), 3);

        let kept = unsafe { (arena.joint_slot_ptr(0) as *const u64).read_unaligned() };
        arena.finish_joint_flush(1);
        assert_eq!(arena.joint_count(), 1);
        assert_eq!(
            unsafe { (arena.joint_slot_ptr(0) as *const u64).read_unaligned() },
            kept,
            "a record that is still published is not rewritten"
        );
        for index in 1..3 {
            assert_eq!(
                unsafe { (arena.joint_slot_ptr(index) as *const u64).read_unaligned() },
                0,
                "record {index} should have been reclaimed to generation 0"
            );
        }
        assert_eq!(
            unsafe { (arena.joint_slot_ptr(3) as *const u64).read_unaligned() },
            0,
            "a record that was never filled stays empty"
        );

        // Explicit clearing is the same sentinel, and out of range stays a no-op.
        arena.flush_joint(1, 7, 1, 0, 0, 0, [0.0; 3], [0.0; 3], [0.0; 3], 1);
        assert!(unsafe { (arena.joint_slot_ptr(1) as *const u64).read_unaligned() } > 0);
        arena.clear_joint_slot(1);
        assert_eq!(
            unsafe { (arena.joint_slot_ptr(1) as *const u64).read_unaligned() },
            0
        );
        arena.clear_joint_slot(9);
    }

    /// The joint record answers the same question in the flags word it already
    /// had: bit2 is "differs from the previous published frame", computed the same
    /// way against the record's own bytes.
    ///
    /// The two bits the payload owns — enabled (bit0) and valid (bit1, added by
    /// the writer) — survive every flush untouched: the changed bit is a bit of its
    /// own, and the record keeps its 128 bytes with a zero reserved tail.
    #[test]
    fn the_joint_changed_bit_tracks_the_previous_published_payload() {
        assert_eq!(JOINT_SLOT_BYTES, 128);
        let arena = Arena::new(joints_spec(2), 0, 0, 0, 0).expect("arena creation failed");
        let slot = arena.joint_slot_ptr(0);
        let flags =
            |slot: *mut u8| unsafe { (slot.add(OFF_JOINT_FLAGS) as *const u32).read_unaligned() };
        let flush = |flags_word: u32, impulse: [f64; 3]| {
            arena.flush_joint(
                0,
                0xDEAD_BEEF_0000_0001,
                1,
                flags_word,
                0x11,
                0x22,
                [0.5, 0.0, 0.0],
                [-0.5, 0.0, 0.0],
                impulse,
                1,
            );
        };

        // First record: the slot was zeroed, the payload is not, so it differs.
        flush(JOINT_FLAG_ENABLED, [0.0; 3]);
        assert_eq!(generation(slot) % 2, 0, "a finished write is stable");
        assert_eq!(
            flags(slot) & JOINT_FLAG_CHANGED,
            JOINT_FLAG_CHANGED,
            "the first payload differs from the zeroed record it replaced"
        );
        assert_eq!(
            flags(slot) & JOINT_FLAG_ENABLED,
            JOINT_FLAG_ENABLED,
            "the payload's enabled bit survives"
        );
        assert_eq!(
            flags(slot) & JOINT_FLAG_VALID,
            JOINT_FLAG_VALID,
            "the writer marks a published record valid"
        );
        assert_eq!(
            flags(slot),
            JOINT_FLAG_ENABLED | JOINT_FLAG_VALID | JOINT_FLAG_CHANGED,
            "a record publishes exactly the three defined bits"
        );

        // Byte-for-byte the same payload: the changed bit clears and the other
        // two are untouched.
        flush(JOINT_FLAG_ENABLED, [0.0; 3]);
        assert_eq!(
            flags(slot) & JOINT_FLAG_CHANGED,
            0,
            "an identical payload must clear the joint's changed bit"
        );
        assert_eq!(
            flags(slot),
            JOINT_FLAG_ENABLED | JOINT_FLAG_VALID,
            "clearing the bit must not disturb enabled or valid"
        );

        // A solver impulse that moved is a payload change like any other.
        flush(JOINT_FLAG_ENABLED, [1.0, 0.0, 0.0]);
        assert_eq!(
            flags(slot),
            JOINT_FLAG_ENABLED | JOINT_FLAG_VALID | JOINT_FLAG_CHANGED,
            "a changed impulse sets the bit and leaves bits 0 and 1 alone"
        );

        // The flags word itself is not part of the compared payload, exactly like
        // the cold record: disabling the joint publishes the new flag word without
        // claiming the payload changed.
        flush(0, [1.0, 0.0, 0.0]);
        assert_eq!(
            flags(slot),
            JOINT_FLAG_VALID,
            "flipping only `enabled` is a flags-word change, not a payload change"
        );

        // The reserved tail is zero after all of it.
        for offset in (OFF_JOINT_RESERVED..JOINT_SLOT_BYTES).step_by(4) {
            assert_eq!(
                unsafe { (slot.add(offset) as *const u32).read_unaligned() },
                0,
                "reserved byte {offset} of the joint record is not zero"
            );
        }
    }

    /// `begin_frame` / `end_frame` heal a mis-sequenced pair instead of leaving
    /// the frame counter odd.
    ///
    /// The writer is `Arena::begin_frame` / `Arena::end_frame` in
    /// `mps-arena/src/lib.rs`, mirrored here because the frame counter is the
    /// same seqlock discipline the slots above use — odd while a frame is open,
    /// even once it is closed — and it is the word a host reads *before* those
    /// slots. The failure it guards against is a writer that opens a frame and
    /// then never closes it (a panic in a publish callback, an early return): a
    /// blindly incremented counter would stay odd forever, and every host reader
    /// would retry forever.
    #[test]
    fn the_frame_counter_heals_a_mis_sequenced_begin_end_pair() {
        let arena = Arena::new(spec(), 2, 0, 0, 0).expect("arena creation failed");

        // Two opens, one close: the close still lands on an even word, so the
        // host can read again. Every open leaves the word odd.
        arena.begin_frame();
        let first_open = arena.frame_generation();
        assert_eq!(first_open % 2, 1, "an open frame is odd");
        arena.begin_frame();
        let second_open = arena.frame_generation();
        assert_eq!(second_open % 2, 1, "a second open is still odd");
        assert!(
            second_open > first_open,
            "a second open still advances the marker"
        );
        arena.end_frame();
        let closed = arena.frame_generation();
        assert_eq!(closed % 2, 0, "one close always restores an even counter");

        // A second close must not open a frame of its own: it stays even and
        // unchanged, so a caller cannot lock the word odd by closing twice.
        arena.end_frame();
        assert_eq!(
            arena.frame_generation(),
            closed,
            "a second close changes nothing"
        );

        // From the healed counter, the documented pair still advances by two and
        // the reader loop still sees one whole frame.
        let before = arena.frame_generation();
        arena.begin_frame();
        assert_eq!(arena.frame_generation(), before + 1, "an open frame is odd");
        arena.end_frame();
        assert_eq!(
            arena.frame_generation(),
            before + 2,
            "one paired frame advances the counter by two"
        );
        assert_eq!(arena.frame_generation() % 2, 0);
    }

    // -----------------------------------------------------------------------
    // Minimum record widths: a stride that cannot hold its own record
    // -----------------------------------------------------------------------

    /// A declared stride one byte below its record's width is refused at creation
    /// time, for every region a writer addresses as `base + index * stride`.
    ///
    /// The refusal has to happen here instead of only in the writers' debug
    /// assertions: those are compiled out of a release build, and a short stride
    /// would then make one slot's whole-record write land in the next slot without
    /// any error. The widths come from the constants the writers use, so this test
    /// fails if a record grows and the fixture stride does not.
    #[test]
    fn a_stride_too_small_for_its_record_is_refused() {
        let base = spec();
        // The fixture is the shipped rigid-body geometry: every declared stride is
        // exactly the published record width.
        assert_eq!(base.body_slot_stride as usize, BODY_SLOT_BYTES);
        assert_eq!(base.body_cold_slot_stride as usize, BODY_COLD_SLOT_BYTES);
        assert_eq!(base.collider_slot_stride as usize, COLLIDER_SLOT_BYTES);
        assert_eq!(base.joint_slot_stride as usize, JOINT_SLOT_BYTES);
        assert_eq!(base.event_slot_stride as usize, EVENT_SLOT_BYTES);
        let command_slot_bytes = CMD_OFF_ARG0 + CMD_ARG_COUNT * CMD_ARG_STRIDE;
        assert_eq!(
            base.cmd_slot_stride as usize, command_slot_bytes,
            "one command slot is its header words plus every argument",
        );

        // The legal spec still creates an arena: the rejection is about the width,
        // not about the fixture.
        assert!(Arena::new(base, 2, 2, 2, 2).is_some());

        let mut body = base;
        body.body_slot_stride = BODY_SLOT_BYTES as u32 - 1;
        assert!(
            Arena::new(body, 2, 0, 0, 0).is_none(),
            "a body slot one byte short of its record cannot be created",
        );

        let mut cold = base;
        cold.body_cold_slot_stride = BODY_COLD_SLOT_BYTES as u32 - 1;
        assert!(
            Arena::new(cold, 2, 0, 0, 0).is_none(),
            "a cold record one byte short of its record cannot be created",
        );

        let mut collider = base;
        collider.collider_slot_stride = COLLIDER_SLOT_BYTES as u32 - 1;
        // The stride describes the flavour, not the call, so a zero collider
        // capacity does not launder it.
        assert!(
            Arena::new(collider, 0, 0, 0, 0).is_none(),
            "a collider slot one byte short of its record cannot be created",
        );

        let mut event = base;
        event.event_slot_stride = EVENT_SLOT_BYTES as u32 - 1;
        assert!(
            Arena::new(event, 0, 0, 0, 0).is_none(),
            "an event slot one byte short of its record cannot be created",
        );

        let mut joint = base;
        joint.joint_slot_stride = JOINT_SLOT_BYTES as u32 - 1;
        assert!(
            Arena::new(joint, 0, 0, 0, 0).is_none(),
            "a joint record one byte short of its record cannot be created",
        );

        let mut command = base;
        command.cmd_slot_stride = command_slot_bytes as u32 - 1;
        assert!(
            Arena::new(command, 0, 0, 0, 0).is_none(),
            "a command slot one byte short of its record cannot be created",
        );
    }

    /// A zero stride keeps its documented "this region is absent" meaning: zero is
    /// not a width that is too small, and refusing it would make the collider-less,
    /// event-less, joint-less and cold-less flavours unrepresentable.
    #[test]
    fn a_zero_stride_still_means_an_absent_region() {
        let mut spec = spec();
        spec.collider_slot_stride = 0;
        spec.event_slot_stride = 0;
        spec.joint_slot_stride = 0;
        spec.max_joints = 0;
        spec.body_cold_slot_stride = 0;
        let arena = Arena::new(spec, 2, 0, 0, 2).expect("an absent region is not a short one");
        assert_eq!(arena.header_u64(OFF_COLLIDER_SLOTS), 0);
        assert_eq!(arena.header_u64(OFF_EVENT_RING), 0);
        assert_eq!(arena.header_u64(OFF_JOINT_SLOTS), 0);
        assert_eq!(arena.header_u64(OFF_BODY_COLD_SLOTS), 0);
    }

    /// The planning path applies the same rule: a host must never be handed a
    /// segment plan for an arena [`Arena::new`] would refuse.
    #[test]
    fn the_segment_plan_refuses_a_stride_that_cannot_hold_its_record() {
        assert!(Arena::segment_plan_with(&spec(), 2, 0, 0, 0, 4096, 1024).is_some());

        let mut body = spec();
        body.body_slot_stride = BODY_SLOT_BYTES as u32 - 1;
        assert!(Arena::segment_plan_with(&body, 2, 0, 0, 0, 4096, 1024).is_none());

        let mut event = spec();
        event.event_slot_stride = EVENT_SLOT_BYTES as u32 - 1;
        assert!(Arena::segment_plan_with(&event, 0, 0, 2, 0, 4096, 1024).is_none());

        // `segment_plan` is the same rule with the spec's own mapping size.
        let mut collider = spec();
        collider.collider_slot_stride = COLLIDER_SLOT_BYTES as u32 - 1;
        assert!(Arena::segment_plan(&collider, 0, 0, 0, 0).is_none());
    }
}
