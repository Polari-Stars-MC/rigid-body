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
        FORCE_REPORT_SLOT_SIZE, FORCE_REPORT_SLOTS, JOINT_FLAG_ENABLED, JOINT_FLAG_VALID,
        JOINT_SLOT_BYTES, OFF_BODY_COUNT, OFF_BODY_HANDLE_MAP, OFF_COLLIDER_COUNT,
        OFF_COLLIDER_SLOTS, OFF_FORCE_LAW_COUNT, OFF_FORCE_REPORT, OFF_JOINT_ANCHOR1,
        OFF_JOINT_ANCHOR2, OFF_JOINT_BODY1, OFF_JOINT_BODY2, OFF_JOINT_COUNT, OFF_JOINT_DOF_COUNT,
        OFF_JOINT_FLAGS, OFF_JOINT_HANDLE, OFF_JOINT_IMPULSE, OFF_JOINT_KIND, OFF_JOINT_RESERVED,
        OFF_JOINT_SLOTS,
    };
    use mps_arena::{Arena, ArenaSpec};

    /// The wire parameters `mps-core` supplies today.
    fn spec() -> ArenaSpec {
        ArenaSpec {
            magic: 0x4D50535F4152454E,
            version: 4,
            header_size: 160,
            body_slot_stride: 96,
            collider_slot_stride: 80,
            cmd_slot_stride: 64,
            event_slot_stride: 64,
            max_bodies: 100_000_000,
            max_colliders: 100_000_000,
            max_events: 100_000_000,
            max_commands: 100_000_000,
            max_joints: 16_384,
            joint_slot_stride: 128,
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

        arena.flush_body(0, 1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 2, 1, 42);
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

        arena.flush_body(0, 9.0, 8.0, 7.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0);
        assert!(
            generation(slot) > after_first,
            "the generation advances on every write"
        );
        assert_eq!(generation(slot) % 2, 0);

        // An out-of-range index is ignored instead of writing past the array.
        arena.flush_body(7, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0);
    }

    /// Clearing a slot is what tells the host the body is gone (generation 0).
    #[test]
    fn clearing_a_slot_resets_its_generation() {
        let arena = Arena::new(spec(), 2, 0, 0, 0).expect("arena creation failed");
        arena.flush_body(1, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0);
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
        arena.flush_body(1, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0);
        arena.finish_body_flush(2);
        let reused = generation(arena.body_slot_ptr(1));
        assert!(reused > 0 && reused.is_multiple_of(2));
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 2);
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
}
