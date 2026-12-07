//! Mirror of `mps-arena/src/header.rs` — the header wire format.
//!
//! A header round trip (create an arena, then parse it the way a host does from
//! its offsets) is the guard that a wire-format change cannot land silently: the
//! offsets, the field meanings and the region order are all pinned here, and the
//! `mps-core` / `mps-cosmos` mirrors pin the numbers their published headers
//! promise.

#[cfg(test)]
mod tests {
    use mps_arena::header::{
        CMD_HOST_PROTOCOL_SHIFT, CMD_PROTOCOL_VERSION, FORCE_SUMMARY_SIZE, INTEGRATION_PARAMS_SIZE,
        OFF_BODY_COUNT, OFF_BODY_HANDLE_MAP, OFF_BODY_SLOT_STRIDE, OFF_CMD_REJECTED, OFF_CMD_RING,
        OFF_CMD_SLOT_STRIDE, OFF_CMD_WRITE, OFF_COLLIDER_SLOT_STRIDE, OFF_COLLIDER_SLOTS,
        OFF_EVENT_COUNT, OFF_EVENT_RING, OFF_EVENT_SLOT_STRIDE, OFF_FLAGS, OFF_FORCE_LAW_COUNT,
        OFF_FORCE_REPORT, OFF_FORCE_SUMMARY, OFF_INTEGRATION_PARAMS, OFF_MAGIC, OFF_MAX_BODIES,
        OFF_MAX_COLLIDERS, OFF_MAX_COMMANDS, OFF_MAX_EVENTS, OFF_VERSION,
    };
    use mps_arena::{Arena, ArenaSpec, LayoutSpec};

    /// The wire parameters `mps-core` supplies today.
    fn spec() -> ArenaSpec {
        ArenaSpec {
            magic: 0x4D50535F4152454E,
            version: 3,
            header_size: 128,
            body_slot_stride: 96,
            collider_slot_stride: 80,
            cmd_slot_stride: 64,
            event_slot_stride: 64,
            max_bodies: 100_000_000,
            max_colliders: 100_000_000,
            max_events: 100_000_000,
            max_commands: 100_000_000,
            segment_bytes: 1024 * 1024 * 1024,
            max_segments: 1024,
            max_total_bytes: 1024 * 1024 * 1024 * 1024,
            flag_segmented: 1,
        }
    }

    /// The field offsets are the published ones: a host reads these words by
    /// number, so a moved field is a silent misread on the other side.
    #[test]
    fn the_header_field_offsets_are_the_published_ones() {
        assert_eq!(OFF_MAGIC, 0);
        assert_eq!(OFF_VERSION, 8);
        assert_eq!(OFF_FLAGS, 12);
        assert_eq!(OFF_MAX_BODIES, 16);
        assert_eq!(OFF_MAX_COLLIDERS, 20);
        assert_eq!(OFF_MAX_EVENTS, 24);
        assert_eq!(OFF_MAX_COMMANDS, 28);
        assert_eq!(OFF_BODY_COUNT, 32);
        assert_eq!(OFF_COLLIDER_SLOT_STRIDE, 52);
        assert_eq!(OFF_EVENT_COUNT, 40);
        assert_eq!(OFF_CMD_WRITE, 44);
        assert_eq!(OFF_BODY_SLOT_STRIDE, 48);
        assert_eq!(OFF_CMD_SLOT_STRIDE, 56);
        assert_eq!(OFF_EVENT_SLOT_STRIDE, 60);
        assert_eq!(OFF_BODY_HANDLE_MAP, 64);
        assert_eq!(OFF_FORCE_REPORT, 72);
        assert_eq!(OFF_INTEGRATION_PARAMS, 80);
        assert_eq!(OFF_FORCE_SUMMARY, 88);
        assert_eq!(OFF_CMD_RING, 96);
        assert_eq!(OFF_EVENT_RING, 104);
        assert_eq!(OFF_COLLIDER_SLOTS, 112);
        assert_eq!(OFF_FORCE_LAW_COUNT, 120);
        assert_eq!(OFF_CMD_REJECTED, 124);
        assert_eq!(spec().header_size as usize, 128);
        assert_eq!(CMD_PROTOCOL_VERSION, 3);
        assert_eq!(CMD_HOST_PROTOCOL_SHIFT, 16);
        assert_eq!(INTEGRATION_PARAMS_SIZE, 40);
        assert_eq!(FORCE_SUMMARY_SIZE, 64);
    }

    /// Write then parse: every static field of a freshly created arena matches
    /// the spec and the layout it was created from.
    #[test]
    fn a_header_round_trip_matches_the_spec_and_the_layout() {
        let (max_bodies, max_colliders, max_events, max_commands) = (16u32, 8u32, 64u32, 128u32);
        let arena = Arena::new(spec(), max_bodies, max_colliders, max_events, max_commands)
            .expect("arena creation failed");
        let layout = LayoutSpec::new(spec(), max_bodies, max_colliders, max_events, max_commands);

        assert_eq!(arena.header_u64(OFF_MAGIC), spec().magic);
        assert_eq!(arena.header_u32(OFF_VERSION), spec().version);
        assert_eq!(arena.header_u32(OFF_FLAGS), 0, "no host has written yet");
        assert_eq!(arena.header_u32(OFF_MAX_BODIES), max_bodies);
        assert_eq!(arena.header_u32(OFF_MAX_COLLIDERS), max_colliders);
        assert_eq!(arena.header_u32(OFF_MAX_EVENTS), max_events);
        assert_eq!(arena.header_u32(OFF_MAX_COMMANDS), max_commands);
        assert_eq!(
            arena.header_u32(OFF_BODY_SLOT_STRIDE),
            spec().body_slot_stride
        );
        assert_eq!(
            arena.header_u32(OFF_COLLIDER_SLOT_STRIDE),
            spec().collider_slot_stride
        );
        assert_eq!(
            arena.header_u32(OFF_CMD_SLOT_STRIDE),
            spec().cmd_slot_stride
        );
        assert_eq!(
            arena.header_u32(OFF_EVENT_SLOT_STRIDE),
            spec().event_slot_stride
        );
        assert_eq!(arena.header_u32(OFF_BODY_COUNT), 0);
        assert_eq!(arena.header_u32(OFF_EVENT_COUNT), 0);
        assert_eq!(arena.header_u32(OFF_CMD_WRITE), 0);
        assert_eq!(arena.header_u32(OFF_FORCE_LAW_COUNT), 0);
        assert_eq!(arena.header_u32(OFF_CMD_REJECTED), 0);

        // The region offsets a host reads instead of recomputing the layout.
        assert_eq!(
            arena.header_u64(OFF_BODY_HANDLE_MAP) as usize,
            layout.body_handle_map_offset
        );
        assert_eq!(
            arena.header_u64(OFF_FORCE_REPORT) as usize,
            layout.force_report_offset
        );
        assert_eq!(
            arena.header_u64(OFF_INTEGRATION_PARAMS) as usize,
            layout.integration_params_offset
        );
        assert_eq!(
            arena.header_u64(OFF_FORCE_SUMMARY) as usize,
            layout.force_summary_offset
        );
        assert_eq!(
            arena.header_u64(OFF_CMD_RING) as usize,
            layout.cmd_ring_offset
        );
        assert_eq!(
            arena.header_u64(OFF_EVENT_RING) as usize,
            layout.event_ring_offset
        );
        assert_eq!(
            arena.header_u64(OFF_COLLIDER_SLOTS) as usize,
            layout.collider_slots_offset
        );

        // The documented region order, and the total size the host maps.
        assert_eq!(layout.body_slots_offset, spec().header_size as usize);
        assert!(layout.body_slots_offset < layout.collider_slots_offset);
        assert!(layout.collider_slots_offset < layout.body_handle_map_offset);
        assert!(layout.body_handle_map_offset < layout.force_report_offset);
        assert!(layout.force_report_offset < layout.integration_params_offset);
        assert_eq!(
            layout.integration_params_offset + INTEGRATION_PARAMS_SIZE,
            layout.force_summary_offset
        );
        assert_eq!(
            layout.force_summary_offset + FORCE_SUMMARY_SIZE,
            layout.cmd_ring_offset
        );
        assert!(layout.cmd_ring_offset < layout.event_ring_offset);
        assert_eq!(
            layout.event_ring_offset + max_events as usize * spec().event_slot_stride as usize,
            arena.size()
        );
        assert!(!arena.as_ptr().is_null());
        assert_eq!(arena.address(), arena.as_ptr() as u64);
    }

    /// Flags: the arena's own bits are set and cleared without touching the
    /// host's protocol declaration in the high half.
    #[test]
    fn the_flag_word_round_trips_through_both_halves() {
        let arena = Arena::new(spec(), 1, 0, 0, 0).expect("arena creation failed");
        arena.set_flags(spec().flag_segmented);
        assert_eq!(arena.header_u32(OFF_FLAGS), spec().flag_segmented);

        arena.declare_protocol(CMD_PROTOCOL_VERSION);
        assert_eq!(arena.flags(), spec().flag_segmented | (3 << 16));

        arena.clear_flags(spec().flag_segmented);
        assert_eq!(arena.flags(), 3 << 16, "the host declaration survives");
        assert_eq!(arena.host_protocol(), 3);
    }

    /// The integration-params and force-summary regions are written in place:
    /// the header's offset fields and the body slots must stay untouched.
    #[test]
    fn the_fixed_regions_are_written_in_place() {
        let arena = Arena::new(spec(), 8, 8, 8, 8).expect("arena creation failed");
        let handle_map_before = arena.header_u64(OFF_BODY_HANDLE_MAP);
        let force_report_before = arena.header_u64(OFF_FORCE_REPORT);
        arena.flush_body(0, 1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 0, 0, 42);
        let generation_before = unsafe { (arena.body_slot_ptr(0) as *const u64).read_unaligned() };

        arena.write_integration_params(1.0 / 60.0, 4, 2, [0.0, -9.81, 0.0]);
        arena.write_force_summary(123.5, [10.0, 20.0, 30.0], [-1.0, -2.0, -3.0], 7, 9);

        assert_eq!(arena.header_u64(OFF_BODY_HANDLE_MAP), handle_map_before);
        assert_eq!(arena.header_u64(OFF_FORCE_REPORT), force_report_before);
        let generation_after = unsafe { (arena.body_slot_ptr(0) as *const u64).read_unaligned() };
        assert_eq!(generation_after, generation_before);

        let integration = arena.header_u64(OFF_INTEGRATION_PARAMS) as usize;
        let summary = arena.header_u64(OFF_FORCE_SUMMARY) as usize;
        unsafe {
            let base = arena.as_ptr().add(integration);
            assert!(((base as *const f64).read_unaligned() - 1.0 / 60.0).abs() < 1e-12);
            assert_eq!((base.add(8) as *const u32).read_unaligned(), 4);
            assert_eq!((base.add(12) as *const u32).read_unaligned(), 2);
            assert_eq!((base.add(16) as *const f64).read_unaligned(), 0.0);
            assert!(((base.add(24) as *const f64).read_unaligned() + 9.81).abs() < 1e-12);

            let base = arena.as_ptr().add(summary);
            assert!(((base as *const f64).read_unaligned() - 123.5).abs() < 1e-12);
            assert!(((base.add(8) as *const f64).read_unaligned() - 10.0).abs() < 1e-12);
            assert!(((base.add(40) as *const f64).read_unaligned() + 2.0).abs() < 1e-12);
            assert_eq!((base.add(56) as *const u32).read_unaligned(), 7);
            assert_eq!((base.add(60) as *const u32).read_unaligned(), 9);
        }
    }

    /// A capacity above the spec's cap, or a total above the byte cap, is
    /// refused before anything is allocated.
    #[test]
    fn capacities_are_checked_against_the_spec() {
        assert!(Arena::new(spec(), spec().max_bodies + 1, 0, 0, 0).is_none());
        assert!(Arena::new(spec(), 0, spec().max_colliders + 1, 0, 0).is_none());
        assert!(Arena::new(spec(), 0, 0, spec().max_events + 1, 0).is_none());
        assert!(Arena::new(spec(), 0, 0, 0, spec().max_commands + 1).is_none());
        assert!(Arena::new(spec(), u32::MAX, u32::MAX, u32::MAX, u32::MAX).is_none());

        let mut tiny = spec();
        tiny.max_total_bytes = 4096;
        assert!(
            Arena::new(tiny, 4096, 0, 0, 0).is_none(),
            "the total-size cap must be enforced per arena, not per segment"
        );
    }
}
