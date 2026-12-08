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
        CMD_HOST_PROTOCOL_SHIFT, CMD_PROTOCOL_VERSION, FORCE_SUMMARY_SIZE, FRAME_HEADER_BYTES,
        INTEGRATION_PARAMS_SIZE, JOINT_SLOT_BYTES, OFF_BODY_COLD_SLOT_STRIDE, OFF_BODY_COLD_SLOTS,
        OFF_BODY_COUNT, OFF_BODY_HANDLE_MAP, OFF_BODY_SLOT_STRIDE, OFF_BODY_SLOTS,
        OFF_CMD_REJECTED, OFF_CMD_RING, OFF_CMD_SLOT_STRIDE, OFF_CMD_WRITE,
        OFF_COLLIDER_SLOT_STRIDE, OFF_COLLIDER_SLOTS, OFF_EVENT_COUNT, OFF_EVENT_RING,
        OFF_EVENT_SLOT_STRIDE, OFF_FLAGS, OFF_FORCE_LAW_COUNT, OFF_FORCE_REPORT, OFF_FORCE_SUMMARY,
        OFF_FRAME_GENERATION, OFF_INTEGRATION_PARAMS, OFF_JOINT_COUNT, OFF_JOINT_SLOT_STRIDE,
        OFF_JOINT_SLOTS, OFF_MAGIC, OFF_MAX_BODIES, OFF_MAX_COLLIDERS, OFF_MAX_COMMANDS,
        OFF_MAX_EVENTS, OFF_VERSION, REGION_HEADER_BYTES,
    };
    use mps_arena::{Arena, ArenaSpec, LayoutSpec};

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
        // The frame-bearing words, and the two header widths they define.
        assert_eq!(REGION_HEADER_BYTES, 128);
        assert_eq!(OFF_FRAME_GENERATION, 128);
        assert_eq!(OFF_JOINT_COUNT, 136);
        assert_eq!(OFF_JOINT_SLOT_STRIDE, 140);
        assert_eq!(OFF_JOINT_SLOTS, 144);
        assert_eq!(OFF_BODY_SLOTS, 152);
        // v5 appended two more words: the body cold region's base and its stride.
        assert_eq!(OFF_BODY_COLD_SLOTS, 160);
        assert_eq!(OFF_BODY_COLD_SLOT_STRIDE, 168);
        assert_eq!(FRAME_HEADER_BYTES, 176);
        assert_eq!(JOINT_SLOT_BYTES, 128);
        assert_eq!(spec().header_size as usize, 176);
        assert_eq!(spec().version, 7);
        assert_eq!(spec().collider_slot_stride, 96);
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
        assert_eq!(
            arena.header_u64(OFF_JOINT_SLOTS) as usize,
            layout.joint_slots_offset
        );
        assert_eq!(
            arena.header_u64(OFF_BODY_COLD_SLOTS) as usize,
            layout.body_cold_slots_offset
        );
        assert_eq!(
            arena.header_u32(OFF_BODY_COLD_SLOT_STRIDE),
            spec().body_cold_slot_stride
        );

        // The documented region order, and the total size the host maps.
        assert_eq!(layout.body_slots_offset, spec().header_size as usize);
        assert!(layout.body_slots_offset < layout.collider_slots_offset);
        assert!(layout.collider_slots_offset < layout.body_handle_map_offset);
        // v7: the collider record is 96 bytes (the flags word and its reserved
        // tail were appended), so the region is `max_colliders * 96` and it still
        // sits between the body slots and the handle map.
        assert_eq!(
            layout.collider_slots_size,
            max_colliders as usize * 96,
            "the core-shaped spec publishes a 96-byte collider slot",
        );
        assert_eq!(arena.header_u32(OFF_COLLIDER_SLOT_STRIDE), 96);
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
            layout.joint_slots_offset,
            "the joint region is laid out after the event ring"
        );
        assert_eq!(
            layout.joint_slots_offset + spec().max_joints as usize * JOINT_SLOT_BYTES,
            layout.body_cold_slots_offset,
            "the body cold region follows the joint region: it is last"
        );
        assert_eq!(
            layout.body_cold_slots_offset
                + max_bodies as usize * spec().body_cold_slot_stride as usize,
            arena.size()
        );
        assert!(!arena.as_ptr().is_null());
        assert_eq!(arena.address(), arena.as_ptr() as u64);
    }

    /// The three force-law regions are published as absent when the **flavour**
    /// has no collider side, even if the spec still names a collider capacity:
    /// `has_force_regions()` reads the explicit `collider_side` field instead of
    /// deriving the answer from `max_colliders` / `collider_slot_stride`.
    ///
    /// The mirror case is the one `mps-core` actually ships: the flavour has the
    /// side, the creation call asked for zero colliders, and the three regions are
    /// still reserved (offset non-zero), because a capacity is not a flavour
    /// property.
    #[test]
    fn the_force_region_words_follow_the_explicit_collider_side() {
        // No collider side, non-zero collider capacity: all three words read 0.
        let mut no_side = spec();
        no_side.collider_side = false;
        assert_ne!(no_side.max_colliders, 0);
        assert!(!no_side.has_force_regions());
        let arena = Arena::new(no_side, 1, 1, 1, 1).expect("arena creation failed");
        assert_eq!(arena.header_u64(OFF_FORCE_REPORT), 0);
        assert_eq!(arena.header_u64(OFF_INTEGRATION_PARAMS), 0);
        assert_eq!(arena.header_u64(OFF_FORCE_SUMMARY), 0);
        assert!(
            arena.header_u64(OFF_COLLIDER_SLOTS) > 0,
            "the collider slot region is a capacity question and still exists",
        );

        // Collider side, zero creation capacity: the three words stay non-zero.
        let side_without_colliders = spec();
        assert!(side_without_colliders.collider_side);
        let arena = Arena::new(side_without_colliders, 1, 0, 1, 1).expect("arena creation failed");
        assert_eq!(arena.header_u64(OFF_COLLIDER_SLOTS), 0, "no collider bytes");
        assert!(arena.header_u64(OFF_FORCE_REPORT) > 0);
        assert!(arena.header_u64(OFF_INTEGRATION_PARAMS) > 0);
        assert!(arena.header_u64(OFF_FORCE_SUMMARY) > 0);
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
        arena.flush_body(
            0, 1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 0, 0, 42, 0.0, 0.0, 0.0, 1.0,
        );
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

    // -----------------------------------------------------------------------
    // Frame-bearing header: one counter for the whole slot set
    // -----------------------------------------------------------------------

    /// A spec with the 128-byte regional header: no frame counter, no joint
    /// region. This is the shape `mps-cosmos` publishes.
    fn regional_only_spec() -> ArenaSpec {
        let mut spec = spec();
        spec.header_size = REGION_HEADER_BYTES as u32;
        spec.max_joints = 0;
        spec.joint_slot_stride = 0;
        spec
    }

    /// The frame words exist only when the header is wide enough to hold them:
    /// with a 128-byte header the bytes at offset 128 are body slot 0, and none
    /// of the frame/joint/cold accessors may touch them.
    #[test]
    fn the_frame_words_exist_only_past_the_regional_header() {
        assert_eq!(FRAME_HEADER_BYTES, REGION_HEADER_BYTES + 48);
        const { assert!(OFF_BODY_COLD_SLOT_STRIDE + 4 <= FRAME_HEADER_BYTES) };
        assert!(!regional_only_spec().has_frame_generation());
        assert!(!regional_only_spec().has_joints());
        assert!(!regional_only_spec().has_body_cold());
        assert!(spec().has_frame_generation());
        assert!(spec().has_joints());
        assert!(spec().has_body_cold());

        let regional = Arena::new(regional_only_spec(), 4, 0, 0, 0).expect("arena creation failed");
        regional.flush_body(
            0, 1.0, 2.0, 3.0, 5.0, 6.0, 7.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        let slot_generation = unsafe { (regional.body_slot_ptr(0) as *const u64).read_unaligned() };

        // The frame protocol, the joint words and the two cold words are inert
        // there: storing them would overwrite body slot 0's words.
        regional.begin_frame();
        regional.end_frame();
        regional.set_joint_count(7);
        assert_eq!(regional.frame_generation(), 0);
        assert_eq!(regional.joint_count(), 0);
        assert_eq!(regional.joint_slot_stride(), 0);
        assert_eq!(regional.joint_slots(), 0);
        assert_eq!(regional.body_cold_slots(), 0);
        assert_eq!(regional.body_cold_slot_stride(), 0);
        assert_eq!(
            unsafe { (regional.body_slot_ptr(0) as *const u64).read_unaligned() },
            slot_generation,
            "a 128-byte-header arena must never have offset 128 written"
        );
        // Offset 160 there is body slot 0's `vel_x`, not a cold-region base: a
        // host that read it as one would address the middle of a slot.
        assert_eq!(
            unsafe { (regional.as_ptr().add(OFF_BODY_COLD_SLOTS) as *const u64).read_unaligned() },
            5.0f64.to_bits(),
            "the cold word does not exist in a 128-byte header"
        );

        // The wide header has all of it, and publishes both appended regions.
        let wide = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        assert_eq!(wide.frame_generation(), 0);
        assert_eq!(wide.joint_count(), 0);
        assert_eq!(wide.joint_slot_stride(), JOINT_SLOT_BYTES as u32);
        assert!(wide.joint_slots() > 0);
        assert!(wide.body_cold_slots() > 0);
        assert_eq!(wide.body_cold_slot_stride(), 64);
    }

    /// The body cold words are exactly the v5 addition: they exist only in a
    /// header wide enough to carry them, and only a spec that asks for the region
    /// publishes a non-zero base — the stride is the flavour's even when the body
    /// capacity is 0.
    #[test]
    fn the_body_cold_words_exist_only_on_a_frame_bearing_header() {
        assert_eq!(OFF_BODY_COLD_SLOTS, 160);
        assert_eq!(OFF_BODY_COLD_SLOT_STRIDE, 168);
        assert_eq!(OFF_BODY_SLOTS + 8, OFF_BODY_COLD_SLOTS);
        assert_eq!(OFF_BODY_COLD_SLOTS + 8, OFF_BODY_COLD_SLOT_STRIDE);

        // A core-shaped spec: the hot slot is 144 bytes and the cold record 64.
        let wide = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        let layout = LayoutSpec::new(spec(), 4, 0, 0, 0);
        assert_eq!(
            wide.header_u32(OFF_BODY_SLOT_STRIDE),
            144,
            "the core-shaped spec publishes a 144-byte hot stride"
        );
        assert_eq!(wide.header_u32(OFF_BODY_COLD_SLOT_STRIDE), 64);
        assert_eq!(
            wide.header_u64(OFF_BODY_COLD_SLOTS) as usize,
            layout.body_cold_slots_offset,
            "the published cold base is the one the layout computed"
        );
        assert_eq!(
            wide.header_u64(OFF_BODY_COLD_SLOTS) as usize,
            layout.joint_slots_offset + layout.joint_slots_size,
            "the cold region follows the joint region"
        );

        // The same flavour with no body capacity reserves nothing and publishes
        // offset 0, while still naming the record width.
        let empty = Arena::new(spec(), 0, 0, 0, 0).expect("arena creation failed");
        assert_eq!(empty.header_u64(OFF_BODY_COLD_SLOTS), 0);
        assert_eq!(empty.body_cold_slots(), 0);
        assert_eq!(empty.header_u32(OFF_BODY_COLD_SLOT_STRIDE), 64);
        assert_eq!(
            empty.header_u64(OFF_BODY_SLOTS),
            spec().header_size as u64,
            "the hot base is still published: the body-slot region always exists"
        );
    }

    /// The body-slot base is a published field, not something a host derives.
    ///
    /// Deriving it is exactly how the 128 -> 160 header growth became a
    /// silent-corruption hazard: the slots moved and nothing failed. So the field
    /// has to exist where the header can hold it and name the byte right after
    /// the header record, and it has to be **inert** where it cannot: a
    /// 128-byte-header arena keeps body slot 0 at offset 128, so the word at
    /// offset 152 there belongs to that slot (`pos_z`) and is neither a base nor
    /// writable by anything header-shaped.
    #[test]
    fn the_body_slot_base_is_published_only_by_a_frame_bearing_header() {
        assert_eq!(OFF_BODY_SLOTS, 152);
        assert_eq!(OFF_BODY_SLOTS + 8, OFF_BODY_COLD_SLOTS);

        // A frame-bearing (core-shaped) header publishes the base, and the base
        // is the header size: the first body slot starts right after the record.
        let wide = Arena::new(spec(), 4, 0, 0, 0).expect("arena creation failed");
        assert!(wide.has_frame_header());
        assert_eq!(
            wide.body_slots(),
            spec().header_size as u64,
            "a frame-bearing header publishes the body-slot base",
        );
        assert_eq!(wide.header_u64(OFF_BODY_SLOTS), spec().header_size as u64);

        // A legacy 128-byte header has no such field: the accessor is inert ...
        let legacy = Arena::new(regional_only_spec(), 4, 0, 0, 0).expect("arena creation failed");
        assert!(!legacy.has_frame_header());
        legacy.flush_body(
            0, 1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        assert_eq!(
            legacy.body_slots(),
            0,
            "a legacy header publishes no body-slot base (0 = absent)",
        );
        // ... and the bytes at that offset are body slot 0's `pos_z`, untouched by
        // the header: reading them as a body-slot field is what a host does, and
        // reading them as a base is what it must not do.
        assert_eq!(
            unsafe { (legacy.as_ptr().add(OFF_BODY_SLOTS) as *const u64).read_unaligned() },
            3.0_f64.to_bits(),
            "offset 152 of a 128-byte-header arena is body slot 0's pos_z",
        );
    }

    /// The counter is even (and non-zero) after a frame closes, odd while one is
    /// open, and strictly increasing across frames.
    #[test]
    fn the_frame_generation_is_even_when_idle_and_odd_while_open() {
        let arena = Arena::new(spec(), 2, 0, 0, 0).expect("arena creation failed");
        assert_eq!(
            arena.frame_generation() % 2,
            0,
            "a fresh arena has no frame open"
        );

        for round in 1..=3u64 {
            let before = arena.frame_generation();
            arena.begin_frame();
            let open = arena.frame_generation();
            assert_eq!(open % 2, 1, "an open frame is odd");
            assert!(open > before, "opening a frame advances the counter");
            arena.flush_body(
                0,
                round as f64,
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
            arena.end_frame();
            let closed = arena.frame_generation();
            assert_eq!(closed % 2, 0, "a closed frame is even");
            assert_eq!(closed, before + 2, "one frame advances the counter by two");
            assert!(closed > before, "the counter strictly increases");
        }
        assert_eq!(arena.frame_generation(), 6);
    }

    /// The documented reader loop cannot observe a torn frame: read an even
    /// counter, read the slots, read the same value again — and a frame that was
    /// opened in between is caught instead of being mixed in.
    #[test]
    fn a_reader_following_the_documented_loop_cannot_observe_a_torn_frame() {
        let arena = Arena::new(spec(), 2, 0, 0, 0).expect("arena creation failed");

        // Exactly one whole frame is published per `begin/end` pair, and the
        // recorded generation is the even one the reader would have taken.
        arena.begin_frame();
        arena.flush_body(
            0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        arena.flush_body(
            1, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        arena.end_frame();

        // A reader that starts and ends outside a frame sees one consistent pair.
        let before = arena.frame_generation();
        assert_eq!(before % 2, 0);
        let pos0 = unsafe {
            ((arena.body_slot_ptr(0) as *const u8).add(8) as *const f64).read_unaligned()
        };
        let pos1 = unsafe {
            ((arena.body_slot_ptr(1) as *const u8).add(8) as *const f64).read_unaligned()
        };
        let after = arena.frame_generation();
        assert_eq!(after, before, "the frame closed between the two reads");
        assert!((pos0 - 1.0).abs() < 1e-12 && (pos1 - 2.0).abs() < 1e-12);

        // A reader that spans the next frame sees a *different* generation, so
        // the loop retries instead of returning a mixture of two steps.
        let before = arena.frame_generation();
        arena.begin_frame();
        arena.flush_body(
            0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        let while_open = arena.frame_generation();
        arena.flush_body(
            1, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        arena.end_frame();
        let after = arena.frame_generation();
        assert_ne!(after, while_open, "an open frame is never a valid snapshot");
        assert_ne!(after, before, "the retry criterion fires on a stale read");
        assert_eq!(after % 2, 0);
    }
}
