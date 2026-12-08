//! Mirror of `mps-arena/src/segments.rs` — the segmented (multi-mapping) layout.
//!
//! A host maps each segment on its own, so the arithmetic here is what a host
//! resolves an offset with: which segment holds byte `x`, where inside that
//! segment it starts, and which body slots the segment carries. The tests pin
//! the plan (contiguous, never bigger than the segment size, cut only on
//! access-unit boundaries) and the resolver that turns a logical offset into
//! `(segment, local offset)` across a segment boundary.

#[cfg(test)]
mod tests {
    use mps_arena::header::{
        FORCE_REPORT_SLOT_SIZE, FORCE_REPORT_SLOTS, FORCE_SUMMARY_SIZE, INTEGRATION_PARAMS_SIZE,
        OFF_BODY_COLD_SLOT_STRIDE, OFF_BODY_COLD_SLOTS, OFF_CMD_RING, OFF_CMD_SLOT_STRIDE,
        OFF_COLLIDER_SLOTS, OFF_EVENT_RING, OFF_FLAGS, OFF_FORCE_REPORT, OFF_FORCE_SUMMARY,
        OFF_INTEGRATION_PARAMS, OFF_JOINT_SLOTS,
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

    /// The same parameters, but with 4 KiB segments so a test can actually
    /// build a multi-mapping arena.
    fn small_segments() -> ArenaSpec {
        let mut spec = spec();
        spec.segment_bytes = 4096;
        spec
    }

    /// A payload that has **none** of the optional regions: no collider slots, no
    /// event ring and — because the three fixed force-law regions follow the
    /// collider side — no force report, integration params or force summary.
    /// This is the shape `mps-cosmos` publishes.
    ///
    /// The joint region is switched off the same way (`max_joints` and
    /// `joint_slot_stride` both 0), which is what a 128-byte-header flavour is
    /// limited to anyway, and so is the body cold region (stride 0).
    fn minimal_spec() -> ArenaSpec {
        let mut spec = spec();
        spec.max_colliders = 0;
        spec.collider_slot_stride = 0;
        // "This flavour has no collider side" is now an explicit field, so the
        // collider-less shape has to say so instead of letting the capacity
        // imply it.
        spec.collider_side = false;
        spec.max_events = 0;
        spec.event_slot_stride = 0;
        spec.max_joints = 0;
        spec.joint_slot_stride = 0;
        spec.body_cold_slot_stride = 0;
        spec
    }

    /// Every descriptor is contiguous, no bigger than the segment size, and the
    /// cuts fall on the stride of the region they land in.
    #[test]
    fn the_segment_plan_is_contiguous_and_stride_aligned() {
        let segment_bytes = 4096u64;
        let plan = Arena::segment_plan_with(&spec(), 64, 16, 32, 64, segment_bytes, 1024)
            .expect("plan rejected");
        assert!(plan.len() > 1, "this configuration has to span segments");

        let layout = LayoutSpec::new(spec(), 64, 16, 32, 64);
        let mut expected_start = 0u64;
        let mut total = 0u64;
        for descriptor in &plan {
            assert_eq!(
                descriptor.logical_start, expected_start,
                "segments must be contiguous"
            );
            assert!(descriptor.size > 0);
            assert!(
                descriptor.size <= segment_bytes,
                "a segment may never exceed one host mapping"
            );
            expected_start += descriptor.size;
            total += descriptor.size;
        }
        assert_eq!(
            total as usize, layout.total,
            "the plan covers the whole layout"
        );

        // Only the body-slot and handle-map regions carry per-body units.
        let mut bodies = 0u32;
        let mut handles = 0u32;
        for descriptor in &plan {
            if descriptor.body_capacity != 0 {
                assert_eq!(descriptor.body_base, bodies);
                bodies += descriptor.body_capacity;
            }
            if descriptor.handle_capacity != 0 {
                assert_eq!(descriptor.handle_base, handles);
                handles += descriptor.handle_capacity;
            }
        }
        assert_eq!(bodies, 64, "every body slot belongs to exactly one segment");
        assert_eq!(handles, 64);
    }

    /// A plan that would need more segments than allowed is refused instead of
    /// silently truncated.
    #[test]
    fn the_plan_refuses_too_many_segments() {
        assert!(Arena::segment_plan_with(&spec(), 64, 16, 32, 64, 4096, 1).is_none());
        assert!(Arena::segment_plan_with(&spec(), 64, 16, 32, 64, 4096, 0).is_none());
        assert!(
            Arena::segment_plan_with(&spec(), 64, 16, 32, 64, 1024, 1024).is_none(),
            "a segment smaller than one access unit cannot be planned"
        );
        // And the shipped configuration fits in one segment.
        assert_eq!(
            Arena::segment_plan(&spec(), 64, 16, 32, 64)
                .expect("plan rejected")
                .len(),
            1
        );
    }

    /// The resolver a host uses to map a logical offset onto one of its
    /// mappings: the first byte of a segment resolves to that segment with a
    /// local offset of zero, the byte before a boundary still belongs to the
    /// previous segment, and an offset at the end of the arena resolves to
    /// nothing.
    #[test]
    fn a_logical_offset_resolves_to_the_right_segment() {
        let arena = Arena::new(small_segments(), 64, 0, 32, 32).expect("arena creation failed");
        assert!(
            arena.segment_count() > 1,
            "4 KiB segments have to split this arena"
        );
        assert_eq!(
            arena.header_u32(OFF_FLAGS) & spec().flag_segmented,
            spec().flag_segmented,
            "a segmented arena must say so in the header"
        );

        let descriptors = arena.segment_descriptors();
        for (index, descriptor) in descriptors.iter().enumerate() {
            let start = descriptor.logical_start as usize;
            assert_eq!(
                arena.segment_for_offset(start),
                Some((index as u32, 0)),
                "the start of segment {index} must resolve to that segment"
            );
            if start > 0 {
                assert_eq!(
                    arena.segment_for_offset(start - 1),
                    Some((index as u32 - 1, descriptors[index - 1].size as usize - 1)),
                    "the byte before a boundary belongs to the previous segment"
                );
            }
            let end = start + descriptor.size as usize - 1;
            assert_eq!(
                arena.segment_for_offset(end),
                Some((index as u32, descriptor.size as usize - 1))
            );
        }
        assert_eq!(arena.segment_for_offset(arena.size()), None);
    }

    /// Accesses are transparent across a cut: the header, a body slot and the
    /// command ring keep working when they live in different allocations.
    #[test]
    fn addressing_works_across_segment_boundaries() {
        let arena = Arena::new(small_segments(), 64, 0, 32, 32).expect("arena creation failed");
        let descriptors = arena.segment_descriptors();
        assert!(descriptors.len() >= 2);
        // The command ring is the last region, so it sits in a later segment
        // than the header — the two must still be reachable through one arena.
        let ring = arena.header_u64(OFF_CMD_RING) as usize;
        let (ring_segment, _) = arena
            .segment_for_offset(ring)
            .expect("ring offset resolves");
        assert!(
            ring_segment > 0,
            "the ring must live past the first segment"
        );

        let slot = arena.header_u32(OFF_CMD_SLOT_STRIDE) as usize;
        for index in 0..8u32 {
            let offset = ring + index as usize * slot;
            let (segment, local) = arena
                .segment_for_offset(offset)
                .expect("a command slot offset always resolves");
            assert_eq!(
                arena.segment_logical_start(segment) as usize + local,
                offset,
                "segment start plus local offset must give the logical offset back"
            );
            assert!(
                local < arena.segment_size(segment) as usize,
                "a local offset always falls inside its own segment"
            );
            assert_ne!(
                arena.segment_address(segment),
                0,
                "every segment a host is told about has an address"
            );
        }

        // A body slot write lands in whichever segment holds it, and the words
        // a host reads back are the ones the protocol documents.
        arena.flush_body(
            63, 4.0, 5.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0.0, 0.0, 0.0, 1.0,
        );
        unsafe {
            let written = (arena.body_slot_ptr(63) as *const u64).read_unaligned();
            assert!(written > 0 && written.is_multiple_of(2));
        }
        arena.set_flags(spec().flag_segmented);
        assert_eq!(arena.flags() & 1, 1);
    }

    /// A single-mapping arena reports one segment and `address()` + `size()`
    /// describe the whole thing, which is what every pre-segmentation host
    /// assumes.
    #[test]
    fn a_single_segment_arena_reports_one_mapping() {
        let arena = Arena::new(spec(), 8, 8, 8, 8).expect("arena creation failed");
        assert_eq!(arena.segment_count(), 1);
        assert_eq!(arena.segment_logical_start(0), 0);
        assert_eq!(arena.segment_size(0) as usize, arena.size());
        assert_eq!(arena.segment_address(0), arena.address());
        assert_eq!(arena.segment_body_base(0), 0);
        assert_eq!(arena.segment_body_capacity(0), 8);
        assert_eq!(arena.segment_handle_base(0), 0);
        assert_eq!(arena.segment_handle_capacity(0), 8);
        assert_eq!(
            arena.header_u32(OFF_FLAGS) & spec().flag_segmented,
            0,
            "one mapping must not raise the segmented flag"
        );

        // Out-of-range segment indices answer "nothing" rather than panicking.
        assert_eq!(arena.segment_address(1), 0);
        assert_eq!(arena.segment_size(1), 0);
        assert_eq!(arena.segment_logical_start(1), 0);
        assert_eq!(arena.segment_body_base(1), u32::MAX);
        assert_eq!(arena.segment_body_capacity(1), 0);
        assert_eq!(arena.segment_handle_base(1), u32::MAX);
        assert_eq!(arena.segment_handle_capacity(1), 0);
    }

    // -----------------------------------------------------------------------
    // Optional regions: a region with capacity 0 (and stride 0) does not exist
    // -----------------------------------------------------------------------

    /// "None" is expressed by capacity 0, not by a fake stride: a region the
    /// arena does not have occupies **no bytes**, publishes **offset 0** in the
    /// header, and nothing in the layout reserves space for it.
    #[test]
    fn a_zero_capacity_region_occupies_no_bytes_and_reports_offset_zero() {
        let body_slots = 8 * spec().body_slot_stride as usize;
        let handle_map = 8 * 8;
        let ring = 8 * spec().cmd_slot_stride as usize;

        // A payload with none of the optional regions at all.
        let layout = LayoutSpec::new(minimal_spec(), 8, 0, 0, 8);
        assert_eq!(layout.collider_slots_offset, 0, "no collider slots");
        assert_eq!(layout.collider_slots_size, 0);
        assert_eq!(layout.event_ring_offset, 0, "no event ring");
        assert_eq!(layout.event_ring_size, 0);
        assert_eq!(layout.force_report_offset, 0, "no force report");
        assert_eq!(layout.integration_params_offset, 0, "no integration params");
        assert_eq!(layout.force_summary_offset, 0, "no force summary");
        assert_eq!(layout.body_cold_slots_offset, 0, "no body cold region");
        assert_eq!(layout.body_cold_slots_size, 0);
        assert_eq!(
            layout.total,
            spec().header_size as usize + body_slots + handle_map + ring,
            "the layout is header + body slots + handle map + ring, nothing else"
        );

        // The arena (and therefore the header a host reads) agrees.
        let arena = Arena::new(minimal_spec(), 8, 0, 0, 8).expect("arena creation failed");
        assert_eq!(arena.size(), layout.total);
        for offset in [
            OFF_COLLIDER_SLOTS,
            OFF_EVENT_RING,
            OFF_FORCE_REPORT,
            OFF_INTEGRATION_PARAMS,
            OFF_FORCE_SUMMARY,
            OFF_BODY_COLD_SLOTS,
        ] {
            assert_eq!(
                arena.header_u64(offset),
                0,
                "a region the arena does not have publishes offset 0 (header word {offset})"
            );
        }
        assert_eq!(
            arena.header_u32(OFF_BODY_COLD_SLOT_STRIDE),
            0,
            "a flavour without a cold region publishes a cold stride of 0"
        );
        // The required regions are still there and still in order.
        assert_eq!(
            arena.header_u64(OFF_CMD_RING) as usize,
            spec().header_size as usize + body_slots + handle_map
        );

        // A collider-capable flavour asked for zero colliders reserves nothing
        // for them either, and its force-law regions (which belong to the
        // collider side) stay where they are.
        let without_colliders = LayoutSpec::new(spec(), 8, 0, 0, 8);
        assert_eq!(without_colliders.collider_slots_offset, 0);
        assert_eq!(without_colliders.collider_slots_size, 0);
        assert_eq!(without_colliders.event_ring_offset, 0);
        assert!(without_colliders.force_report_offset > 0);
        assert_eq!(
            without_colliders.total,
            spec().header_size as usize
                + body_slots
                + handle_map
                + FORCE_REPORT_SLOTS * FORCE_REPORT_SLOT_SIZE
                + INTEGRATION_PARAMS_SIZE
                + FORCE_SUMMARY_SIZE
                + ring
                + spec().max_joints as usize * spec().joint_slot_stride as usize
                // one cold record per body slot, the region this flavour asks for
                + 8 * spec().body_cold_slot_stride as usize
        );
    }

    /// The event ring is optional: switching it off removes its bytes, leaves
    /// every region before it (including the command ring) where it was, and
    /// turns the pushes into counted drops instead of writes into a region that
    /// does not exist.
    #[test]
    fn an_arena_without_an_event_ring_reserves_no_bytes_for_it() {
        let events = 16u32;
        let event_bytes = events as usize * spec().event_slot_stride as usize;
        let with_ring = LayoutSpec::new(spec(), 8, 4, events, 8);
        let without_ring = LayoutSpec::new(spec(), 8, 4, 0, 8);

        assert_eq!(without_ring.event_ring_offset, 0);
        assert_eq!(without_ring.event_ring_size, 0);
        assert_eq!(with_ring.event_ring_size, event_bytes);
        assert_eq!(
            with_ring.total,
            without_ring.total + event_bytes,
            "the event ring adds exactly its own size"
        );
        assert_eq!(
            with_ring.cmd_ring_offset, without_ring.cmd_ring_offset,
            "the event ring sits after the command ring, so switching it off moves nothing"
        );
        assert_eq!(
            with_ring.event_ring_offset,
            without_ring.cmd_ring_offset + without_ring.cmd_ring_size,
            "the ring starts right after the command ring when it exists"
        );

        let arena = Arena::new(spec(), 8, 4, 0, 8).expect("arena creation failed");
        assert_eq!(arena.size(), without_ring.total);
        assert_eq!(arena.header_u64(OFF_EVENT_RING), 0);
        // No ring: an event is dropped and counted, exactly like a full ring.
        arena.push_collision_event(true, 1, 2, false, false);
        arena.push_contact_force_event(1, 2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assert_eq!(arena.dropped_events(), 2);
        assert_eq!(arena.header_u32(mps_arena::header::OFF_EVENT_COUNT), 0);
    }

    /// `has_force_regions()` reads the explicit `collider_side` field, not a
    /// derivation from `max_colliders` / `collider_slot_stride`.
    ///
    /// The two cases the old derivation could not express:
    ///
    /// - a flavour with **no** collider side but a non-zero collider capacity
    ///   lays out no force regions at all;
    /// - a flavour **with** the side but a zero creation capacity still lays the
    ///   three regions out — exactly what `mps-core` does today, because its
    ///   `max_colliders` is the flavour's cap, not the creation capacity.
    #[test]
    fn the_force_regions_follow_the_explicit_collider_side_flag() {
        let force_bytes = FORCE_REPORT_SLOTS * FORCE_REPORT_SLOT_SIZE
            + INTEGRATION_PARAMS_SIZE
            + FORCE_SUMMARY_SIZE;

        // The field is the whole answer.
        assert!(spec().collider_side, "the core shape has a collider side");
        assert_eq!(
            spec().has_force_regions(),
            spec().collider_side,
            "has_force_regions() must read the field instead of deriving it"
        );

        // Flag false with non-zero collider capacities: no force region at all.
        let mut no_side = spec();
        no_side.collider_side = false;
        assert_ne!(no_side.max_colliders, 0);
        assert_ne!(no_side.collider_slot_stride, 0);
        assert!(!no_side.has_force_regions());
        let without = LayoutSpec::new(no_side, 8, 4, 16, 8);
        assert_eq!(without.force_report_offset, 0, "no force report");
        assert_eq!(
            without.integration_params_offset, 0,
            "no integration params"
        );
        assert_eq!(without.force_summary_offset, 0, "no force summary");
        assert_eq!(
            without.cmd_ring_offset,
            without.body_handle_map_offset + without.body_handle_map_size,
            "with no force regions the command ring follows the handle map"
        );
        let arena = Arena::new(no_side, 8, 4, 16, 8).expect("arena creation failed");
        assert_eq!(arena.header_u64(OFF_FORCE_REPORT), 0);
        assert_eq!(arena.header_u64(OFF_INTEGRATION_PARAMS), 0);
        assert_eq!(arena.header_u64(OFF_FORCE_SUMMARY), 0);
        assert!(
            arena.header_u64(OFF_COLLIDER_SLOTS) > 0,
            "the collider slots themselves are a capacity question and are still laid out"
        );

        // Flag true with zero colliders: the regions are still reserved, which is
        // today's core behaviour.
        let mut side_without_colliders = spec();
        side_without_colliders.max_colliders = 0;
        side_without_colliders.collider_slot_stride = 0;
        assert!(side_without_colliders.collider_side);
        assert!(side_without_colliders.has_force_regions());
        let with = LayoutSpec::new(side_without_colliders, 8, 0, 16, 8);
        assert_eq!(with.collider_slots_offset, 0, "no collider bytes");
        assert_eq!(
            with.force_report_offset,
            with.body_handle_map_offset + with.body_handle_map_size,
            "the force regions start right after the handle map"
        );
        assert_eq!(
            with.force_report_offset + force_bytes,
            with.cmd_ring_offset,
            "all three force regions are still reserved"
        );
        let arena = Arena::new(side_without_colliders, 8, 0, 16, 8).expect("arena creation failed");
        assert!(arena.header_u64(OFF_FORCE_REPORT) > 0);
        assert!(arena.header_u64(OFF_INTEGRATION_PARAMS) > 0);
        assert!(arena.header_u64(OFF_FORCE_SUMMARY) > 0);
    }

    /// Turning an optional region on adds exactly that region's size and shifts
    /// only the regions that come after it — never the ones before.
    #[test]
    fn each_optional_region_adds_its_own_size_and_shifts_only_what_follows() {
        let base = LayoutSpec::new(spec(), 8, 0, 0, 8);

        // Collider slots sit between the body slots and the handle map, so they
        // shift the handle map, the force-law regions, the command ring and the
        // total — but not the body slots.
        let colliders = 4u32;
        let collider_bytes = colliders as usize * spec().collider_slot_stride as usize;
        let with_colliders = LayoutSpec::new(spec(), 8, colliders, 0, 8);
        assert_eq!(
            with_colliders.collider_slots_offset, base.body_handle_map_offset,
            "collider slots start where the handle map used to start"
        );
        assert_eq!(with_colliders.collider_slots_size, collider_bytes);
        assert_eq!(
            with_colliders.body_handle_map_offset,
            base.body_handle_map_offset + collider_bytes
        );
        assert_eq!(
            with_colliders.force_report_offset,
            base.force_report_offset + collider_bytes
        );
        assert_eq!(
            with_colliders.cmd_ring_offset,
            base.cmd_ring_offset + collider_bytes
        );
        assert_eq!(with_colliders.total, base.total + collider_bytes);
        assert_eq!(
            with_colliders.body_slots_offset, base.body_slots_offset,
            "the body slots do not move"
        );

        // The event ring sits after the command ring, so it shifts nothing but
        // the total.
        let events = 16u32;
        let event_bytes = events as usize * spec().event_slot_stride as usize;
        let with_events = LayoutSpec::new(spec(), 8, 0, events, 8);
        assert_eq!(with_events.cmd_ring_offset, base.cmd_ring_offset);
        assert_eq!(
            with_events.event_ring_offset,
            base.cmd_ring_offset + base.cmd_ring_size
        );
        assert_eq!(with_events.total, base.total + event_bytes);

        // The three fixed force-law regions sit between the handle map and the
        // command ring: 1 024 + 40 + 64 = 1 128 bytes in total. Switching them
        // off (a collider-less flavour, same joint region) removes exactly that
        // and pulls the command ring back by it.
        let force_bytes = FORCE_REPORT_SLOTS * FORCE_REPORT_SLOT_SIZE
            + INTEGRATION_PARAMS_SIZE
            + FORCE_SUMMARY_SIZE;
        assert_eq!(force_bytes, 1128, "the force-law diagnostics are 1 128 B");
        let mut no_colliders = spec();
        no_colliders.max_colliders = 0;
        no_colliders.collider_slot_stride = 0;
        no_colliders.collider_side = false;
        let without_force = LayoutSpec::new(no_colliders, 8, 0, 0, 8);
        assert_eq!(base.force_report_offset, without_force.cmd_ring_offset);
        assert_eq!(
            base.integration_params_offset,
            base.force_report_offset + FORCE_REPORT_SLOTS * FORCE_REPORT_SLOT_SIZE
        );
        assert_eq!(
            base.force_summary_offset,
            base.integration_params_offset + INTEGRATION_PARAMS_SIZE
        );
        assert_eq!(
            base.cmd_ring_offset,
            without_force.cmd_ring_offset + force_bytes
        );
        assert_eq!(base.total, without_force.total + force_bytes);
        assert_eq!(
            base.body_handle_map_offset, without_force.body_handle_map_offset,
            "the handle map does not move when the force regions appear after it"
        );
    }

    /// `mps-core` asks for **every** region, so the offsets and the total below
    /// are exactly the ones it publishes: the numbers a host reads. They moved
    /// with the frame-bearing header (+48 bytes over the regional one, of which
    /// 32 are the cold words and the rest is the 8-byte padding), grew by the
    /// wider body slot (16 × 144 instead of 16 × 96: the rotation in v5 and the
    /// flags word in v6 were both appended), by the wider collider slot (32 × 96
    /// instead of 32 × 80: the flags word v7 appended), by the joint region
    /// (16 384 × 128 = 2 097 152 bytes) and by the body cold region
    /// (16 × 64 = 1 024 bytes). The appended regions are last, so nothing before
    /// them moved by more than the records in front of it did.
    #[test]
    fn the_core_layout_is_byte_identical_to_the_all_regions_layout() {
        let (bodies, colliders, events, commands) = (16u32, 32u32, 64u32, 128u32);
        let layout = LayoutSpec::new(spec(), bodies, colliders, events, commands);

        let body_slots = bodies as usize * spec().body_slot_stride as usize;
        let colliders_size = colliders as usize * spec().collider_slot_stride as usize;
        let handle_map = bodies as usize * 8;
        let force_report = FORCE_REPORT_SLOTS * FORCE_REPORT_SLOT_SIZE;
        let ring = commands as usize * spec().cmd_slot_stride as usize;
        let event_ring = events as usize * spec().event_slot_stride as usize;
        let joints = spec().max_joints as usize * spec().joint_slot_stride as usize;
        let cold = bodies as usize * spec().body_cold_slot_stride as usize;

        assert_eq!(layout.body_slots_offset, 176);
        assert_eq!(layout.collider_slots_offset, 176 + body_slots);
        // v7: the collider record grew from 80 to 96 bytes, and its region is
        // still the one between the body slots and the handle map.
        assert_eq!(
            spec().collider_slot_stride,
            96,
            "the core-shaped spec publishes a 96-byte collider slot"
        );
        assert_eq!(layout.collider_slots_size, colliders as usize * 96);
        assert!(
            layout.collider_slots_offset < layout.body_handle_map_offset,
            "the collider region still comes before the handle map"
        );
        assert_eq!(
            layout.body_handle_map_offset,
            176 + body_slots + colliders_size
        );
        assert_eq!(
            layout.force_report_offset,
            176 + body_slots + colliders_size + handle_map
        );
        assert_eq!(
            layout.integration_params_offset,
            layout.force_report_offset + force_report
        );
        assert_eq!(
            layout.force_summary_offset,
            layout.integration_params_offset + INTEGRATION_PARAMS_SIZE
        );
        assert_eq!(
            layout.cmd_ring_offset,
            layout.force_summary_offset + FORCE_SUMMARY_SIZE
        );
        assert_eq!(layout.event_ring_offset, layout.cmd_ring_offset + ring);
        assert_eq!(
            layout.joint_slots_offset,
            layout.event_ring_offset + event_ring
        );
        assert_eq!(
            layout.body_cold_slots_offset,
            layout.joint_slots_offset + joints,
            "the cold region follows the joint region: it is the last one"
        );
        assert_eq!(layout.body_cold_slots_offset + cold, layout.total);

        // The published numbers for 16 bodies / 32 colliders / 64 events / 128
        // commands: 2 117 272 bytes in total, the command ring at 6 808, the
        // event ring at 15 000, the joint region at 19 096 and the body cold
        // region at 2 116 248. Every offset after the collider array is 512 bytes
        // further along than the version-6 layout: 32 colliders × the 16 appended
        // bytes (the flags word plus its reserved tail).
        assert_eq!(layout.cmd_ring_offset, 6_808);
        assert_eq!(layout.event_ring_offset, 15_000);
        assert_eq!(layout.joint_slots_offset, 19_096);
        assert_eq!(layout.body_cold_slots_offset, 2_116_248);
        assert_eq!(layout.total, 2_117_272);

        let arena =
            Arena::new(spec(), bodies, colliders, events, commands).expect("arena creation failed");
        assert_eq!(arena.size(), 2_117_272);
        assert_eq!(arena.header_u64(OFF_CMD_RING) as usize, 6_808);
        assert_eq!(arena.header_u64(OFF_EVENT_RING) as usize, 15_000);
        assert_eq!(
            arena.header_u64(OFF_COLLIDER_SLOTS) as usize,
            176 + body_slots
        );
        assert_eq!(arena.header_u64(OFF_FORCE_REPORT) as usize, 5_680);
        assert_eq!(arena.header_u64(OFF_INTEGRATION_PARAMS) as usize, 6_704);
        assert_eq!(arena.header_u64(OFF_FORCE_SUMMARY) as usize, 6_744);
        assert_eq!(arena.header_u64(OFF_JOINT_SLOTS) as usize, 19_096);
        assert_eq!(arena.header_u64(OFF_BODY_COLD_SLOTS) as usize, 2_116_248);
        assert_eq!(arena.joint_slot_stride(), 128);
        assert_eq!(arena.max_joints(), 16_384);
        assert_eq!(
            arena.body_cold_slot_stride(),
            spec().body_cold_slot_stride,
            "the core-shaped spec publishes a 64-byte cold stride"
        );
        assert_eq!(
            arena.header_u32(mps_arena::header::OFF_BODY_SLOT_STRIDE),
            144,
            "the core-shaped spec publishes a 144-byte hot stride"
        );
    }

    /// The three required regions (header, body slots, command ring) stay
    /// contiguous with no gaps whatever the optional capacities are, and the
    /// segment plan tiles exactly the size the creator allocates.
    #[test]
    fn the_required_regions_stay_contiguous_without_gaps() {
        for (bodies, colliders, events, commands) in [
            (8u32, 0u32, 0u32, 8u32),
            (8, 4, 16, 8),
            (1, 1, 1, 1),
            (0, 0, 0, 0),
        ] {
            let layout = LayoutSpec::new(spec(), bodies, colliders, events, commands);
            let mut cursor = 0usize;

            // Header, then the body slots, then every region that exists, in the
            // documented order, with each one starting exactly where the
            // previous one ended.
            assert_eq!(layout.body_slots_offset, spec().header_size as usize);
            cursor += spec().header_size as usize;
            // The body slots are required: their offset is published even when
            // the arena has no body capacity, and they occupy `body_slots_size`.
            cursor += layout.body_slots_size;
            if layout.collider_slots_size > 0 {
                assert_eq!(layout.collider_slots_offset, cursor);
                cursor += layout.collider_slots_size;
            } else {
                assert_eq!(layout.collider_slots_offset, 0);
            }
            assert_eq!(layout.body_handle_map_offset, cursor);
            cursor += layout.body_handle_map_size;
            if layout.force_report_offset > 0 {
                assert_eq!(layout.force_report_offset, cursor);
                cursor += FORCE_REPORT_SLOTS * FORCE_REPORT_SLOT_SIZE;
                assert_eq!(layout.integration_params_offset, cursor);
                cursor += INTEGRATION_PARAMS_SIZE;
                assert_eq!(layout.force_summary_offset, cursor);
                cursor += FORCE_SUMMARY_SIZE;
            } else {
                assert_eq!(layout.integration_params_offset, 0);
                assert_eq!(layout.force_summary_offset, 0);
            }
            assert_eq!(
                layout.cmd_ring_offset, cursor,
                "the command ring follows the regions before it with no gap"
            );
            cursor += layout.cmd_ring_size;
            if layout.event_ring_size > 0 {
                assert_eq!(layout.event_ring_offset, cursor);
                cursor += layout.event_ring_size;
            } else {
                assert_eq!(layout.event_ring_offset, 0);
            }
            // The joint region is the first appended one: it starts exactly
            // where the event ring (or the command ring, without one) ended.
            if layout.joint_slots_size > 0 {
                assert_eq!(layout.joint_slots_offset, cursor);
                cursor += layout.joint_slots_size;
            } else {
                assert_eq!(layout.joint_slots_offset, 0);
            }
            // ... and the body cold region is the very last one, after the joint
            // region, so it starts where that ended.
            if layout.body_cold_slots_size > 0 {
                assert_eq!(layout.body_cold_slots_offset, cursor);
                cursor += layout.body_cold_slots_size;
            } else {
                assert_eq!(layout.body_cold_slots_offset, 0);
            }
            assert_eq!(cursor, layout.total, "every byte belongs to a region");

            // The plan and the allocation agree with that arithmetic.
            let plan =
                Arena::segment_plan_with(&spec(), bodies, colliders, events, commands, 4096, 1024)
                    .expect("plan");
            let mut tiled = 0u64;
            for descriptor in &plan {
                assert_eq!(descriptor.logical_start, tiled);
                tiled += descriptor.size;
            }
            assert_eq!(tiled as usize, layout.total);
            let arena = Arena::new(spec(), bodies, colliders, events, commands)
                .expect("arena creation failed");
            assert_eq!(arena.size(), layout.total);
        }
    }

    // -----------------------------------------------------------------------
    // Joint region: last in the layout, optional, sized `count * stride`
    // -----------------------------------------------------------------------

    /// The joint region sits **after the event ring**, so switching it on moves
    /// no offset a host already reads, and switching it off (capacity 0, stride
    /// 0 — the shape a 128-byte-header flavour is limited to) reserves no bytes
    /// and publishes offset 0.
    #[test]
    fn the_joint_region_is_last_and_optional() {
        let with_joints = LayoutSpec::new(spec(), 8, 4, 16, 8);
        let mut no_joints_spec = spec();
        no_joints_spec.max_joints = 0;
        no_joints_spec.joint_slot_stride = 0;
        let without_joints = LayoutSpec::new(no_joints_spec, 8, 4, 16, 8);

        // Absent: offset 0, no bytes, nothing before it moved.
        assert_eq!(without_joints.joint_slots_offset, 0);
        assert_eq!(without_joints.joint_slots_size, 0);
        assert_eq!(
            without_joints.total,
            with_joints.total - with_joints.joint_slots_size,
            "an absent joint region contributes no bytes"
        );

        // Present: it starts exactly where the event ring ends — every region
        // before it keeps its offset.
        assert_eq!(
            with_joints.joint_slots_offset,
            with_joints.event_ring_offset + with_joints.event_ring_size,
            "the joint region is laid out after the event ring"
        );
        assert_eq!(
            with_joints.joint_slots_offset + with_joints.joint_slots_size,
            with_joints.body_cold_slots_offset,
            "the body cold region follows the joint region: it is the last one"
        );
        assert_eq!(
            with_joints.body_cold_slots_offset + with_joints.body_cold_slots_size,
            with_joints.total
        );
        for (present, absent) in [
            (
                with_joints.body_slots_offset,
                without_joints.body_slots_offset,
            ),
            (
                with_joints.collider_slots_offset,
                without_joints.collider_slots_offset,
            ),
            (
                with_joints.body_handle_map_offset,
                without_joints.body_handle_map_offset,
            ),
            (
                with_joints.force_report_offset,
                without_joints.force_report_offset,
            ),
            (with_joints.cmd_ring_offset, without_joints.cmd_ring_offset),
            (
                with_joints.event_ring_offset,
                without_joints.event_ring_offset,
            ),
        ] {
            assert_eq!(present, absent, "an earlier region moved");
        }

        // The arena publishes the same words the layout computed.
        let arena = Arena::new(spec(), 8, 4, 16, 8).expect("arena creation failed");
        assert_eq!(
            arena.header_u64(OFF_JOINT_SLOTS) as usize,
            with_joints.joint_slots_offset
        );
        assert_eq!(arena.joint_slot_stride(), 128);
        let bare = Arena::new(no_joints_spec, 8, 4, 16, 8).expect("arena creation failed");
        assert_eq!(bare.header_u64(OFF_JOINT_SLOTS), 0);
        assert_eq!(bare.joint_slot_stride(), 0);
        assert_eq!(bare.size(), without_joints.total);
    }

    /// A populated joint region adds exactly `count * stride` bytes — no
    /// rounding, no hidden header, and the stride the header publishes is the
    /// one the region is cut on.
    #[test]
    fn a_populated_joint_region_adds_exactly_count_times_stride() {
        let mut small_spec = spec();
        small_spec.max_joints = 5;
        let five = LayoutSpec::new(small_spec, 8, 4, 16, 8);
        small_spec.max_joints = 11;
        let eleven = LayoutSpec::new(small_spec, 8, 4, 16, 8);

        let stride = spec().joint_slot_stride as usize;
        assert_eq!(stride, 128, "one joint record is 128 bytes");
        assert_eq!(five.joint_slots_size, 5 * stride);
        assert_eq!(eleven.joint_slots_size, 11 * stride);
        assert_eq!(
            eleven.total,
            five.total + 6 * stride,
            "six more records add exactly six strides"
        );
        assert_eq!(
            eleven.joint_slots_offset, five.joint_slots_offset,
            "the region start does not depend on its own capacity"
        );

        // The plan cuts the region on the record stride, never inside a record.
        let plan = Arena::segment_plan_with(&small_spec, 8, 4, 16, 8, 4096, 4096)
            .expect("a joint-publishing arena must stay plannable");
        let mut cursor = 0u64;
        for descriptor in &plan {
            assert_eq!(descriptor.logical_start, cursor);
            cursor += descriptor.size;
        }
        assert_eq!(cursor as usize, eleven.total);

        let arena = Arena::new(small_spec, 8, 4, 16, 8).expect("arena creation failed");
        assert_eq!(arena.size(), eleven.total);
        assert_eq!(arena.max_joints(), 11);
        assert_eq!(arena.joint_slot_stride() as usize, stride);
    }

    // -----------------------------------------------------------------------
    // Body cold region: last of all, optional, one record per body slot
    // -----------------------------------------------------------------------

    /// The cold region sits **after the joint region**, i.e. it is the last
    /// region of the layout: switching it on moves no offset a host already
    /// reads, its capacity is the body capacity (one record per hot slot) and a
    /// zero stride reserves no bytes and publishes offset 0.
    #[test]
    fn the_body_cold_region_is_last_and_optional() {
        let with_cold = LayoutSpec::new(spec(), 8, 4, 16, 8);
        let mut no_cold_spec = spec();
        no_cold_spec.body_cold_slot_stride = 0;
        let without_cold = LayoutSpec::new(no_cold_spec, 8, 4, 16, 8);

        // Absent: offset 0, no bytes, nothing before it moved.
        assert_eq!(without_cold.body_cold_slots_offset, 0);
        assert_eq!(without_cold.body_cold_slots_size, 0);
        assert_eq!(
            without_cold.total,
            with_cold.total - with_cold.body_cold_slots_size,
            "an absent cold region contributes no bytes"
        );

        // Present: it starts where the joint region ends, and it ends the layout.
        assert_eq!(
            with_cold.body_cold_slots_offset,
            with_cold.joint_slots_offset + with_cold.joint_slots_size,
            "the cold region is laid out last, after the joint region"
        );
        assert_eq!(
            with_cold.body_cold_slots_offset + with_cold.body_cold_slots_size,
            with_cold.total
        );
        for (present, absent) in [
            (with_cold.body_slots_offset, without_cold.body_slots_offset),
            (
                with_cold.collider_slots_offset,
                without_cold.collider_slots_offset,
            ),
            (
                with_cold.body_handle_map_offset,
                without_cold.body_handle_map_offset,
            ),
            (
                with_cold.force_report_offset,
                without_cold.force_report_offset,
            ),
            (with_cold.cmd_ring_offset, without_cold.cmd_ring_offset),
            (with_cold.event_ring_offset, without_cold.event_ring_offset),
            (
                with_cold.joint_slots_offset,
                without_cold.joint_slots_offset,
            ),
        ] {
            assert_eq!(present, absent, "an earlier region moved");
        }

        // The arena publishes the same words the layout computed, and the
        // region-less arena keeps its header at the regional width.
        let arena = Arena::new(spec(), 8, 4, 16, 8).expect("arena creation failed");
        assert_eq!(
            arena.header_u64(OFF_BODY_COLD_SLOTS) as usize,
            with_cold.body_cold_slots_offset
        );
        assert_eq!(arena.body_cold_slot_stride(), 64);
        let bare = Arena::new(no_cold_spec, 8, 4, 16, 8).expect("arena creation failed");
        assert_eq!(bare.header_u64(OFF_BODY_COLD_SLOTS), 0);
        assert_eq!(bare.header_u32(OFF_BODY_COLD_SLOT_STRIDE), 0);
        assert_eq!(bare.body_cold_slot_stride(), 0);
        assert_eq!(bare.size(), without_cold.total);
    }

    /// A populated cold region adds exactly `max_bodies * 64` bytes — no
    /// rounding, no hidden header — and a zero body capacity costs nothing even
    /// though the flavour still asks for the region.
    #[test]
    fn a_populated_body_cold_region_adds_exactly_max_bodies_times_stride() {
        let stride = spec().body_cold_slot_stride as usize;
        assert_eq!(stride, 64, "one cold record is 64 bytes");

        let four = LayoutSpec::new(spec(), 4, 4, 16, 8);
        let ten = LayoutSpec::new(spec(), 10, 4, 16, 8);
        assert_eq!(four.body_cold_slots_size, 4 * stride);
        assert_eq!(ten.body_cold_slots_size, 10 * stride);
        // Six more bodies cost six hot slots, six handle-map entries and six cold
        // records -- and nothing else.
        let per_body = spec().body_slot_stride as usize + 8 + stride;
        assert_eq!(ten.total, four.total + 6 * per_body);
        assert_eq!(
            ten.body_cold_slots_offset,
            four.body_cold_slots_offset + 6 * (spec().body_slot_stride as usize + 8),
            "the region starts after the arrays that grew, so it moves by exactly their growth"
        );

        // Capacity 0: the flavour asks for the region, but there is no body slot
        // to describe, so it costs nothing and reports offset 0.
        let none = LayoutSpec::new(spec(), 0, 4, 16, 8);
        assert_eq!(none.body_cold_slots_size, 0);
        assert_eq!(none.body_cold_slots_offset, 0);
        let empty = Arena::new(spec(), 0, 4, 16, 8).expect("arena creation failed");
        assert_eq!(empty.header_u64(OFF_BODY_COLD_SLOTS), 0);
        assert_eq!(
            empty.header_u32(OFF_BODY_COLD_SLOT_STRIDE),
            64,
            "the stride is a property of the flavour, not of the capacity"
        );

        // The plan cuts the region on the record stride, never inside a record.
        let plan = Arena::segment_plan_with(&spec(), 10, 4, 16, 8, 4096, 4096)
            .expect("a cold-publishing arena must stay plannable");
        let mut cursor = 0u64;
        for descriptor in &plan {
            assert_eq!(descriptor.logical_start, cursor);
            cursor += descriptor.size;
        }
        assert_eq!(cursor as usize, ten.total);
    }
}
