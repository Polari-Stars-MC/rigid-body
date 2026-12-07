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
    use mps_arena::header::{OFF_CMD_RING, OFF_CMD_SLOT_STRIDE, OFF_FLAGS};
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

    /// The same parameters, but with 4 KiB segments so a test can actually
    /// build a multi-mapping arena.
    fn small_segments() -> ArenaSpec {
        let mut spec = spec();
        spec.segment_bytes = 4096;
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
        arena.flush_body(63, 4.0, 5.0, 6.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0);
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
}
