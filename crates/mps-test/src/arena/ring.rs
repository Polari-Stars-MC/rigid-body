//! Mirror of `mps-arena/src/ring.rs` — the SPSC command ring and event ring.
//!
//! The tests here are the producer/consumer contract itself: a host writes a
//! slot and bumps `cmd_write`, the engine drains `[0, cmd_write)` and resets the
//! index, an over-long write index is clamped and reported rather than read past
//! the ring, and a full event ring drops and counts instead of failing a step.

#[cfg(test)]
mod tests {
    use mps_arena::header::{
        CMD_HOST_PROTOCOL_SHIFT, CMD_PROTOCOL_VERSION, OFF_CMD_REJECTED, OFF_CMD_RING,
        OFF_CMD_SLOT_STRIDE, OFF_CMD_WRITE, OFF_EVENT_COUNT, OFF_EVENT_RING, OFF_EVENT_SLOT_STRIDE,
        OFF_FLAGS, OFF_MAX_BODIES,
    };
    use mps_arena::layout::{CMD_ARG_STRIDE, CMD_OFF_ARG0, CMD_OFF_BODY, CMD_OFF_TYPE};
    use mps_arena::{Arena, ArenaSpec};

    /// The wire parameters `mps-core` supplies today (single 1 GiB segment, so
    /// a test may address the arena through `as_ptr()` like a host mapping one
    /// buffer).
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

    /// Write one command slot the way the host does, byte by byte.
    fn host_write_command(arena: &Arena, slot: u32, kind: u32, body: u32, args: &[f64]) {
        let ring = arena.header_u64(OFF_CMD_RING) as usize;
        let stride = arena.header_u32(OFF_CMD_SLOT_STRIDE) as usize;
        let base = arena
            .as_ptr()
            .cast_mut()
            .wrapping_add(ring + slot as usize * stride);
        unsafe {
            (base.add(CMD_OFF_TYPE) as *mut u32).write_unaligned(kind);
            (base.add(CMD_OFF_BODY) as *mut u32).write_unaligned(body);
            for (index, value) in args.iter().enumerate() {
                (base.add(CMD_OFF_ARG0 + index * CMD_ARG_STRIDE) as *mut f64)
                    .write_unaligned(*value);
            }
        }
    }

    /// Read a `f64`/`u32` out of a slot byte offset, the way a host would.
    fn read_u32_at(arena: &Arena, base: usize) -> u32 {
        unsafe { (arena.as_ptr().add(base) as *const u32).read_unaligned() }
    }

    /// Production then consumption: the ring never wraps within a frame, the
    /// drained frame resets the index, and a second drain sees nothing.
    #[test]
    fn spsc_write_drain_reset() {
        let arena = Arena::new(spec(), 0, 0, 0, 8).expect("arena creation failed");
        assert_eq!(arena.pending_command_count(), 0);

        host_write_command(&arena, 0, 0, 1, &[1.0, 2.0, 3.0]); // AddForce
        host_write_command(&arena, 1, 2, 2, &[4.0, 5.0, 6.0]); // SetVelocity
        host_write_command(&arena, 2, 7, 3, &[]); // Sleep
        arena.set_header_u32(OFF_CMD_WRITE, 3);
        assert_eq!(arena.pending_command_count(), 3);

        let commands = arena.drain_commands();
        assert_eq!(commands.len(), 3);
        assert_eq!(commands[0].cmd_type, 0);
        assert_eq!(commands[0].body_index, 1);
        assert_eq!(commands[0].args[..3], [1.0, 2.0, 3.0]);
        assert_eq!(commands[1].cmd_type, 2);
        assert_eq!(commands[1].args[..3], [4.0, 5.0, 6.0]);
        assert_eq!(commands[2].cmd_type, 7);

        // The index is reset, so every frame starts with an empty ring.
        assert_eq!(arena.pending_command_count(), 0);
        assert_eq!(arena.header_u32(OFF_CMD_WRITE), 0);
        assert!(arena.drain_commands().is_empty());
    }

    /// A write index past the capacity is clamped, not followed into the next
    /// region, and it is reported so the loss cannot be silent.
    #[test]
    fn an_overlong_write_index_is_clamped_and_reported() {
        let arena = Arena::new(spec(), 0, 0, 0, 2).expect("arena creation failed");
        // The ring holds two slots; the producer claims it wrote four.
        for slot in 0..2u32 {
            host_write_command(&arena, slot, 0, slot, &[slot as f64, 0.0, 0.0]);
        }
        arena.set_header_u32(OFF_CMD_WRITE, 4);

        assert!(arena.command_ring_overflow());
        let commands = arena.drain_commands();
        assert_eq!(
            commands.len(),
            2,
            "the drain must stop at the ring capacity"
        );
        assert_eq!(arena.pending_command_count(), 0);
        assert!(!arena.command_ring_overflow());

        // Exactly at capacity is not an overflow.
        arena.set_header_u32(OFF_CMD_WRITE, 2);
        assert!(!arena.command_ring_overflow());
    }

    /// Rejections are counted in the header word the host reads, and the count
    /// is cumulative across frames.
    #[test]
    fn rejections_are_counted_in_the_header() {
        let arena = Arena::new(spec(), 0, 0, 0, 8).expect("arena creation failed");
        assert_eq!(arena.rejected_commands(), 0);

        arena.note_rejected_command();
        arena.note_rejected_command();
        assert_eq!(arena.rejected_commands(), 2);
        assert_eq!(arena.header_u32(OFF_CMD_REJECTED), 2);
        assert_eq!(OFF_CMD_REJECTED, 124);

        // A whole rejected batch is one accounting step with the same result.
        arena.note_rejected_commands(5);
        assert_eq!(arena.rejected_commands(), 7);
        arena.note_rejected_commands(0);
        assert_eq!(arena.rejected_commands(), 7);
    }

    /// The host declares the protocol it speaks in the high half of `flags`;
    /// the arena's own low bits are untouched by the handshake.
    #[test]
    fn the_protocol_handshake_uses_the_high_half_of_flags() {
        let arena = Arena::new(spec(), 0, 0, 0, 4).expect("arena creation failed");
        assert_eq!(arena.host_protocol(), 0, "an undeclared host reads as 0");

        arena.set_flags(spec().flag_segmented);
        arena.declare_protocol(CMD_PROTOCOL_VERSION);
        assert_eq!(arena.host_protocol(), CMD_PROTOCOL_VERSION);
        assert_eq!(
            arena.flags(),
            spec().flag_segmented | (CMD_PROTOCOL_VERSION << 16)
        );
        assert_eq!(OFF_FLAGS, 12);

        let raw = arena.header_u32(OFF_FLAGS);
        assert_eq!(raw >> CMD_HOST_PROTOCOL_SHIFT, CMD_PROTOCOL_VERSION);
        assert_eq!(raw & 0xFFFF, spec().flag_segmented);
    }

    /// A full event ring drops the event, counts the drop and leaves the header
    /// count at the ring capacity; a reset makes room again.
    #[test]
    fn a_full_event_ring_drops_and_counts() {
        let arena = Arena::new(spec(), 0, 0, 2, 0).expect("arena creation failed");
        arena.push_collision_event(true, 1, 2, false, false);
        arena.push_collision_event(false, 3, 4, true, true);
        assert_eq!(arena.header_u32(OFF_EVENT_COUNT), 2);
        assert_eq!(arena.dropped_events(), 0);

        arena.push_collision_event(true, 5, 6, false, false);
        assert_eq!(arena.dropped_events(), 1);
        assert_eq!(arena.header_u32(OFF_EVENT_COUNT), 2);

        arena.reset_event_ring();
        assert_eq!(arena.header_u32(OFF_EVENT_COUNT), 0);
        arena.push_collision_event(true, 7, 8, false, false);
        assert_eq!(arena.header_u32(OFF_EVENT_COUNT), 1);
        assert_eq!(arena.dropped_events(), 1);
    }

    /// The event slot carries the documented words, including the sensor /
    /// removed flag bits and a zeroed force tail.
    #[test]
    fn the_event_slot_layout_is_the_published_one() {
        assert_eq!(OFF_EVENT_SLOT_STRIDE, 60);
        let arena = Arena::new(spec(), 0, 0, 4, 0).expect("arena creation failed");
        arena.push_collision_event(false, 11, 22, true, true);

        let ring = arena.header_u64(OFF_EVENT_RING) as usize;
        let stride = arena.header_u32(OFF_EVENT_SLOT_STRIDE) as usize;
        assert_eq!(stride, 64);
        // event_type: 0 = started, 1 = stopped.
        assert_eq!(read_u32_at(&arena, ring), 1);
        assert_eq!(read_u32_at(&arena, ring + 4), 11);
        assert_eq!(read_u32_at(&arena, ring + 8), 22);
        assert_eq!(read_u32_at(&arena, ring + 12), 3, "sensor|removed");

        arena.push_contact_force_event(33, 44, 1.5, 2.5, 3.5, 4.5, 0.5, 0.6, 0.7);
        let slot = ring + stride;
        assert_eq!(read_u32_at(&arena, slot), 2, "contact force event type");
        assert_eq!(read_u32_at(&arena, slot + 4), 33);
        assert_eq!(read_u32_at(&arena, slot + 8), 44);
        assert_eq!(read_u32_at(&arena, slot + 12), 0);
        unsafe {
            let total_x = (arena.as_ptr().add(slot + 16) as *const f64).read_unaligned();
            assert!((total_x - 1.5).abs() < 1e-12);
            let magnitude = (arena.as_ptr().add(slot + 40) as *const f64).read_unaligned();
            assert!((magnitude - 4.5).abs() < 1e-12);
        }
        assert_eq!(arena.header_u32(OFF_EVENT_COUNT), 2);
    }

    /// `sync_event_count` republishes the pending count from the two indices, so
    /// a ring that still holds events from an earlier flush does not look empty.
    #[test]
    fn sync_event_count_reports_the_pending_count() {
        let arena = Arena::new(spec(), 0, 0, 4, 0).expect("arena creation failed");
        arena.push_collision_event(true, 1, 2, false, false);
        arena.push_collision_event(true, 3, 4, false, false);
        // Pretend the host consumed one event: the count must follow the indices.
        arena.reset_event_ring();
        arena.push_collision_event(true, 5, 6, false, false);
        arena.set_header_u32(OFF_EVENT_COUNT, 99);
        arena.sync_event_count();
        assert_eq!(arena.header_u32(OFF_EVENT_COUNT), 1);
    }

    /// A zero-capacity ring never reads or writes a slot: the counters still
    /// have to behave (no division by zero, no write into the next region).
    #[test]
    fn a_zero_capacity_ring_is_inert() {
        let arena = Arena::new(spec(), 0, 0, 0, 0).expect("arena creation failed");
        assert!(arena.drain_commands().is_empty());
        arena.push_collision_event(true, 1, 2, false, false);
        assert_eq!(arena.dropped_events(), 1);
        assert_eq!(arena.max_events(), 0);
        assert_eq!(arena.max_commands(), 0);
        assert_eq!(arena.header_u32(OFF_MAX_BODIES), 0);
    }
}
