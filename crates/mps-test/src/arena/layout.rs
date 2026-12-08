//! Mirror of `mps-arena/src/layout.rs` — the command-ring wire format.
//!
//! These tests pin the encode/decode pair a host depends on: the byte layout a
//! host writes into a command slot, and the [`Command`] the engine reads back
//! out of it. A change to either half that is not a change to both fails here
//! before a host can silently execute a different command.

#[cfg(test)]
mod tests {
    use mps_arena::header::{OFF_CMD_RING, OFF_CMD_SLOT_STRIDE, OFF_CMD_WRITE};
    use mps_arena::layout::{CMD_ARG_STRIDE, CMD_OFF_ARG0, CMD_OFF_BODY, CMD_OFF_TYPE};
    use mps_arena::{ArenaSpec, CMD_ARG_COUNT, Command, CommandType, QUAT_NORM_TOLERANCE};

    /// The wire parameters this mirror pins.
    ///
    /// The values are the ones `mps-core` supplies today. The segment size is
    /// the shipped 1 GiB, so every arena here is a single mapping and the tests
    /// may address it through `as_ptr()` — exactly like a host that maps one
    /// buffer.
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

    /// A host-side command writer: write one slot at `slot` and bump `cmd_write`.
    ///
    /// This is what the Java (or `Unsafe`) side of the protocol does, byte by
    /// byte, so the test drives the wire format rather than a Rust shortcut.
    fn host_write_command(arena: &mps_arena::Arena, slot: u32, kind: u32, body: u32, args: &[f64]) {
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
        arena.set_header_u32(OFF_CMD_WRITE, slot + 1);
    }

    /// Every variant, its wire number and the arguments it consumes.
    const TABLE: [(CommandType, u32, usize); 16] = [
        (CommandType::AddForce, 0, 3),
        (CommandType::AddTorque, 1, 3),
        (CommandType::SetVelocity, 2, 3),
        (CommandType::SetPose, 3, 7),
        (CommandType::ApplyImpulse, 4, 3),
        (CommandType::ApplyTorqueImpulse, 5, 3),
        (CommandType::WakeUp, 6, 0),
        (CommandType::Sleep, 7, 0),
        (CommandType::SetRotation, 8, 4),
        (CommandType::SetGravityScale, 9, 1),
        (CommandType::SetLinearDamping, 10, 1),
        (CommandType::SetAngularDamping, 11, 1),
        (CommandType::AddForceAtPoint, 12, 6),
        (CommandType::SetRotationAxisAngle, 13, 3),
        (CommandType::SetAngularVelocity, 14, 3),
        (CommandType::ApplyImpulseAtPoint, 15, 6),
    ];

    /// One encode/decode round trip per command variant, through real bytes.
    #[test]
    fn every_command_variant_survives_encode_and_decode() {
        let arena = mps_arena::Arena::new(spec(), 0, 0, 0, 16).expect("arena creation failed");
        let args = [1.0f64, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0];

        for (index, (kind, number, arity)) in TABLE.iter().enumerate() {
            host_write_command(&arena, 0, *number, index as u32 + 7, &args);

            let commands = arena.drain_commands();
            assert_eq!(commands.len(), 1, "{} did not decode", kind_name(*kind));

            let command = &commands[0];
            assert_eq!(command.cmd_type, *number, "{kind:?} lost its wire number");
            assert_eq!(
                command.body_index,
                index as u32 + 7,
                "{kind:?} lost its body index"
            );
            assert_eq!(command.kind(), Some(*kind), "{kind:?} did not decode");
            assert_eq!(
                kind.arg_count(),
                *arity,
                "{kind:?} changed its argument arity"
            );
            assert_eq!(
                &command.args[..*arity],
                &args[..*arity],
                "{kind:?} lost an argument"
            );
        }
    }

    /// A short name for a command, so an assertion failure names the variant.
    fn kind_name(kind: CommandType) -> String {
        format!("{kind:?}")
    }

    /// A command slot carries exactly [`CMD_ARG_COUNT`] `f64` arguments, at the
    /// documented offsets of a 64-byte slot.
    #[test]
    fn the_slot_geometry_is_the_published_one() {
        assert_eq!(CMD_ARG_COUNT, 7);
        assert_eq!(CMD_OFF_TYPE, 0);
        assert_eq!(CMD_OFF_BODY, 4);
        assert_eq!(CMD_OFF_ARG0, 8);
        assert_eq!(CMD_ARG_STRIDE, 8);
        assert_eq!(CMD_OFF_ARG0 + CMD_ARG_COUNT * CMD_ARG_STRIDE, 64);
        assert_eq!(spec().cmd_slot_stride as usize, 64);

        let arena = mps_arena::Arena::new(spec(), 0, 0, 0, 4).expect("arena creation failed");
        assert_eq!(
            arena.header_u32(OFF_CMD_SLOT_STRIDE) as usize,
            spec().cmd_slot_stride as usize,
            "the header must publish the stride a host indexes with"
        );
    }

    /// The helper accessors a payload crate uses to unpack a drained command.
    #[test]
    fn command_vectors_and_quaternions_unpack_in_wire_order() {
        let command = Command {
            cmd_type: CommandType::SetPose as u32,
            body_index: 3,
            args: [1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0],
        };
        assert_eq!(command.vec_at(0), [1.0, 2.0, 3.0]);
        assert_eq!(command.quat_at(3), [0.0, 0.0, 0.0, 1.0]);
        assert_eq!(command.kind(), Some(CommandType::SetPose));
    }

    /// The command table is closed: 0..=15 decode, anything above does not.
    #[test]
    fn the_command_table_is_closed() {
        assert_eq!(CommandType::MAX, 15);
        for value in 0..=CommandType::MAX {
            assert!(
                CommandType::from_wire(value).is_some(),
                "command {value} has no decoder arm"
            );
        }
        assert!(CommandType::from_wire(CommandType::MAX + 1).is_none());
        assert_eq!(TABLE.len() as u32, CommandType::MAX + 1);
        for (index, (kind, number, _)) in TABLE.iter().enumerate() {
            assert_eq!(CommandType::from_wire(*number), Some(*kind));
            assert_eq!(
                *kind as u32, index as u32,
                "table row {index} is out of order"
            );
        }
    }

    /// The quaternion tolerance is the boundary between "a rotation" and an
    /// axis-angle vector someone wrote into the rotation slot.
    #[test]
    fn the_quaternion_tolerance_is_the_published_one() {
        assert_eq!(QUAT_NORM_TOLERANCE, 1e-3);
        let unit = [0.0f64, 0.0, 0.0, 1.0];
        let norm = unit.iter().map(|v| v * v).sum::<f64>().sqrt();
        assert!((norm - 1.0).abs() <= QUAT_NORM_TOLERANCE);
        // A protocol-v2 axis-angle vector (here: 90 degrees about z) is not a
        // unit quaternion and must stay outside the tolerance.
        let axis_angle = [0.0f64, 0.0, std::f64::consts::FRAC_PI_2, 0.0];
        let norm = axis_angle.iter().map(|v| v * v).sum::<f64>().sqrt();
        assert!((norm - 1.0).abs() > QUAT_NORM_TOLERANCE);
    }

    /// The spec is what makes the same machinery serve two arenas: a different
    /// magic, version and stride must reach the header unchanged.
    #[test]
    fn a_different_spec_produces_a_different_arena() {
        let mut other = spec();
        other.magic = 0x434F534D_4152454E;
        other.version = 5;
        other.body_slot_stride = 256;

        let arena = mps_arena::Arena::new(other, 4, 0, 0, 4).expect("arena creation failed");
        assert_eq!(arena.header_u64(0), 0x434F534D_4152454E);
        assert_eq!(arena.header_u32(8), 5);
        assert_eq!(arena.header_u32(48), 256);
        // 176-byte header + 4 body slots + 4 handle entries + the force-law
        // block (32×32 + 40 + 64) + the 4-slot command ring + the joint region
        // (16 384 records × 128 bytes) + the body cold region (4 records × 64).
        assert_eq!(
            arena.size(),
            176 + 4 * 256 + 4 * 8 + 32 * 32 + 40 + 64 + 4 * 64 + 16_384 * 128 + 4 * 64
        );
        assert_eq!(arena.spec(), other);
    }
}
