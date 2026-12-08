//! Command-protocol parity between the two shared arenas.
//!
//! The command table has exactly one definition: `mps-arena`'s. `mps-core` and
//! `mps-cosmos` each *re-export* it (they may not depend on each other, but both
//! depend on the shared crate), so there are no two copies of the protocol to
//! keep in step any more — what is left to guard is the numbers each crate
//! *publishes* to its own C header, which `mps-cosmos` still restates in a
//! private `c_abi` module because cbindgen cannot follow a re-export.
//!
//! The reason it has to be a guard and not just documentation: the same host
//! writer is supposed to drive either arena. Two numberings that drift apart do
//! not fail — they execute a *different* command, silently. That is exactly how
//! the pre-v3 state behaved (`SetPose` = 2 in mps-core, `SetVelocity` = 2 in
//! mps-cosmos).

#![cfg(test)]

use mps_core::rapier::shared_arena as core;
use mps_cosmos::arena as cos;

/// Every command number, by name, in both crates.
#[test]
fn command_numbering_matches() {
    macro_rules! same {
        ($($variant:ident),* $(,)?) => {$(
            assert_eq!(
                core::CommandType::$variant as u32,
                cos::CommandType::$variant as u32,
                concat!(
                    "command ", stringify!($variant),
                    " has a different number in mps-core and mps-cosmos; one host writer \
                     would then execute a different command depending on the arena"
                )
            );
        )*};
    }
    same!(
        AddForce,
        AddTorque,
        SetVelocity,
        SetPose,
        ApplyImpulse,
        ApplyTorqueImpulse,
        WakeUp,
        Sleep,
        SetRotation,
        SetGravityScale,
        SetLinearDamping,
        SetAngularDamping,
        AddForceAtPoint,
        SetRotationAxisAngle,
        SetAngularVelocity,
        ApplyImpulseAtPoint,
    );
    assert_eq!(core::CommandType::MAX, cos::CommandType::MAX);
    assert_eq!(core::CommandType::MAX, 15);
}

/// Slot geometry: the bytes a host writes must land on the same field in both
/// arenas, otherwise a v3 slot written for one ring is misead by the other.
#[test]
fn slot_geometry_matches() {
    assert_eq!(
        core::MPS_CORE_CMD_SLOT_STRIDE,
        cos::MPS_COSMOS_CMD_SLOT_STRIDE
    );
    assert_eq!(core::MPS_CORE_CMD_SLOT_STRIDE, 64);
    assert_eq!(core::MPS_CORE_CMD_OFF_TYPE, cos::MPS_COSMOS_CMD_OFF_TYPE);
    assert_eq!(core::MPS_CORE_CMD_OFF_BODY, cos::MPS_COSMOS_CMD_OFF_BODY);
    assert_eq!(core::MPS_CORE_CMD_OFF_ARG0, cos::MPS_COSMOS_CMD_OFF_ARG0);
    assert_eq!(
        core::MPS_CORE_CMD_ARG_STRIDE,
        cos::MPS_COSMOS_CMD_ARG_STRIDE
    );
    assert_eq!(core::MPS_CORE_CMD_ARG_COUNT, cos::MPS_COSMOS_CMD_ARG_COUNT);
    // Both arenas share the 128-byte *regional* header — the words a host reads
    // to find the body slots, the command ring and the rejected-command counter.
    // They deliberately do **not** share the header *size* any more: `mps-core`
    // publishes 176 bytes, and `mps-cosmos` keeps 128 and publishes none of the
    // extra words (its joint and body-cold capacities and strides are 0, so those
    // regions occupy no bytes, and its host keeps the legacy `base = 128`).
    //
    // The 48 extra bytes are 128 + 32 (v4: frame_generation, joint_count,
    // joint_slot_stride, joint_slots, body_slots) + 12 (v5: body_cold_slots and
    // body_cold_slot_stride) rounded up to 176.
    const REGIONAL_HEADER_BYTES: usize = 128;
    assert_eq!(cos::MPS_COSMOS_HEADER_SIZE, REGIONAL_HEADER_BYTES);
    assert_eq!(
        core::MPS_CORE_HEADER_SIZE,
        REGIONAL_HEADER_BYTES + 48,
        "the core header grew by the v4 frame-bearing words and the v5 body-cold words"
    );
    // Every word below the regional header is at the same offset in both.
    for (core_offset, cosmos_offset) in [
        (mps_arena::header::OFF_CMD_REJECTED, cos::OFF_CMD_REJECTED),
        (mps_arena::header::OFF_FLAGS, cos::OFF_FLAGS),
        (mps_arena::header::OFF_BODY_COUNT, cos::OFF_BODY_COUNT),
        (mps_arena::header::OFF_CMD_WRITE, cos::OFF_CMD_WRITE),
        (mps_arena::header::OFF_CMD_RING, cos::OFF_CMD_RING),
    ] {
        assert_eq!(
            core_offset, cosmos_offset,
            "a shared header word must sit at the same offset in both arenas"
        );
    }
}

/// The handshake a host performs before writing its first command.
#[test]
fn protocol_declaration_matches() {
    assert_eq!(
        core::MPS_CMD_PROTOCOL_VERSION,
        cos::MPS_COSMOS_CMD_PROTOCOL_VERSION
    );
    assert_eq!(
        core::MPS_CMD_HOST_PROTOCOL_SHIFT,
        cos::MPS_COSMOS_CMD_HOST_PROTOCOL_SHIFT
    );
    assert_eq!(core::MPS_CMD_PROTOCOL_VERSION, 3);
    // Both headers keep the declaration in the `flags` word at offset 12 and the
    // rejected-command counter at offset 124.
    assert_eq!(core::MPS_CORE_CMD_REJECTED_OFFSET, 124);
    assert_eq!(cos::OFF_CMD_REJECTED, 124);
    assert_eq!(cos::OFF_FLAGS, 12);
}

/// Argument arity per command, so "carries a quaternion" cannot drift apart.
#[test]
fn argument_arities_match() {
    macro_rules! arity {
        ($($variant:ident => $count:expr),* $(,)?) => {$(
            assert_eq!(
                core::CommandType::$variant.arg_count(),
                cos::CommandType::$variant.arg_count(),
                concat!("argument count mismatch for ", stringify!($variant))
            );
            assert_eq!(
                core::CommandType::$variant.arg_count(),
                $count,
                concat!("pinned argument count changed for ", stringify!($variant))
            );
        )*};
    }
    arity!(
        AddForce => 3,
        AddTorque => 3,
        SetVelocity => 3,
        SetPose => 7,
        ApplyImpulse => 3,
        ApplyTorqueImpulse => 3,
        WakeUp => 0,
        Sleep => 0,
        SetRotation => 4,
        SetGravityScale => 1,
        SetLinearDamping => 1,
        SetAngularDamping => 1,
        AddForceAtPoint => 6,
        SetRotationAxisAngle => 3,
        SetAngularVelocity => 3,
        ApplyImpulseAtPoint => 6,
    );
}

/// The command table is closed: an unknown number is decodable as `None` in both
/// crates, which is what turns "unknown command" into an error instead of a
/// silent `_ => {}`.
#[test]
fn the_command_table_is_closed() {
    for value in 0..=core::CommandType::MAX {
        assert!(
            core::CommandType::from_wire(value).is_some(),
            "mps-core is missing command {value}"
        );
        assert!(
            cos::CommandType::from_wire(value).is_some(),
            "mps-cosmos is missing command {value}"
        );
    }
    let beyond = core::CommandType::MAX + 1;
    assert!(core::CommandType::from_wire(beyond).is_none());
    assert!(cos::CommandType::from_wire(beyond).is_none());
}

/// The quaternion tolerance is the boundary between "a rotation" and "an
/// axis-angle vector someone wrote into the rotation slot"; it must not differ.
#[test]
fn quaternion_tolerance_matches() {
    assert_eq!(core::QUAT_NORM_TOLERANCE, cos::QUAT_NORM_TOLERANCE);
}
