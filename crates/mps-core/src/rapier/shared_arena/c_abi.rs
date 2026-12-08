//! `shared_arena::c_abi` — the declarations that `include/rigid_body.h` publishes.
//!
//! # Why this module exists at all
//!
//! The command protocol is owned by [`mps_arena`]: its `CommandType` is the
//! single table both arenas use, and this crate re-exports it.  cbindgen parses
//! *source text* and does not follow a re-export out of another crate, so a
//! `pub use mps_arena::CommandType;` alone would silently drop `enum
//! CommandType`, `#define CMD_ARG_COUNT` and `#define QUAT_NORM_TOLERANCE` from
//! the published header — a byte-for-byte ABI break for every C host.
//!
//! So the three C-visible wire declarations are restated here, in the same
//! source order and with the same documentation as before the extraction, and
//! [`super`] pins every one of them to the canonical `mps-arena` value with a
//! compile-time assertion.  The mirror is a *declaration*, not a second
//! implementation: it has no behaviour, nothing in this crate calls it, and it
//! is unreachable as a Rust path (this module is private).
//!
//! Change the wire format in `mps-arena`, and the pin in `super` fails the
//! build; add a command there and the missing arm shows up as a `non-exhaustive
//! patterns` error in [`super::payload`].  Neither can land silently.

/// Number of `f64` arguments carried by one command slot.
pub const CMD_ARG_COUNT: usize = 7;

/// Commands the shared command ring understands (protocol v3).
///
/// The same numbering and the same argument layout are used by `mps-cosmos`'s
/// arena; `mps-test`'s parity guard fails when the two drift apart.
///
/// Every command takes the target body as `body_index` (an arena index) and
/// wakes the body on apply.  A command whose `body_index` is out of range, or
/// whose arguments are non-finite, is rejected with `ERR_NOT_FOUND` /
/// `ERR_INVALID_ARGUMENT` and counted; it is never approximated.
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandType {
    /// `a0..a2` = force (N) applied at the centre of mass.
    AddForce = 0,
    /// `a0..a2` = torque (N·m).
    AddTorque = 1,
    /// `a0..a2` = linear velocity (m/s).
    SetVelocity = 2,
    /// `a0..a2` = position, `a3..a6` = rotation as a unit quaternion
    /// `(x, y, z, w)`.
    ///
    /// An all-zero quaternion is the v2-compatible sentinel for "keep the
    /// current rotation"; any other value must be unit-length within
    /// [`QUAT_NORM_TOLERANCE`] or the command is rejected.
    SetPose = 3,
    /// `a0..a2` = impulse (N·s) applied at the centre of mass.
    ApplyImpulse = 4,
    /// `a0..a2` = angular impulse (N·m·s).
    ApplyTorqueImpulse = 5,
    /// Wake the body.  No arguments.
    WakeUp = 6,
    /// Put the body to sleep.  No arguments.
    Sleep = 7,
    /// `a0..a3` = rotation as a unit quaternion `(x, y, z, w)`.
    ///
    /// Protocol v2 read these three arguments as an axis-angle vector; that
    /// form now has its own number ([`CommandType::SetRotationAxisAngle`]), so a
    /// host still writing axis-angle here is rejected instead of being
    /// reinterpreted.
    SetRotation = 8,
    /// `a0` = gravity scale.  Finite; negative values (inverted gravity) are
    /// allowed.
    SetGravityScale = 9,
    /// `a0` = linear damping.  Must be finite and non-negative.
    SetLinearDamping = 10,
    /// `a0` = angular damping.  Must be finite and non-negative.
    SetAngularDamping = 11,
    /// `a0..a2` = force (N), `a3..a5` = application point in world
    /// coordinates.  The torque about the centre of mass is derived by the
    /// engine, exactly like `rigid_body_add_force_at_point`.
    AddForceAtPoint = 12,
    /// `a0..a2` = rotation axis scaled by the angle in radians (magnitude =
    /// angle).  A vector of magnitude ~0 sets the identity rotation; it is not
    /// a no-op.
    SetRotationAxisAngle = 13,
    /// `a0..a2` = angular velocity (rad/s).
    SetAngularVelocity = 14,
    /// `a0..a2` = impulse (N·s), `a3..a5` = application point in world
    /// coordinates.
    ApplyImpulseAtPoint = 15,
}

impl CommandType {
    /// Highest command number this build understands.
    pub const MAX: u32 = CommandType::ApplyImpulseAtPoint as u32;
}

/// Tolerance on `|‖q‖ − 1|` for a quaternion received over the command ring.
///
/// The ring is untrusted cross-process input, so a quaternion that is not
/// already unit-length is rejected instead of being normalised: normalising
/// would silently accept an axis-angle vector (the protocol-v2 meaning of
/// `SetRotation`) and turn it into a completely different orientation.
pub const QUAT_NORM_TOLERANCE: f64 = 1e-3;

const _: () = {
    // The mirror is only honest while it says exactly what `mps-arena` says, so
    // every published number is compared with the canonical one at build time.
    // Renumber a command there and this fails here, in the commit that did it.
    const PUBLISHED: [u32; 16] = [
        CommandType::AddForce as u32,
        CommandType::AddTorque as u32,
        CommandType::SetVelocity as u32,
        CommandType::SetPose as u32,
        CommandType::ApplyImpulse as u32,
        CommandType::ApplyTorqueImpulse as u32,
        CommandType::WakeUp as u32,
        CommandType::Sleep as u32,
        CommandType::SetRotation as u32,
        CommandType::SetGravityScale as u32,
        CommandType::SetLinearDamping as u32,
        CommandType::SetAngularDamping as u32,
        CommandType::AddForceAtPoint as u32,
        CommandType::SetRotationAxisAngle as u32,
        CommandType::SetAngularVelocity as u32,
        CommandType::ApplyImpulseAtPoint as u32,
    ];
    const CANONICAL: [u32; 16] = [
        mps_arena::CommandType::AddForce as u32,
        mps_arena::CommandType::AddTorque as u32,
        mps_arena::CommandType::SetVelocity as u32,
        mps_arena::CommandType::SetPose as u32,
        mps_arena::CommandType::ApplyImpulse as u32,
        mps_arena::CommandType::ApplyTorqueImpulse as u32,
        mps_arena::CommandType::WakeUp as u32,
        mps_arena::CommandType::Sleep as u32,
        mps_arena::CommandType::SetRotation as u32,
        mps_arena::CommandType::SetGravityScale as u32,
        mps_arena::CommandType::SetLinearDamping as u32,
        mps_arena::CommandType::SetAngularDamping as u32,
        mps_arena::CommandType::AddForceAtPoint as u32,
        mps_arena::CommandType::SetRotationAxisAngle as u32,
        mps_arena::CommandType::SetAngularVelocity as u32,
        mps_arena::CommandType::ApplyImpulseAtPoint as u32,
    ];
    let mut index = 0;
    while index < PUBLISHED.len() {
        assert!(PUBLISHED[index] == CANONICAL[index]);
        index += 1;
    }
    assert!(CommandType::MAX == mps_arena::CommandType::MAX);
    assert!(CMD_ARG_COUNT == mps_arena::CMD_ARG_COUNT);
    assert!(QUAT_NORM_TOLERANCE == mps_arena::QUAT_NORM_TOLERANCE);

    // The arena header: every published width and offset is pinned to the
    // canonical `mps-arena` value here, so the generated `rigid_body.h` can never
    // disagree with the writer behind it. The frame-bearing words exist only
    // because the header is wide enough to hold them — the published body-slot
    // base is the word that replaced the "the host knows the header is 128"
    // assumption, and v5 appended the two body-cold words after it.
    assert!(super::MPS_CORE_HEADER_SIZE == mps_arena::header::FRAME_HEADER_BYTES);
    assert!(super::MPS_CORE_HEADER_SIZE >= mps_arena::header::REGION_HEADER_BYTES);
    assert!(mps_arena::header::OFF_FRAME_GENERATION == mps_arena::header::REGION_HEADER_BYTES);
    assert!(mps_arena::header::OFF_JOINT_COUNT == 136);
    assert!(mps_arena::header::OFF_JOINT_SLOT_STRIDE == 140);
    assert!(mps_arena::header::OFF_JOINT_SLOTS == 144);
    assert!(mps_arena::header::OFF_BODY_SLOTS == 152);
    assert!(mps_arena::header::OFF_JOINT_SLOTS + 8 == mps_arena::header::OFF_BODY_SLOTS);
    // v5: the two body-cold words close the record, and the record is 176 bytes.
    assert!(mps_arena::header::OFF_BODY_SLOTS + 8 == mps_arena::header::OFF_BODY_COLD_SLOTS);
    assert!(
        mps_arena::header::OFF_BODY_COLD_SLOTS + 8 == mps_arena::header::OFF_BODY_COLD_SLOT_STRIDE
    );
    assert!(mps_arena::header::OFF_BODY_COLD_SLOTS == 160);
    assert!(mps_arena::header::OFF_BODY_COLD_SLOT_STRIDE == 168);
    assert!(
        mps_arena::header::OFF_BODY_COLD_SLOT_STRIDE + 4 <= mps_arena::header::FRAME_HEADER_BYTES
    );
    assert!(mps_arena::header::FRAME_HEADER_BYTES == 176);
    assert!(super::MPS_CORE_HEADER_SIZE == 176);
    // The joint record is one published stride, and its field table is frozen:
    // a record that no longer adds up would make a host read the next record's
    // first word as this record's reserved tail.
    assert!(super::MPS_CORE_JOINT_SLOT_STRIDE as usize == mps_arena::header::JOINT_SLOT_BYTES);
    assert!(mps_arena::header::JOINT_SLOT_BYTES == 128);
    assert!(mps_arena::header::OFF_JOINT_GENERATION == 0);
    assert!(mps_arena::header::OFF_JOINT_HANDLE == 8);
    assert!(mps_arena::header::OFF_JOINT_KIND == 16);
    assert!(mps_arena::header::OFF_JOINT_FLAGS == 20);
    assert!(mps_arena::header::OFF_JOINT_BODY1 == 24);
    assert!(mps_arena::header::OFF_JOINT_BODY2 == 32);
    assert!(mps_arena::header::OFF_JOINT_ANCHOR1 == 40);
    assert!(mps_arena::header::OFF_JOINT_ANCHOR2 == 64);
    assert!(mps_arena::header::OFF_JOINT_IMPULSE == 88);
    assert!(mps_arena::header::OFF_JOINT_DOF_COUNT == 112);
    assert!(mps_arena::header::OFF_JOINT_RESERVED == 116);
    assert!(mps_arena::header::OFF_JOINT_RESERVED + 12 == mps_arena::header::JOINT_SLOT_BYTES);
    assert!(mps_arena::header::JOINT_FLAG_ENABLED == 1);
    assert!(mps_arena::header::JOINT_FLAG_VALID == 2);
    // v5 added the rotation at the tail of the hot body slot and a separate
    // 64-byte cold record. v6 appended the flag word (and its zero reserved tail)
    // to the hot slot, which is why the published stride is 144 now. Both are
    // published strides a host multiplies by a body index, so both are pinned
    // here, field by field, against the shared writer.
    assert!(super::MPS_CORE_BODY_SLOT_STRIDE as usize == mps_arena::header::BODY_SLOT_BYTES);
    assert!(super::MPS_CORE_BODY_SLOT_STRIDE == 144);
    assert!(mps_arena::header::BODY_SLOT_FLAGS_OFFSET == 128);
    assert!(mps_arena::header::BODY_SLOT_FLAG_CHANGED == 1);
    assert!(mps_arena::header::BODY_COLD_FLAG_CHANGED == 4);
    assert!(mps_arena::header::BODY_COLD_SLOT_BYTES == 64);
    assert!(super::MPS_CORE_BODY_COLD_SLOT_STRIDE as usize == 64);
    assert!(mps_arena::header::OFF_BODY_COLD_GENERATION == 0);
    assert!(mps_arena::header::OFF_BODY_COLD_HANDLE == 8);
    assert!(mps_arena::header::OFF_BODY_COLD_MASS == 16);
    assert!(mps_arena::header::OFF_BODY_COLD_INV_MASS == 24);
    assert!(mps_arena::header::OFF_BODY_COLD_LINEAR_DAMPING == 32);
    assert!(mps_arena::header::OFF_BODY_COLD_ANGULAR_DAMPING == 40);
    assert!(mps_arena::header::OFF_BODY_COLD_GRAVITY_SCALE == 48);
    assert!(mps_arena::header::OFF_BODY_COLD_LOCKED_AXES == 56);
    assert!(mps_arena::header::OFF_BODY_COLD_FLAGS == 60);
    assert!(mps_arena::header::OFF_BODY_COLD_FLAGS + 4 == mps_arena::header::BODY_COLD_SLOT_BYTES);
    assert!(mps_arena::header::BODY_COLD_FLAG_CCD_ENABLED == 1);
    assert!(mps_arena::header::BODY_COLD_FLAG_ENABLED == 2);
    // The arena version has to say that the header grew and the hot slot widened:
    // a v4 host reading a v5 arena with its old 96/160 expectations would misplace
    // every slot and every offset behind them, and a v5 host reading a v6 arena
    // with its old 128 would read the next body's generation word as this body's
    // flags. v7 appended the collider slot's flags word (80 -> 96 bytes) and gave
    // the joint record's existing flags word a changed bit, so a v6 host would
    // read the next collider's generation word as this collider's friction.
    assert!(super::MPS_ARENA_VERSION == 7);
    assert!(super::MPS_CORE_COLLIDER_SLOT_STRIDE == 96);
    assert!(super::COLLIDER_SLOT_STRIDE == super::MPS_CORE_COLLIDER_SLOT_STRIDE);
    assert!(
        super::MPS_CORE_COLLIDER_SLOT_STRIDE as usize == mps_arena::header::COLLIDER_SLOT_BYTES
    );
    assert!(mps_arena::header::COLLIDER_SLOT_FLAGS_OFFSET == 80);
    assert!(mps_arena::header::COLLIDER_SLOT_FLAG_CHANGED == 1);
    assert!(mps_arena::header::JOINT_FLAG_CHANGED == 4);
};
