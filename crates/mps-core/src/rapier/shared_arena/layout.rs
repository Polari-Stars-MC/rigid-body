//! `shared_arena::layout` submodule — `CommandType` enum.
//!
//! Split out of the original 1028-line `shared_arena.rs` per OPTIMIZATION.md
//! §N5.  The `SharedPhysicsArena` struct itself lives in [`super`] so every
//! sibling impl-block file can construct / destructure it directly.

#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandType {
    AddForce = 0,
    AddTorque = 1,
    SetPose = 2,
    SetVelocity = 3,
    ApplyImpulse = 4,
    ApplyTorqueImpulse = 5,
    WakeUp = 6,
    Sleep = 7,
    SetRotation = 8,
    SetGravityScale = 9,
    SetLinearDamping = 10,
    SetAngularDamping = 11,
    /// Rejected on the command ring: the 32-byte slot carries no application
    /// point, so the drain loop answers `ERR_UNSUPPORTED` instead of applying
    /// the force at the centre of mass (which silently dropped the torque the
    /// host asked for). Use `rigid_body_add_force_at_point`. Bringing the point
    /// into shared memory is a command-protocol v3 change (wider slot).
    AddForceAtPoint = 12,
}
