//! Reaction-control torque for a single rigid body.
//!
//! The host supplies a torque (N·m) and a timestep (s). This module turns that
//! into an angular impulse and hands it to [`CosmosWorld::apply_torque_impulse`],
//! which lets rapier update the angular velocity through the body's inverse
//! inertia. There is no public principal-inertia getter, so this path never
//! reads one. Linear velocity is left untouched.

use crate::world::CosmosWorld;
use rapier3d::prelude::{RigidBodyHandle, Vector};

/// Apply an RCS torque for `dt` seconds.
///
/// The angular impulse is `torque * dt` (N·m·s). Rapier then changes the
/// angular velocity with the body's inverse inertia. This function does not
/// read a principal-inertia tensor (no public getter exists) and does not
/// change the linear velocity.
///
/// Returns `false` without calling [`CosmosWorld::apply_torque_impulse`] when
/// `dt` is non-positive or non-finite, or when any torque component is
/// non-finite. An unknown `handle` is forwarded as the `false` that
/// `apply_torque_impulse` already returns.
pub fn apply_rcs_torque(
    world: &mut CosmosWorld,
    handle: RigidBodyHandle,
    torque: Vector,
    dt: f64,
) -> bool {
    if !(dt.is_finite() && dt > 0.0) {
        return false;
    }
    if !torque.x.is_finite() || !torque.y.is_finite() || !torque.z.is_finite() {
        return false;
    }
    world.apply_torque_impulse(handle, torque * dt)
}
