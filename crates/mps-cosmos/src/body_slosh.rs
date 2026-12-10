//! Single-axis slosh torque applied as an angular impulse.
//!
//! The scalar comes from [`mps_formula::spaceflight::slosh_torque`]. This module
//! writes that torque onto one rigid body and does not advance the pendulum angle.

use rapier3d::prelude::{RigidBodyHandle, Vector};

use crate::world::CosmosWorld;

/// Apply one slosh restoring torque about `axis` and leave the pendulum angle unchanged.
///
/// The scalar torque is [`mps_formula::spaceflight::slosh_torque`]. `None` from that
/// call returns `false` and writes nothing. `axis` is normalized; a zero-length axis
/// returns `false`. The impulse is the unit axis times torque times `dt`, passed to
/// [`CosmosWorld::apply_torque_impulse`].
///
/// `dt <= 0` or a non-finite `dt` returns `false` without writing the rigid body.
/// This is a single-axis torque. It does not advance the pendulum angle.
pub fn apply_slosh_torque(
    world: &mut CosmosWorld,
    handle: RigidBodyHandle,
    pendulum_mass: f64,
    length: f64,
    angle: f64,
    gravity: f64,
    axis: Vector,
    dt: f64,
) -> bool {
    if !dt.is_finite() || dt <= 0.0 {
        return false;
    }
    let Some(torque) =
        mps_formula::spaceflight::slosh_torque(pendulum_mass, length, angle, gravity)
    else {
        return false;
    };
    let Some(unit_axis) = axis.try_normalize() else {
        return false;
    };
    let impulse = unit_axis * torque * dt;
    world.apply_torque_impulse(handle, impulse)
}
