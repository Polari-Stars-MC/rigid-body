//! Stage separation written onto two existing rigid bodies.
//!
//! The velocity increments come from
//! [`mps_formula::spaceflight::separation_velocity_pair`]. This module does not
//! spawn a rigid body and does not change either body's mass.

use mps_formula::ffi::Vec3;
use rapier3d::prelude::{RigidBodyHandle, Vector};

use crate::world::CosmosWorld;

/// Add a separation impulse to the upper and lower stages.
///
/// Reads `body_mass` and `body_linvel` for both handles. Either missing body
/// returns `false`. The impulse is split by
/// [`mps_formula::spaceflight::separation_velocity_pair`]; `axis` is converted
/// to [`Vec3`] for that call. The two returned increments are added to the
/// velocities already read, and both sums are written with
/// [`CosmosWorld::set_body_linvel`].
///
/// Returns `false` when the formula returns `None` or either write fails.
/// Both new velocities are computed before either write. A formula rejection
/// writes nothing. This does not spawn a rigid body and does not change either
/// mass.
///
/// The two writes are separate calls. If the second `set_body_linvel` fails,
/// the first write is already committed and this function still returns
/// `false`. `CosmosWorld` has no paired velocity write, so this window is not
/// closed here.
pub fn apply_separation(
    world: &mut CosmosWorld,
    upper: RigidBodyHandle,
    lower: RigidBodyHandle,
    impulse: f64,
    axis: Vector,
) -> bool {
    let (Some(upper_mass), Some(lower_mass)) = (world.body_mass(upper), world.body_mass(lower))
    else {
        return false;
    };
    let (Some(upper_velocity), Some(lower_velocity)) =
        (world.body_linvel(upper), world.body_linvel(lower))
    else {
        return false;
    };

    let axis = Vec3 {
        x: axis.x,
        y: axis.y,
        z: axis.z,
    };
    let Some((upper_delta, lower_delta)) =
        mps_formula::spaceflight::separation_velocity_pair(impulse, upper_mass, lower_mass, axis)
    else {
        return false;
    };

    let upper_velocity = upper_velocity + Vector::new(upper_delta.x, upper_delta.y, upper_delta.z);
    let lower_velocity = lower_velocity + Vector::new(lower_delta.x, lower_delta.y, lower_delta.z);
    if !world.set_body_linvel(upper, upper_velocity) {
        return false;
    }
    world.set_body_linvel(lower, lower_velocity)
}
