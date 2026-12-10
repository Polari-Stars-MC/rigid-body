//! Apply one blast impulse as a linear-velocity increment.
//!
//! The scalar speed change comes from [`mps_formula::disasters::blast_delta_v`].
//! This module does not model occlusion and does not change the body's mass.

use rapier3d::prelude::{RigidBodyHandle, Vector};

use crate::world::CosmosWorld;

/// Add `impulse / mass` along `normal` to the body's linear velocity.
///
/// `normal` is normalized before it is used. A zero-length or non-finite
/// `normal` returns `false` and writes nothing. A negative, non-finite, or
/// otherwise rejected impulse (see [`mps_formula::disasters::blast_delta_v`])
/// also returns `false` and leaves the velocity unchanged. An unknown handle
/// returns `false`.
///
/// Occlusion is not handled. The body's mass is not changed.
pub fn apply_blast_impulse(
    world: &mut CosmosWorld,
    handle: RigidBodyHandle,
    impulse: f64,
    normal: Vector,
) -> bool {
    let Some(direction) = normal.try_normalize() else {
        return false;
    };
    if !direction.x.is_finite() || !direction.y.is_finite() || !direction.z.is_finite() {
        return false;
    }
    let Some(mass) = world.body_mass(handle) else {
        return false;
    };
    let Some(velocity) = world.body_linvel(handle) else {
        return false;
    };
    let Some(delta_v) = mps_formula::disasters::blast_delta_v(impulse, mass) else {
        return false;
    };
    world.set_body_linvel(handle, velocity + direction * delta_v)
}
