//! One frozen re-entry temperature step read from a rigid body's mass.
//!
//! There is no ablation, so this does not write the mass. It also does not
//! write the velocity. The heat is not stored on the rigid body; the caller
//! keeps the returned temperature.

use crate::world::CosmosWorld;
use rapier3d::prelude::RigidBodyHandle;

/// Lumped temperature after one frozen re-entry heat step (K).
///
/// Reads [`CosmosWorld::body_mass`] and passes that mass to
/// [`mps_formula::spaceflight::reentry_state_step`]. Returns the new
/// temperature from that step.
///
/// There is no ablation, so the mass is not written. This function does not
/// call [`CosmosWorld::set_body_mass`] and does not change the velocity.
/// Returns `None` when the handle is unknown, or when
/// [`mps_formula::spaceflight::reentry_state_step`] returns `None`.
pub fn reentry_temperature(
    world: &CosmosWorld,
    handle: RigidBodyHandle,
    density: f64,
    speed: f64,
    nose_radius: f64,
    dt: f64,
    area: f64,
    heat_capacity: f64,
    temperature: f64,
) -> Option<f64> {
    let mass = world.body_mass(handle)?;
    let (next_temperature, _mass) = mps_formula::spaceflight::reentry_state_step(
        density,
        speed,
        nose_radius,
        dt,
        area,
        heat_capacity,
        temperature,
        mass,
    )?;
    Some(next_temperature)
}
