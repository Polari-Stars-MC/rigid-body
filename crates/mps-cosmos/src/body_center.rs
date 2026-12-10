//! Propellant center of mass after a finite burn, as a pure query.
//!
//! There is no public center-of-mass setter, so this module does not write a
//! rigid body. It only forwards the formula-layer burn and returns the new
//! center. The velocity invariant is expressed by
//! [`velocity_after_center_shift`]: a center shift applies no external force,
//! so the center-of-mass velocity is unchanged.

use mps_formula::ffi::Vec3;
use mps_formula::spaceflight::{burn_shifts_center, center_shift_keeps_velocity};

/// New composite center after `consumed` kilograms of propellant are burned.
///
/// `full_center` is the propellant center when the tank is full. The result is
/// the shifted center of mass only; remaining propellant is discarded. Returns
/// `None` when the formula rejects the inputs. Does not write a rigid body.
pub fn propellant_center(
    dry_mass: f64,
    dry_center: Vec3,
    propellant_mass: f64,
    full_center: Vec3,
    consumed: f64,
) -> Option<Vec3> {
    burn_shifts_center(dry_mass, dry_center, propellant_mass, full_center, consumed)
        .map(|(_remaining, center)| center)
}

/// Center-of-mass velocity after a shift that applies no external force.
///
/// Returns a copy of `velocity` when every component is finite, and `None`
/// otherwise. Does not write a rigid body.
pub fn velocity_after_center_shift(velocity: Vec3) -> Option<Vec3> {
    center_shift_keeps_velocity(velocity)
}
