//! Orbit diagnostics - derive orbital elements, energy and angular momentum from rigid-body state.
//!
//! Read-only API that reuses `mps_formula::spaceflight::state_to_elements` and
//! the pure computation helpers of `mps_formula::integrators`. The `Body` argument is
//! passed as translation/velocity vectors, avoiding coupling to the `RigidBody` lifetime.

use mps_formula::ffi::OrbitalElements;
use mps_formula::integrators::{specific_angular_momentum, specific_energy};
use mps_formula::spaceflight::{self, hohmann_transfer};
use rapier3d::prelude::Vector;

/// Instantaneous position/velocity slice of a rigid body, used for orbit diagnostics.
#[derive(Clone, Copy, Debug, Default)]
pub struct BodyState {
    pub position: Vector,
    pub velocity: Vector,
}

impl BodyState {
    pub fn new(position: Vector, velocity: Vector) -> Self {
        Self { position, velocity }
    }

    fn to_ffi(self) -> mps_formula::ffi::StateVector {
        mps_formula::ffi::StateVector {
            position: mps_formula::ffi::Vec3 {
                x: self.position.x,
                y: self.position.y,
                z: self.position.z,
            },
            velocity: mps_formula::ffi::Vec3 {
                x: self.velocity.x,
                y: self.velocity.y,
                z: self.velocity.z,
            },
        }
    }
}

/// Compute the instantaneous osculating orbital elements. Returns `None` when the orbit is degenerate (radial or no central mass).
pub fn elements_of(state: BodyState, central_gm: f64) -> Option<OrbitalElements> {
    spaceflight::state_to_elements(state.to_ffi(), central_gm)
}

/// Specific mechanical energy `E = ½v² - GM/r`. <0 bound, =0 parabolic, >0 hyperbolic.
pub fn energy_of(state: BodyState, central_gm: f64) -> f64 {
    specific_energy(to_ffi(state.position), to_ffi(state.velocity), central_gm)
}

/// Specific angular momentum `h = r × v`.
pub fn angular_momentum_of(state: BodyState) -> Vector {
    let h = specific_angular_momentum(to_ffi(state.position), to_ffi(state.velocity));
    Vector::new(h.x, h.y, h.z)
}

/// Height above the equator (the equator is assumed to be the xy plane, positive z points north).
pub fn height_above_equator(state: BodyState, body_radius: f64) -> f64 {
    state.position.length() - body_radius
}

fn to_ffi(v: Vector) -> mps_formula::ffi::Vec3 {
    mps_formula::ffi::Vec3 {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}

/// In-frame velocity after the departure burn of a coplanar Hohmann transfer.
///
/// `velocity` is the ship's current in-frame velocity and is treated as the
/// tangential direction. The departure delta-v comes from
/// [`hohmann_transfer`]; this function does not re-derive it. The burn is
/// applied along the current velocity, so a zero or non-finite velocity returns
/// `None` instead of inventing a direction. A non-finite or non-positive `mu`,
/// `radius1`, or `radius2` likewise returns `None`.
///
/// The result is `velocity + unit(velocity) * delta_v1`. Nothing is written
/// back onto a rigid body; the caller applies the velocity with the existing
/// `set_velocity`. This does not detect periapsis or schedule the burn.
pub fn hohmann_departure_velocity(
    mu: f64,
    radius1: f64,
    radius2: f64,
    velocity: Vector,
) -> Option<Vector> {
    let speed = velocity.length();
    if !speed.is_finite() || speed == 0.0 {
        return None;
    }
    let transfer = hohmann_transfer(mu, radius1, radius2)?;
    if !transfer.delta_v1.is_finite() {
        return None;
    }
    let direction = velocity / speed;
    let next = velocity + direction * transfer.delta_v1;
    if !next.x.is_finite() || !next.y.is_finite() || !next.z.is_finite() {
        return None;
    }
    Some(next)
}
