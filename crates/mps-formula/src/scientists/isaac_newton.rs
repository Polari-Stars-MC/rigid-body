//! Isaac Newton — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "isaac_newton",
    name: "Isaac Newton",
    birth_year: Some(1643),
    death_year: Some(1727),
    field_id: "mechanics",
    nationality: "British",
    contribution: "Laws of motion; universal gravitation; calculus",
    key_constants: "G",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    pub const C: f64 = crate::constants::C;
    pub const G: f64 = crate::constants::G;

    pub use crate::gravitational_models::{
        carlson_rd, carlson_rf, ellipsoid_gravity, quadrupole_from_j2,
        quadrupole_tensor_acceleration, zonal_harmonics_acceleration,
    };
    pub use crate::integrators::{
        post_newtonian_1pn, post_newtonian_2pn, post_newtonian_full, specific_angular_momentum,
        specific_energy,
    };

    /// Compute the osculating Keplerian orbital elements.
    ///
    /// Forwarded to [`crate::integrators::keplerian_elements`]. This module used
    /// to carry a byte-identical copy whose RAAN was computed as
    /// `acos(n_vec.x) / n` and therefore returned NaN for every inclined orbit.
    pub use crate::integrators::keplerian_elements;

    /// Forwarded to [`crate::scientists::carl_friedrich_gauss::formulas::normalized_legendre`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::carl_friedrich_gauss::formulas::normalized_legendre;

    /// Compute gravitational acceleration from a spherical-harmonic field.
    ///
    /// V(r,θ,λ) = (μ/r) · Σ_{n=0}^{N} (R/r)ⁿ · Σ_{m=0}^{n} P̄ₙₘ(sin θ) · (C̄ₙₘ cos mλ + S̄ₙₘ sin mλ)
    ///
    /// The acceleration a = -∇V is computed via the Cunningham (1970) recurrence.
    ///
    /// # Arguments
    /// * `position` — body-fixed position (ECEF for Earth)
    /// * `body` — celestial body providing μ, R, C̄, S̄ coefficients
    /// * `max_degree` — maximum degree to use (≤ body.max_degree)
    ///
    /// # Returns
    /// * `Vec3` — acceleration vector (m/s²) in body-fixed frame
    ///
    /// Forwarded to [`crate::gravitational_models::spherical_harmonics_acceleration`].
    ///
    /// The copy previously kept here dropped the monopole term, so it returned
    /// accelerations missing the leading `-μ/r²` contribution. The disciplines
    /// re-export now resolves to the canonical implementation.
    pub use crate::gravitational_models::spherical_harmonics_acceleration;

    /// Newton's second law: force from mass and acceleration, `F = m·a`.
    ///
    /// Both `mass` and `acceleration` must be finite and strictly positive
    /// (zero mass is not physical for a rigid body). Returns `None` for
    /// non-finite or non-positive input.
    pub fn newton_second_law(mass: f64, acceleration: f64) -> Option<f64> {
        if !mass.is_finite() || mass <= 0.0 || !acceleration.is_finite() {
            return None;
        }
        Some(mass * acceleration)
    }

    /// Newton's law of universal gravitation between two point masses:
    /// `F = G·m₁·m₂ / r²`.
    ///
    /// `r` is the centre-to-centre distance. Returns `None` for non-finite,
    /// non-positive `mass1`/`mass2` or for `r ≤ 0` (collapsed distance would
    /// give a non-finite force). Uses the module `G` constant.
    pub fn gravitational_force(mass1: f64, mass2: f64, distance: f64) -> Option<f64> {
        if !mass1.is_finite()
            || mass1 <= 0.0
            || !mass2.is_finite()
            || mass2 <= 0.0
            || !distance.is_finite()
            || distance <= 0.0
        {
            return None;
        }
        Some(G * mass1 * mass2 / (distance * distance))
    }

    /// Centripetal force required to keep a mass `m` on a circular path of
    /// radius `r` at speed `v`: `F = m·v² / r`.
    ///
    /// Returns `None` for non-finite or non-positive `mass`/`radius` and
    /// non-finite `speed`.
    pub fn centripetal_force(mass: f64, speed: f64, radius: f64) -> Option<f64> {
        if !mass.is_finite()
            || mass <= 0.0
            || !speed.is_finite()
            || !radius.is_finite()
            || radius <= 0.0
        {
            return None;
        }
        Some(mass * speed * speed / radius)
    }

    /// Impulse delivered by a force changing momentum: `J = m·Δv`.
    ///
    /// `delta_v` is the change in speed (signed). Returns `None` for
    /// non-finite or non-positive `mass` or non-finite `delta_v`.
    pub fn impulse_momentum(mass: f64, delta_v: f64) -> Option<f64> {
        if !mass.is_finite() || mass <= 0.0 || !delta_v.is_finite() {
            return None;
        }
        Some(mass * delta_v)
    }

    /// Free-fall time from rest through distance `height` near a body of
    /// surface gravity `g`: `t = √(2·h / g)`.
    ///
    /// Returns `None` for non-finite or non-positive `height`/`gravity`.
    pub fn free_fall_time(height: f64, gravity: f64) -> Option<f64> {
        if !height.is_finite() || height <= 0.0 || !gravity.is_finite() || gravity <= 0.0 {
            return None;
        }
        Some((2.0 * height / gravity).sqrt())
    }
}
