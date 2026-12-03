//! Hans Christian Ørsted — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "hans_christian_orsted",
    name: "Hans Christian Ørsted",
    birth_year: Some(1777),
    death_year: Some(1851),
    field_id: "electromagnetism",
    nationality: "Danish",
    contribution: "Magnetic effect of electric current",
    key_constants: "B",
};

/// Formula implementations under this scientist's name (migrated from the domain modules).
pub mod formulas {
    use crate::math::*;

    const MU0: f64 = crate::constants::MU_0;

    /// Magnetic field around a long straight current `I` (Ørsted observation,
    /// SI form): `B = μ0 · I / (2π · r)`.
    #[allow(dead_code)]
    pub fn magnetic_field_straight_current(current: f64, distance: f64) -> Option<f64> {
        if !current.is_finite() || !finite_positive(distance) {
            return None;
        }
        let pi = std::f64::consts::PI;
        Some(MU0 * current / (2.0 * pi * distance))
    }

    /// Magnetic (Lorentz) force on a moving charge q with velocity v moving
    /// perpendicular to a uniform magnetic field B: `F = q · v · B`.
    /// (Perpendicular case; general θ handled by caller via `|sin θ|`.)
    #[allow(dead_code)]
    pub fn magnetic_force_on_moving_charge(
        charge: f64,
        velocity: f64,
        magnetic_field: f64,
    ) -> Option<f64> {
        if !charge.is_finite() || !finite_non_negative(velocity) || !magnetic_field.is_finite() {
            return None;
        }
        Some(charge.abs() * velocity * magnetic_field.abs())
    }

    /// Torque on a magnetic dipole `m` of moment in a uniform field `B` when
    /// their angle is θ: `τ = m · B · sin θ`. Callers pass `m`, `B`, and the
    /// precomputed `sin_theta` for stability.
    #[allow(dead_code)]
    pub fn magnetic_dipole_torque(
        magnetic_moment: f64,
        magnetic_field: f64,
        sin_theta: f64,
    ) -> Option<f64> {
        if !finite_non_negative(magnetic_moment)
            || !finite_non_negative(magnetic_field)
            || !(0.0..=1.0).contains(&sin_theta)
        {
            return None;
        }
        Some(magnetic_moment * magnetic_field * sin_theta)
    }

    /// Precession (Larmor) angular frequency of a magnetic moment in field `B`:
    /// `ω = γ · B`, where `γ` is the gyromagnetic ratio.
    #[allow(dead_code)]
    pub fn orbit_precession_magnetic(gyromagnetic_ratio: f64, magnetic_field: f64) -> Option<f64> {
        if !gyromagnetic_ratio.is_finite() || !magnetic_field.is_finite() {
            return None;
        }
        Some(gyromagnetic_ratio.abs() * magnetic_field.abs())
    }
}
