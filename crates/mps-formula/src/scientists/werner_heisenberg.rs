//! Werner Heisenberg — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "werner_heisenberg",
    name: "Werner Heisenberg",
    birth_year: Some(1901),
    death_year: Some(1976),
    field_id: "quantum_mechanics",
    nationality: "German",
    contribution: "Uncertainty principle; matrix mechanics",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    pub const REDUCED_PLANCK: f64 = crate::constants::H_BAR;

    /// Heisenberg uncertainty principle check: Delta_x * Delta_p >= hbar/2
    pub fn heisenberg_uncertainty_satisfied(delta_x: f64, delta_p: f64) -> Option<bool> {
        if !delta_x.is_finite() || delta_x < 0.0 || !delta_p.is_finite() || delta_p < 0.0 {
            return None;
        }
        Some(delta_x * delta_p >= REDUCED_PLANCK / 2.0 - 1.0e-15)
    }

    /// Minimum uncertainty product: hbar/2
    pub fn minimum_uncertainty_product() -> f64 {
        REDUCED_PLANCK / 2.0
    }

    // ----- Heisenberg's own additional relations -----

    /// Minimum momentum uncertainty given a position uncertainty Δx, from the
    /// Heisenberg relation `Δx·Δp ≥ ħ/2`: `Δp_min = ħ / (2·Δx)`.
    ///
    /// Returns `None` for non-finite or non-positive `delta_x`.
    pub fn uncertainty_momentum(delta_x: f64) -> Option<f64> {
        if !delta_x.is_finite() || delta_x <= 0.0 {
            return None;
        }
        Some(REDUCED_PLANCK / (2.0 * delta_x))
    }

    /// Minimum energy uncertainty given a time uncertainty Δt, from the
    /// energy–time uncertainty relation `ΔE·Δt ≥ ħ/2`: `ΔE_min = ħ / (2·Δt)`.
    ///
    /// Returns `None` for non-finite or non-positive `delta_t`.
    pub fn uncertainty_energy_time(delta_t: f64) -> Option<f64> {
        if !delta_t.is_finite() || delta_t <= 0.0 {
            return None;
        }
        Some(REDUCED_PLANCK / (2.0 * delta_t))
    }
}
