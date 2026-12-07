//! Edwin Hubble — contribution catalogue and formula implementations.
//!
//! Hubble's law (cosmic expansion) is the representative formula. It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "edwin_hubble",
    name: "Edwin Hubble",
    birth_year: Some(1889),
    death_year: Some(1953),
    field_id: "astro",
    nationality: "American",
    contribution: "Hubble's law, expanding universe",
    key_constants: "v = H₀·d",
};

/// Formula implementations under this scientist's name.
pub mod formulas {
    use crate::math::{finite_non_negative, finite_positive};

    /// Recessional velocity from Hubble's law, given the Hubble constant `h0`
    /// (km/s/Mpc) and proper distance `d` (Mpc):
    ///
    /// ```text
    /// v = H₀ · d   (km/s)
    /// ```
    ///
    /// Parameter order is **`(hubble_constant, distance)`**, the same as
    /// `astrophysics::hubble_velocity` and the reverse of
    /// `relativity::hubble_recession_velocity(distance, hubble_constant)`.
    pub fn hubble_velocity(hubble_constant: f64, distance: f64) -> Option<f64> {
        if !finite_non_negative(hubble_constant) || !finite_non_negative(distance) {
            return None;
        }
        Some(hubble_constant * distance)
    }

    /// Hubble constant inferred from a measured recessional velocity `v` and
    /// distance `d`: `H₀ = v / d`.
    pub fn hubble_constant(recessional_velocity: f64, distance: f64) -> Option<f64> {
        if !finite_non_negative(recessional_velocity) || !finite_positive(distance) {
            return None;
        }
        Some(recessional_velocity / distance)
    }
}
