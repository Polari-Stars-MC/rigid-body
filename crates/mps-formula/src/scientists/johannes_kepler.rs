//! Johannes Kepler — catalogue record and the formulas attributed to him.
//!
//! The algorithm lives in its topical module; this file keeps only the
//! [`ScientistRecord`] metadata plus `pub use` forwards, so the documented path
//! `mps_formula::scientists::johannes_kepler::formulas::keplerian_elements`
//! stays valid without a second implementation to keep in sync.

use super::ScientistRecord;

/// Catalogue record for this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "johannes_kepler",
    name: "Johannes Kepler",
    birth_year: Some(1571),
    death_year: Some(1630),
    field_id: "astro",
    nationality: "German",
    contribution: "Kepler's laws of planetary motion",
    key_constants: "",
};

/// Formulas attributed to this scientist.
pub mod formulas {
    /// Compute the osculating Keplerian orbital elements.
    ///
    /// Forwarded to [`crate::integrators::keplerian_elements`]; the copy that
    /// lived here computed RAAN as `acos(n_vec.x) / n` and therefore returned
    /// NaN for every inclined orbit.
    pub use crate::integrators::keplerian_elements;

    /// Kepler's third law (scalar): `T² = 4π² a³ / (GM)`.
    ///
    /// Returns the orbital period `T` for a semi-major axis `a` and a central
    /// mass `M`, or `None` for non-finite / non-positive inputs and for a period
    /// that is not representable as a finite `f64`.
    pub fn kepler_period(semi_major_axis: f64, mass: f64) -> Option<f64> {
        if !semi_major_axis.is_finite()
            || !mass.is_finite()
            || semi_major_axis <= 0.0
            || mass <= 0.0
        {
            return None;
        }
        const G: f64 = crate::constants::G;
        let period = 2.0 * std::f64::consts::PI * (semi_major_axis.powi(3) / (G * mass)).sqrt();
        if !period.is_finite() {
            return None;
        }
        Some(period)
    }
}
