//! William Thomson (Lord Kelvin) — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "lord_kelvin",
    name: "William Thomson (Lord Kelvin)",
    birth_year: Some(1824),
    death_year: Some(1907),
    field_id: "statistical",
    nationality: "British",
    contribution: "Absolute temperature scale; thermodynamics",
    key_constants: "kelvin",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    /// Forwarded to [`crate::scientists::joseph_fourier::formulas::prandtl_number`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::joseph_fourier::formulas::prandtl_number;

    /// Convert Kelvin to Celsius: °C = K - 273.15
    pub fn kelvin_to_celsius(kelvin: f64) -> Option<f64> {
        if !kelvin.is_finite() || kelvin < 0.0 {
            return None;
        }
        Some(kelvin - 273.15)
    }

    /// Convert Celsius to Kelvin: K = °C + 273.15
    pub fn celsius_to_kelvin(celsius: f64) -> Option<f64> {
        if !celsius.is_finite() {
            return None;
        }
        Some(celsius + 273.15)
    }
}
