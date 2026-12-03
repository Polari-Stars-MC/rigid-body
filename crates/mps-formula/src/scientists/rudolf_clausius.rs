//! Rudolf Clausius — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "rudolf_clausius",
    name: "Rudolf Clausius",
    birth_year: Some(1822),
    death_year: Some(1888),
    field_id: "statistical",
    nationality: "German",
    contribution: "Second law of thermodynamics; entropy",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    /// Forwarded to [`crate::scientists::ludwig_boltzmann::formulas::clausius_clapeyron_pressure`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::ludwig_boltzmann::formulas::clausius_clapeyron_pressure;

    /// Clausius entropy change: ΔS = Q_rev / T
    /// For a reversible heat transfer at constant temperature.
    pub fn clausius_entropy_change(heat_rev: f64, temperature: f64) -> Option<f64> {
        if !heat_rev.is_finite() || !temperature.is_finite() || temperature <= 0.0 {
            return None;
        }
        Some(heat_rev / temperature)
    }
}
