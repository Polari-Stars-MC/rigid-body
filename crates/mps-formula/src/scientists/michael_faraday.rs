//! Michael Faraday — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "michael_faraday",
    name: "Michael Faraday",
    birth_year: Some(1791),
    death_year: Some(1867),
    field_id: "electromagnetism",
    nationality: "British",
    contribution: "Electromagnetic induction; field concept",
    key_constants: "farad",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    /// Forwarded to [`crate::scientists::james_clerk_maxwell::formulas::faraday_rotation`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::james_clerk_maxwell::formulas::faraday_rotation;

    /// Faraday's law of induction: EMF = -dΦ/dt
    /// For a uniform rate of flux change: |EMF| = flux_rate
    pub fn faraday_induction_emf(flux_rate: f64) -> Option<f64> {
        if !flux_rate.is_finite() {
            return None;
        }
        Some(flux_rate.abs())
    }
}
