//! Carl Friedrich Gauss — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "carl_friedrich_gauss",
    name: "Carl Friedrich Gauss",
    birth_year: Some(1777),
    death_year: Some(1855),
    field_id: "mathphys",
    nationality: "German",
    contribution: "Gauss's law; least squares; Gaussian units",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    pub use crate::gravitational_models::normalized_legendre;
    /// Gauss's law: electric flux through a closed surface = Q_enclosed / ε₀
    // NOTE: diverges from `scientists/james_clerk_maxwell.rs`: this form takes ε₀
    // as a parameter while the Maxwell copy hard-codes it. Both accept either sign
    // of `charge` (a negative charge gives a negative flux). Not merged: the
    // signatures differ.
    pub fn gauss_law_electric_flux(charge: f64, epsilon0: f64) -> Option<f64> {
        if !charge.is_finite() || !epsilon0.is_finite() || epsilon0 <= 0.0 {
            return None;
        }
        Some(charge / epsilon0)
    }
}
