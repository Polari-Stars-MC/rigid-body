//! Joseph-Louis Lagrange — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "joseph_louis_lagrange",
    name: "Joseph-Louis Lagrange",
    birth_year: Some(1736),
    death_year: Some(1813),
    field_id: "mechanics",
    nationality: "French",
    contribution: "Lagrangian mechanics; celestial perturbation theory",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    pub use crate::integrators::adaptive_step_size;
    /// Check if the current step size is adequate for the error tolerance.
    ///
    /// Returns `true` if the step should be accepted.
    pub fn step_accepted(err: f64, tolerance: f64) -> bool {
        err <= tolerance
    }

    /// Forwarded to [`crate::scientists::isaac_newton::formulas::carlson_rf`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::isaac_newton::formulas::carlson_rf;

    /// Forwarded to [`crate::scientists::isaac_newton::formulas::carlson_rd`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::isaac_newton::formulas::carlson_rd;
}
