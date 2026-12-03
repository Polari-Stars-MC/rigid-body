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
    /// PID step-size controller for adaptive integration.
    ///
    /// Based on the Gustafsson/Söderlind algorithm used in ODE solvers like
    /// DOPRI8 and CVODE.
    ///
    /// Given the current step size `dt`, the local error estimate `err`,
    /// and the desired tolerance `tol`, returns a recommended `dt_next`.
    ///
    /// The PID gains `kI`, `kP`, `kD` are pre-tuned for orbital mechanics:
    ///   kI = 0.3/order, kP = 0.6/order, kD = 0.0/order
    pub fn adaptive_step_size(dt: f64, err: f64, tolerance: f64, order: u32) -> f64 {
        if err <= 0.0 || tolerance <= 0.0 {
            return dt;
        }

        // Safety factors
        let safety = 0.9;
        let min_scale = 0.2;
        let max_scale = 5.0;

        let ord = order as f64;

        // Classic step-size controller: dt_new = safety · dt · (tol/err)^{1/(order+1)}
        let scale = safety * (tolerance / err).powf(1.0 / (ord + 1.0));
        let scale = scale.clamp(min_scale, max_scale);

        dt * scale
    }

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
