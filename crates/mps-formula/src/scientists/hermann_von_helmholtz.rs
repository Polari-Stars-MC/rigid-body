//! Hermann von Helmholtz (1821–1894) — contribution catalogue and formula implementations.
//!
//! German physicist and physiologist, one of the early proponents of the conservation of energy
//! (1847, "On the Conservation of Force") and one of the founders of thermodynamics. The Helmholtz
//! free energy F = U − TS (the criterion for spontaneity of an isothermal-isochoric process) is
//! named after him. This file hosts the formula implementations under his name; the original
//! `mps-formula` domain modules (`thermodynamics.rs` / `ludwig_boltzmann.rs`) only re-export them
//! with `pub use`, so the FFI / ABI is unchanged. It does not touch Rapier / `WorldHandle`.
//!
//! Attribution note: `helmholtz_free_energy` used to be misplaced in
//! `ludwig_boltzmann::formulas` (Boltzmann's work is related to this free-energy criterion, but the
//! concept is named after Helmholtz, 1882); after this round's move to this file the old path
//! forwards through `pub use`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "hermann_von_helmholtz",
    name: "Hermann von Helmholtz",
    birth_year: Some(1821),
    death_year: Some(1894),
    field_id: "statistical",
    nationality: "German",
    contribution: "Energy conservation; Helmholtz free energy; thermodynamics",
    key_constants: "F=U-TS",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    fn finite_5(a: f64, b: f64, c: f64, d: f64, e: f64) -> bool {
        a.is_finite() && b.is_finite() && c.is_finite() && d.is_finite() && e.is_finite()
    }

    /// Helmholtz free energy: F = U - TS
    /// The spontaneity criterion for an isothermal-isochoric process. `temperature` must be ≥ 0 (absolute zero or above).
    pub fn helmholtz_free_energy(
        internal_energy: f64,
        temperature: f64,
        entropy: f64,
    ) -> Option<f64> {
        if !finite_5(internal_energy, temperature, entropy, 0.0, 0.0) || temperature < 0.0 {
            return None;
        }
        Some(internal_energy - temperature * entropy)
    }

    /// Magnetic field at the center of a Helmholtz coil pair:
    /// B = (μ₀ * N * I * R²) / (R² + (d/2)²)^(3/2)
    /// where d = R (ideal Helmholtz spacing), so B = (8/5)^(3/2) * μ₀ * N * I / R
    pub fn helmholtz_coil_field(current: f64, turns: f64, radius: f64) -> Option<f64> {
        if !current.is_finite()
            || !turns.is_finite()
            || !radius.is_finite()
            || radius <= 0.0
            || turns <= 0.0
        {
            return None;
        }
        const MU0: f64 = crate::constants::MU_0;
        // ideal Helmholtz: separation = radius, field at center:
        // B = (8/5)^(3/2) * μ₀ * N * I / R
        let factor = (8.0_f64 / 5.0_f64).powf(1.5);
        Some(factor * MU0 * turns * current / radius)
    }
}
