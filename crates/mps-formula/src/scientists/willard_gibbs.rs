//! J. Willard Gibbs (1839–1903) — contribution catalogue and formula implementations.
//!
//! American physical chemist, one of the founders of statistical mechanics and chemical
//! thermodynamics. The Gibbs free energy G = H − TS = U + PV − TS (the criterion for spontaneity of
//! an isothermal-isobaric process) is named after him; from 1873 his papers such as "Graphical
//! Methods in the Thermodynamics of Fluids" systematically introduced enthalpy H = U + PV and the
//! Gibbs free energy. This file hosts the formula implementations under his name; the original
//! `mps-formula` domain modules (`thermodynamics.rs` / `ludwig_boltzmann.rs`) only re-export them
//! with `pub use`, so the FFI / ABI is unchanged. It does not touch Rapier / `WorldHandle`.
//!
//! Attribution note: `gibbs_free_energy` and `enthalpy` used to be misplaced in
//! `ludwig_boltzmann::formulas`; after this round's move to this file the old path forwards through
//! `pub use`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "willard_gibbs",
    name: "J. Willard Gibbs",
    birth_year: Some(1839),
    death_year: Some(1903),
    field_id: "statistical",
    nationality: "American",
    contribution: "Gibbs free energy; enthalpy; statistical mechanics foundations",
    key_constants: "G=H-TS",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    fn finite_5(a: f64, b: f64, c: f64, d: f64, e: f64) -> bool {
        a.is_finite() && b.is_finite() && c.is_finite() && d.is_finite() && e.is_finite()
    }

    /// Enthalpy: H = U + PV
    /// The isobaric heat function Gibbs introduced systematically in 1873; later generations named it "enthalpy" in the 20th century.
    pub fn enthalpy(internal_energy: f64, pressure: f64, volume: f64) -> Option<f64> {
        if !finite_5(internal_energy, pressure, volume, 0.0, 0.0) {
            return None;
        }
        Some(internal_energy + pressure * volume)
    }

    /// Gibbs free energy: G = H - TS = U + PV - TS
    /// The spontaneity criterion for an isothermal-isobaric process; `temperature` must be ≥ 0.
    pub fn gibbs_free_energy(
        internal_energy: f64,
        pressure: f64,
        volume: f64,
        temperature: f64,
        entropy: f64,
    ) -> Option<f64> {
        if !finite_5(internal_energy, pressure, volume, temperature, entropy) || temperature < 0.0 {
            return None;
        }
        Some(internal_energy + pressure * volume - temperature * entropy)
    }

    /// Gibbs phase rule: F = C - P + 2
    /// C = number of components, P = number of phases, F = degrees of freedom.
    pub fn gibbs_phase_rule(components: u32, phases: u32) -> Option<i32> {
        if components == 0 || phases == 0 {
            return None;
        }
        let f = components as i32 - phases as i32 + 2;
        if f < 0 {
            return None;
        }
        Some(f)
    }
}
