//! Satyendra Nath Bose — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain module only
//! re-exports them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "satyendra_nath_bose",
    name: "Satyendra Nath Bose",
    birth_year: Some(1894),
    death_year: Some(1974),
    field_id: "quantum_mechanics",
    nationality: "Indian",
    contribution: "Bose-Einstein statistics",
    key_constants: "n_B(E)",
};

/// Formula implementations under this scientist's name (migrated from the domain modules).
pub mod formulas {
    use crate::math::*;

    const BOLTZMANN_K: f64 = crate::constants::K_B;
    const PLANCK_HBAR: f64 = crate::constants::H_BAR;

    /// Bose-Einstein occupation number per mode: `n_B(E) = 1 / (exp((E − μ)/kT) − 1)`.
    /// Returns `None` when `(E − μ) ≤ 0` (compressible ground-mode divergence
    /// in the ideal-gas treatment) or when any argument is non-finite.
    #[allow(dead_code)]
    pub fn bose_einstein_distribution(
        energy: f64,
        chemical_potential: f64,
        temperature: f64,
    ) -> Option<f64> {
        if !energy.is_finite() || !chemical_potential.is_finite() || !finite_positive(temperature) {
            return None;
        }
        let x = (energy - chemical_potential) / (BOLTZMANN_K * temperature);
        if x <= 0.0 {
            return None;
        }
        let denom = x.exp() - 1.0;
        if denom <= 0.0 {
            return None;
        }
        Some(1.0 / denom)
    }

    /// Bose-Einstein condensation (BEC) critical temperature for an ideal 3D
    /// Bose gas of number density `n` and mass `m`:
    /// `T_c = (2πℏ² / m·k) · (n / ζ(3/2))^(2/3)`, with `ζ(3/2) ≈ 2.6124`.
    #[allow(dead_code)]
    pub fn bose_einstein_critical_temperature(number_density: f64, mass: f64) -> Option<f64> {
        if !finite_positive(number_density) || !finite_positive(mass) {
            return None;
        }
        let pi = std::f64::consts::PI;
        let zeta_3halves = 2.612_375_348_685_488;
        let pref = 2.0 * pi * PLANCK_HBAR * PLANCK_HBAR / (mass * BOLTZMANN_K);
        Some(pref * (number_density / zeta_3halves).powf(2.0 / 3.0))
    }

    /// Bose number density at temperature `T` and chemical potential `μ = 0`
    /// (saturated equilibrium phase): `n = (ζ(3/2) / λ_T³)` with the thermal
    /// de Broglie wavelength `λ_T = h / sqrt(2π·m·kT)`.
    #[allow(dead_code)]
    pub fn bose_number_density(temperature: f64, mass: f64) -> Option<f64> {
        if !finite_positive(temperature) || !finite_positive(mass) {
            return None;
        }
        let pi = std::f64::consts::PI;
        let planck_h = 2.0 * pi * PLANCK_HBAR;
        let lambda_t = planck_h / (2.0 * pi * mass * BOLTZMANN_K * temperature).sqrt();
        Some(2.612_375_348_685_488 / lambda_t.powi(3))
    }

    /// Phonon (acoustic mode) thermal de Broglie wavelength at temperature `T`
    /// for a phonon mode of effective mass `m_eff` (or pseudo-particle sound
    /// wavepacket model): `λ_ph = h / sqrt(2π · m_eff · kT)`.
    #[allow(dead_code)]
    pub fn phonon_thermal_wavelength(temperature: f64, effective_mass: f64) -> Option<f64> {
        if !finite_positive(temperature) || !finite_positive(effective_mass) {
            return None;
        }
        let pi = std::f64::consts::PI;
        let planck_h = 2.0 * pi * PLANCK_HBAR;
        Some(planck_h / (2.0 * pi * effective_mass * BOLTZMANN_K * temperature).sqrt())
    }
}
