//! Erwin Schrödinger — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "erwin_schrodinger",
    name: "Erwin Schrödinger",
    birth_year: Some(1887),
    death_year: Some(1961),
    field_id: "quantum_mechanics",
    nationality: "Austrian",
    contribution: "Schrödinger equation; wave mechanics",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    const PI: f64 = std::f64::consts::PI;
    pub const PLANCK: f64 = crate::constants::H_PLANCK;
    pub const REDUCED_PLANCK: f64 = crate::constants::H_BAR;

    pub use crate::quantum::{
        angular_momentum_squared, coherent_state_alpha, coherent_state_photon_probability,
        free_particle_energy, free_particle_wave_function, infinite_well_probability_density,
        spherical_harmonic_real, time_evolution_phase,
    };
    /// De Broglie wavelength: λ = h / p = h / (m·v).
    /// Shared with other quantum-mechanics founders; defined once in
    /// `crate::scientists::other::formulas`.
    pub use crate::scientists::other::formulas::de_broglie_wavelength;

    /// Infinite square well energy levels: E_n = n^2 * pi^2 * hbar^2 / (2 * m * L^2)
    pub fn infinite_well_energy(quantum_number: u32, mass: f64, well_width: f64) -> Option<f64> {
        if quantum_number == 0
            || !mass.is_finite()
            || mass <= 0.0
            || !well_width.is_finite()
            || well_width <= 0.0
        {
            return None;
        }
        let n = quantum_number as f64;
        Some(
            n * n * PI * PI * REDUCED_PLANCK * REDUCED_PLANCK
                / (2.0 * mass * well_width * well_width),
        )
    }

    /// Infinite square well wave function at position x: psi_n(x) = sqrt(2/L) * sin(n*pi*x/L)
    pub fn infinite_well_wave_function(
        quantum_number: u32,
        well_width: f64,
        x: f64,
    ) -> Option<f64> {
        if quantum_number == 0
            || !well_width.is_finite()
            || well_width <= 0.0
            || !x.is_finite()
            || x < 0.0
            || x > well_width
        {
            return None;
        }
        let n = quantum_number as f64;
        Some((2.0 / well_width).sqrt() * (n * PI * x / well_width).sin())
    }

    /// Quantum harmonic oscillator energy levels (Schrödinger equation solution):
    /// `E_n = ħ·ω·(n + ½)`.
    ///
    /// `quantum_number` is a non-negative integer; `angular_frequency` is ω.
    /// Returns `None` for non-finite or non-positive `angular_frequency`.
    pub fn harmonic_oscillator_energy(quantum_number: u32, angular_frequency: f64) -> Option<f64> {
        if !angular_frequency.is_finite() || angular_frequency <= 0.0 {
            return None;
        }
        let n = quantum_number as f64;
        Some(REDUCED_PLANCK * angular_frequency * (n + 0.5))
    }

    /// Probability current density for a 1-D wavefunction ψ = ψ_R + i·ψ_I:
    /// `j = (ħ / m) · (ψ_R · ∂ψ_I/∂x − ψ_I · ∂ψ_R/∂x)`.
    ///
    /// `grad_psi_real`/`grad_psi_imag` are the spatial derivatives of the real
    /// and imaginary parts. Returns `None` for non-finite or non-positive `mass`.
    pub fn probability_current(
        psi_real: f64,
        psi_imag: f64,
        grad_psi_real: f64,
        grad_psi_imag: f64,
        mass: f64,
    ) -> Option<f64> {
        if !psi_real.is_finite()
            || !psi_imag.is_finite()
            || !grad_psi_real.is_finite()
            || !grad_psi_imag.is_finite()
            || !mass.is_finite()
            || mass <= 0.0
        {
            return None;
        }
        Some((REDUCED_PLANCK / mass) * (psi_real * grad_psi_imag - psi_imag * grad_psi_real))
    }
}
