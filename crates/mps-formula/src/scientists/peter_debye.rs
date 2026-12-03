//! Peter Debye (1884–1966) — contribution catalogue and formula implementations.
//!
//! Dutch-American physical chemist, Nobel Prize in Chemistry 1936. Representative contributions to
//! the thermal physics of solids: the Debye model (Debye temperature θ_D, the T³ low-temperature
//! heat-capacity law), the Debye screening length and Debye–Hückel electrolyte theory. This file
//! hosts the formula implementations under his name; the original `mps-formula` domain modules
//! (`thermodynamics.rs` / `ludwig_boltzmann.rs`) only re-export them with `pub use` so the FFI /
//! ABI is unchanged. It does not touch Rapier / `WorldHandle`.
//!
//! Attribution note: `debye_heat_capacity_low_t` used to be misplaced in
//! `ludwig_boltzmann::formulas` (Boltzmann has no direct connection with that formula); after this
//! round's move to this file the old path forwards through `pub use`, with no behavioural change.
//! The Debye-screening-length calculations (`plasma_parameters` / `pl_debye_length` in `plasma.rs`)
//! are still FFI entry points tightly coupled to the plasma report structure and did not move with
//! the pure formulas — a pure-function version can be added here later if they are split out.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "peter_debye",
    name: "Peter Debye",
    birth_year: Some(1884),
    death_year: Some(1966),
    field_id: "statistical",
    nationality: "Dutch-American",
    contribution: "Debye model (heat capacity); Debye shielding; electrolytes",
    key_constants: "theta_D",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    fn finite_5(a: f64, b: f64, c: f64, d: f64, e: f64) -> bool {
        a.is_finite() && b.is_finite() && c.is_finite() && d.is_finite() && e.is_finite()
    }

    /// Debye heat capacity: C_V = 9Nk_B (T/θ_D)³ ∫₀^{θ_D/T} x⁴ eˣ/(eˣ-1)² dx
    /// Simplified low-T limit: C_V ≈ 12π⁴/5 Nk_B (T/θ_D)³
    pub fn debye_heat_capacity_low_t(
        temperature: f64,
        debye_temperature: f64,
        n_atoms: f64,
    ) -> Option<f64> {
        if !finite_5(temperature, debye_temperature, n_atoms, 0.0, 0.0)
            || temperature <= 0.0
            || debye_temperature <= 0.0
            || n_atoms <= 0.0
        {
            return None;
        }
        let r = 8.314462618;
        let ratio = temperature / debye_temperature;
        Some(12.0 * std::f64::consts::PI.powi(4) / 5.0 * n_atoms * r * ratio.powi(3))
    }

    /// Debye shielding length: λ_D = √(ε₀ k_B T / (n e²))
    /// For a plasma with electron density `n`, temperature `T`, returns Debye length in meters.
    /// `epsilon0` = vacuum permittivity (F/m), `k_B` = Boltzmann constant, `e` = elementary charge.
    pub fn debye_shielding_length(
        temperature: f64,
        electron_density: f64,
        epsilon0: f64,
        k_b: f64,
        e: f64,
    ) -> Option<f64> {
        if !finite_5(temperature, electron_density, epsilon0, k_b, e)
            || temperature <= 0.0
            || electron_density <= 0.0
            || epsilon0 <= 0.0
            || k_b <= 0.0
            || e <= 0.0
        {
            return None;
        }
        Some((epsilon0 * k_b * temperature / (electron_density * e * e)).sqrt())
    }
}
