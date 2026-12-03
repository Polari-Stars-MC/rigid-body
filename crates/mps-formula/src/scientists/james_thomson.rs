//! James Thomson (1822–1892) — contribution catalogue and formula implementations.
//!
//! James Thomson, elder brother of the Northern Irish engineer William Thomson. His representative
//! engineering-thermodynamics contribution is the Joule–Thomson effect (experiments jointly with
//! J. P. Joule on the temperature change of a throttled gas).
//! This file hosts the two formula implementations of that effect; the original `mps-formula`
//! domain modules (`thermodynamics.rs` / `ludwig_boltzmann.rs`) only re-export them with `pub use`
//! so the FFI / ABI is unchanged. It does not touch Rapier / `WorldHandle`.
//!
//! Attribution note: historically the Joule–Thomson effect is attributed jointly to Joule and
//! *William* Thomson (Lord Kelvin), not to James Thomson. This project keeps the two brothers'
//! thermodynamics entries separate: James holds this formula and Lord Kelvin keeps Prandtl.
//! If these two formulas ever need to move to `lord_kelvin.rs`, only the target of the `pub use` has
//! to change.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "james_thomson",
    name: "James Thomson",
    birth_year: Some(1822),
    death_year: Some(1892),
    field_id: "statistical",
    nationality: "British",
    contribution: "Joule-Thomson effect (throttling); thermodynamics",
    key_constants: "mu_JT",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    fn finite_5(a: f64, b: f64, c: f64, d: f64, e: f64) -> bool {
        a.is_finite() && b.is_finite() && c.is_finite() && d.is_finite() && e.is_finite()
    }

    /// Joule-Thomson coefficient: μ_JT = (∂T/∂P)_H
    /// For ideal gas: μ_JT = 0. For Van der Waals: μ_JT ≈ (1/Cp)(2a/RT - b)
    pub fn joule_thomson_coefficient(cp: f64, temperature: f64, a: f64, b: f64) -> Option<f64> {
        if !finite_5(cp, temperature, a, b, 0.0) || cp <= 0.0 || temperature <= 0.0 {
            return None;
        }
        let r = 8.314462618;
        Some((2.0 * a / (r * temperature) - b) / cp)
    }

    /// Joule-Thomson inversion temperature: T_inv = 2a/(Rb)
    pub fn joule_thomson_inversion_temperature(a: f64, b: f64) -> Option<f64> {
        if !finite_5(a, b, 0.0, 0.0, 0.0) || a <= 0.0 || b <= 0.0 {
            return None;
        }
        let r = 8.314462618;
        Some(2.0 * a / (r * b))
    }

    /// Regelation: the melting point of ice falls with pressure — the Thomson (1849) relation.
    /// This is the Clausius–Clapeyron relation specialised to the solid–liquid boundary, used for
    /// the phenomenon "applying pressure lowers the melting point of ice" (the physics behind
    /// glacier sliding / the wire-through-ice experiment). James Thomson published its analytic
    /// form in 1849, and William Thomson (Lord Kelvin) confirmed it experimentally afterwards.
    /// Inputs: triple-point temperature T(K), liquid density ρ_l(kg/m³), solid density ρ_s, latent
    /// heat L(J/kg, per unit mass). Output: the rate of change of the melting point with pressure
    /// dT/dP(K/Pa).
    /// dT/dP = T · (v_l − v_s) / L = T · (1/ρ_l − 1/ρ_s) / L
    /// The phase-boundary order is "liquid minus solid": for most substances ρ_l < ρ_s, so the
    /// result is positive (pressure raises the melting point); for water ρ_l > ρ_s the result is
    /// negative — pressure lowers the freezing point, opposite to most substances, which is exactly
    /// the anomalous expansion of water that the Thomson relation predicts.
    pub fn regelation_melting_point_slope(
        temperature: f64,
        density_liquid: f64,
        density_solid: f64,
        latent_heat: f64,
    ) -> Option<f64> {
        if !finite_5(temperature, density_liquid, density_solid, latent_heat, 0.0)
            || temperature <= 0.0
            || density_liquid <= 0.0
            || density_solid <= 0.0
            || latent_heat <= 0.0
        {
            return None;
        }
        Some(temperature * (1.0 / density_liquid - 1.0 / density_solid) / latent_heat)
    }

    /// Vortex-ring kinetic energy (the Kelvin–Helmholtz vortex-ring energy approximation) — Thomson's vortex theorem.
    /// The classic vortex-ring energy proposition that James Thomson gave in 1867 (jointly with
    /// William Thomson, citing Helmholtz): for a thin vortex ring of circular cross-section with
    /// circulation Γ, density ρ, major radius R and core radius a (a << R), the kinetic energy is
    ///     E ≈ (1/2) · ρ · Γ² · R · [ln(8R / a) − 7/4]
    /// This is "Thomson's vortex theorem"'s standard estimate of the vortex-ring energy scaling,
    /// later systematised into vortex dynamics by Helmholtz. It requires R > 0, a > 0, R > a,
    /// ρ > 0, Γ > 0.
    pub fn vortex_ring_kinetic_energy(
        density: f64,
        circulation: f64,
        main_radius: f64,
        core_radius: f64,
    ) -> Option<f64> {
        if !finite_5(density, circulation, main_radius, core_radius, 0.0)
            || density <= 0.0
            || circulation <= 0.0
            || main_radius <= 0.0
            || core_radius <= 0.0
            || main_radius <= core_radius
        {
            return None;
        }
        let log_term = (8.0 * main_radius / core_radius).ln() - 7.0 / 4.0;
        if !log_term.is_finite() {
            return None;
        }
        Some(0.5 * density * circulation * circulation * main_radius * log_term)
    }
}
