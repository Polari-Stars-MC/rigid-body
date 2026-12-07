//! Charles-Augustin de Coulomb — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "charles_augustin_de_coulomb",
    name: "Charles-Augustin de Coulomb",
    birth_year: Some(1736),
    death_year: Some(1806),
    field_id: "electromagnetism",
    nationality: "French",
    contribution: "Coulomb's law; electrostatics; friction",
    key_constants: "k_e",
};

/// Formula implementations under this scientist's name (migrated from the domain modules).
pub mod formulas {
    use crate::math::*;

    /// `k_e = 1/(4πε₀)` (N·m²·C⁻²). CODATA 2018 via
    /// [`crate::constants::K_COULOMB`]; this site used to carry the CODATA 2014
    /// value `8.987 551 787 368 176e9`.
    const COULOMB_K: f64 = crate::constants::K_COULOMB;

    /// Coulomb force between two point charges q1 and q2 separated by `r`:
    /// `F = k_e · q1 · q2 / r²`. Sign encodes attraction/repulsion: same sign
    /// gives positive (repulsive) F.
    #[allow(dead_code)]
    pub fn coulomb_force_charges(q1: f64, q2: f64, separation: f64) -> Option<f64> {
        if !q1.is_finite() || !q2.is_finite() || !finite_positive(separation) {
            return None;
        }
        Some(COULOMB_K * q1 * q2 / (separation * separation))
    }

    /// Coulomb force between two magnetic poles of strengths p1 and p2 (magnetic
    /// Coulomb's law in SI): `F = (μ0 / 4π) · p1 · p2 / r²`.
    #[allow(dead_code)]
    pub fn coulomb_force_magnet_poles(pole1: f64, pole2: f64, separation: f64) -> Option<f64> {
        if !pole1.is_finite() || !pole2.is_finite() || !finite_positive(separation) {
            return None;
        }
        let pi = std::f64::consts::PI;
        const MU0: f64 = crate::constants::MU_0;
        Some(MU0 / (4.0 * pi) * pole1 * pole2 / (separation * separation))
    }

    /// Coulomb friction force `F = μ · N` for kinetic (sliding) friction.
    /// Returns a magnitude; sign is set by velocity elsewhere.
    #[allow(dead_code)]
    pub fn coulomb_friction(friction_coefficient: f64, normal_force: f64) -> Option<f64> {
        if !finite_non_negative(friction_coefficient) || !finite_non_negative(normal_force) {
            return None;
        }
        Some(friction_coefficient * normal_force)
    }

    /// Rolling-resistance torque on a wheel of radius `R` with normal load
    /// `N` and coefficient of rolling resistance `c_rr`:
    /// `τ = F_roll · R = c_rr · N · R`.
    #[allow(dead_code)]
    pub fn rolling_resistance_torque(
        rolling_coefficient: f64,
        normal_force: f64,
        radius: f64,
    ) -> Option<f64> {
        if !finite_non_negative(rolling_coefficient)
            || !finite_non_negative(normal_force)
            || !finite_non_negative(radius)
        {
            return None;
        }
        Some(rolling_coefficient * normal_force * radius)
    }
}
