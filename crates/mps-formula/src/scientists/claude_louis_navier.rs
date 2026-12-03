//! Claude-Louis Navier — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "claude_louis_navier",
    name: "Claude-Louis Navier",
    birth_year: Some(1785),
    death_year: Some(1836),
    field_id: "fluid",
    nationality: "French",
    contribution: "Navier-Stokes momentum equation (viscous flow)",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    fn finite_5(a: f64, b: f64, c: f64, d: f64, e: f64) -> bool {
        a.is_finite() && b.is_finite() && c.is_finite() && d.is_finite() && e.is_finite()
    }

    /// KH instability growth rate for two inviscid fluids with velocity shear.
    pub fn kelvin_helmholtz_growth_rate(
        k: f64,
        rho1: f64,
        rho2: f64,
        v1: f64,
        v2: f64,
    ) -> Option<f64> {
        if !finite_5(k, rho1, rho2, v1, v2) || k <= 0.0 || rho1 <= 0.0 || rho2 <= 0.0 {
            return None;
        }
        let dv = v1 - v2;
        Some(k * (rho1 * rho2).sqrt() * dv.abs() / (rho1 + rho2))
    }

    /// RT instability growth rate: ω = sqrt(At · g · k)
    pub fn rayleigh_taylor_growth_rate(atuood_number: f64, gravity: f64, k: f64) -> Option<f64> {
        if !atuood_number.is_finite()
            || atuood_number < 0.0
            || !gravity.is_finite()
            || gravity < 0.0
            || !k.is_finite()
            || k <= 0.0
        {
            return None;
        }
        Some((atuood_number * gravity * k).sqrt())
    }

    /// Atwood number: At = (ρ₂ - ρ₁)/(ρ₂ + ρ₁)
    pub fn atwood_number(density_heavy: f64, density_light: f64) -> Option<f64> {
        if !density_heavy.is_finite()
            || density_heavy < 0.0
            || !density_light.is_finite()
            || density_light < 0.0
        {
            return None;
        }
        let sum = density_heavy + density_light;
        if sum <= 0.0 {
            return None;
        }
        Some((density_heavy - density_light) / sum)
    }

    /// Minor loss pressure drop: ΔP = K · ½ρV²
    pub fn minor_loss_pressure_drop(
        loss_coefficient: f64,
        density: f64,
        velocity: f64,
    ) -> Option<f64> {
        if !loss_coefficient.is_finite()
            || loss_coefficient < 0.0
            || !density.is_finite()
            || density < 0.0
            || !velocity.is_finite()
            || velocity < 0.0
        {
            return None;
        }
        Some(loss_coefficient * 0.5 * density * velocity * velocity)
    }

    /// Joukowsky pressure surge: ΔP = ρ · c · ΔV
    pub fn water_hammer_pressure_surge(
        density: f64,
        wave_speed: f64,
        velocity_change: f64,
    ) -> Option<f64> {
        if !density.is_finite()
            || density <= 0.0
            || !wave_speed.is_finite()
            || wave_speed <= 0.0
            || !velocity_change.is_finite()
        {
            return None;
        }
        Some(density * wave_speed * velocity_change.abs())
    }
}
