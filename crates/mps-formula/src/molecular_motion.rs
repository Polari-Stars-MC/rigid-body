//! Molecular motion: diffusion, enzyme kinetics and motor/polymer mechanics.
//!
//! The functions connect Brownian motion (Stokes-Einstein, rotational
//! diffusion and mean-squared displacement), chemical kinetics
//! (Michaelis-Menten, Arrhenius and Eyring) and single-molecule mechanics
//! (linear motor force-velocity, run length, wormlike-chain elasticity and the
//! Rouse model).
//!
//! References:
//! - A. Einstein, Ann. Phys. 322, 549 (1905).
//! - L. Michaelis and M. L. Menten, Biochem. Z. 49, 333 (1913).
//! - H. Eyring, J. Chem. Phys. 3, 107 (1935), doi:10.1063/1.1749604.
//! - K. Svoboda and S. M. Block, "Force and velocity measured for single
//!   kinesin molecules", Cell 77, 773 (1994).
//! - J. F. Marko and E. D. Siggia, "Stretching DNA", Macromolecules 28, 8759
//!   (1995), doi:10.1021/ma00128a056.
//! - P. E. Rouse, J. Chem. Phys. 21, 1272 (1953), doi:10.1063/1.1699180.

use crate::constants::{H_PLANCK, K_B, R_GAS};
use std::f64::consts::PI;

/// Stokes-Einstein translational diffusion coefficient `D = k_B T/(6 pi eta R)`.
pub fn stokes_einstein_diffusion(temperature: f64, viscosity: f64, radius: f64) -> Option<f64> {
    if !temperature.is_finite()
        || temperature <= 0.0
        || !viscosity.is_finite()
        || viscosity <= 0.0
        || !radius.is_finite()
        || radius <= 0.0
    {
        return None;
    }
    let value = K_B * temperature / (6.0 * PI * viscosity * radius);
    value.is_finite().then_some(value)
}

/// Rotational diffusion coefficient `D_r = k_B T/(8 pi eta R^3)`.
pub fn rotational_diffusion(temperature: f64, viscosity: f64, radius: f64) -> Option<f64> {
    if !temperature.is_finite()
        || temperature <= 0.0
        || !viscosity.is_finite()
        || viscosity <= 0.0
        || !radius.is_finite()
        || radius <= 0.0
    {
        return None;
    }
    let value = K_B * temperature / (8.0 * PI * viscosity * radius.powi(3));
    value.is_finite().then_some(value)
}

/// Mean squared displacement `MSD = 2 d D t` in `d` dimensions.
pub fn mean_squared_displacement(diffusion: f64, time: f64, dimension: u32) -> Option<f64> {
    if !diffusion.is_finite()
        || diffusion < 0.0
        || !time.is_finite()
        || time < 0.0
        || !(1..=3).contains(&dimension)
    {
        return None;
    }
    let value = 2.0 * dimension as f64 * diffusion * time;
    value.is_finite().then_some(value)
}

/// Michaelis-Menten rate `v = Vmax [S]/(K_M + [S])`.
pub fn michaelis_menten_rate(
    maximum_rate: f64,
    substrate_concentration: f64,
    michaelis_constant: f64,
) -> Option<f64> {
    if !maximum_rate.is_finite()
        || maximum_rate < 0.0
        || !substrate_concentration.is_finite()
        || substrate_concentration < 0.0
        || !michaelis_constant.is_finite()
        || michaelis_constant <= 0.0
    {
        return None;
    }
    let value =
        maximum_rate * substrate_concentration / (michaelis_constant + substrate_concentration);
    value.is_finite().then_some(value)
}

/// Arrhenius rate `k = A exp(-Ea/(R T))`.
pub fn arrhenius_rate(
    pre_exponential: f64,
    activation_energy: f64,
    temperature: f64,
) -> Option<f64> {
    if !pre_exponential.is_finite()
        || pre_exponential <= 0.0
        || !activation_energy.is_finite()
        || activation_energy < 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let value = pre_exponential * (-activation_energy / (R_GAS * temperature)).exp();
    value.is_finite().then_some(value)
}

/// Eyring rate `k = (k_B T/h) exp(-Delta G/(R T))`.
pub fn eyring_rate(temperature: f64, activation_free_energy: f64) -> Option<f64> {
    if !temperature.is_finite() || temperature <= 0.0 || !activation_free_energy.is_finite() {
        return None;
    }
    let attempt_frequency = K_B * temperature / H_PLANCK;
    let value = attempt_frequency * (-activation_free_energy / (R_GAS * temperature)).exp();
    value.is_finite().then_some(value)
}

/// Linear molecular-motor force-velocity relation `v(F) = v0 (1 - F/F_stall)`.
///
/// This is the linear approximation used for kinesin; `0 <= F <= F_stall`.
pub fn motor_force_velocity(
    unloaded_velocity: f64,
    stall_force: f64,
    load_force: f64,
) -> Option<f64> {
    if !unloaded_velocity.is_finite()
        || unloaded_velocity <= 0.0
        || !stall_force.is_finite()
        || stall_force <= 0.0
        || !load_force.is_finite()
        || load_force < 0.0
    {
        return None;
    }
    let value = unloaded_velocity * (1.0 - load_force / stall_force);
    value.is_finite().then_some(value.max(0.0))
}

/// Motor run length `L = v tau_detach`.
pub fn motor_run_length(speed: f64, detachment_time: f64) -> Option<f64> {
    if !speed.is_finite() || speed < 0.0 || !detachment_time.is_finite() || detachment_time < 0.0 {
        return None;
    }
    let value = speed * detachment_time;
    value.is_finite().then_some(value)
}

/// Marko-Siggia wormlike-chain force at fractional extension `x/L`.
///
/// `F = (k_B T/p) [1/(4(1-x/L)^2) - 1/4 + x/L]`, with `0 <= x < L`.
pub fn wormlike_chain_force(
    extension: f64,
    contour_length: f64,
    persistence_length: f64,
    temperature: f64,
) -> Option<f64> {
    if !extension.is_finite()
        || !contour_length.is_finite()
        || contour_length <= 0.0
        || extension < 0.0
        || extension >= contour_length
        || !persistence_length.is_finite()
        || persistence_length <= 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let x = extension / contour_length;
    let value =
        (K_B * temperature / persistence_length) * (1.0 / (4.0 * (1.0 - x).powi(2)) - 0.25 + x);
    value.is_finite().then_some(value)
}

/// Rouse longest relaxation time `tau_R = xi N^2 b^2/(3 pi^2 k_B T)`.
///
/// `xi = 6 pi eta a` is the friction per bead, `N` the number of beads and `b`
/// the bond length.
pub fn rouse_relaxation_time(
    temperature: f64,
    viscosity: f64,
    bead_radius: f64,
    bead_count: u32,
    bond_length: f64,
) -> Option<f64> {
    if !temperature.is_finite()
        || temperature <= 0.0
        || !viscosity.is_finite()
        || viscosity <= 0.0
        || !bead_radius.is_finite()
        || bead_radius <= 0.0
        || bead_count == 0
        || !bond_length.is_finite()
        || bond_length <= 0.0
    {
        return None;
    }
    let friction = 6.0 * PI * viscosity * bead_radius;
    let count = bead_count as f64;
    let value =
        friction * count * count * bond_length * bond_length / (3.0 * PI * PI * K_B * temperature);
    value.is_finite().then_some(value)
}

/// Rouse centre-of-mass diffusion coefficient `D = k_B T/(N xi)`.
pub fn rouse_diffusion(
    temperature: f64,
    viscosity: f64,
    bead_radius: f64,
    bead_count: u32,
) -> Option<f64> {
    if !temperature.is_finite()
        || temperature <= 0.0
        || !viscosity.is_finite()
        || viscosity <= 0.0
        || !bead_radius.is_finite()
        || bead_radius <= 0.0
        || bead_count == 0
    {
        return None;
    }
    let value = K_B * temperature / (bead_count as f64 * 6.0 * PI * viscosity * bead_radius);
    value.is_finite().then_some(value)
}
