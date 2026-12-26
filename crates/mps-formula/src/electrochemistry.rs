//! Electrode kinetics, diffusion-controlled currents and battery state formulas.
//!
//! The module covers the Butler-Volmer/Tafel electrode kinetics, Cottrell and
//! Randles-Sevcik diffusion currents, Warburg impedance, double-layer
//! capacitance and simple battery state/capacity relations. It is a closed-form
//! layer; porous-electrode models and full cell-level PDEs are not included.
//!
//! References:
//! - A. J. Bard and L. R. Faulkner, Electrochemical Methods, 2nd ed. (2001).
//! - J. Newman and N. P. Balsara, Electrochemical Systems, 4th ed. (2021).
//! - D. Linden and T. B. Reddy, Handbook of Batteries, 4th ed. (2011).

use crate::constants::{FARADAY, R_GAS};
use std::f64::consts::PI;

pub use crate::circuit::battery_terminal_voltage;

/// Butler-Volmer current density for an electrode reaction.
///
/// `i = i0 [exp(alpha n F eta/(R T)) - exp(-(1-alpha) n F eta/(R T))]`.
pub fn butler_volmer_current_density(
    exchange_current_density: f64,
    overpotential: f64,
    transfer_coefficient: f64,
    electrons: f64,
    temperature: f64,
) -> Option<f64> {
    if !exchange_current_density.is_finite()
        || exchange_current_density < 0.0
        || !overpotential.is_finite()
        || !transfer_coefficient.is_finite()
        || transfer_coefficient <= 0.0
        || transfer_coefficient >= 1.0
        || !electrons.is_finite()
        || electrons <= 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let scale = electrons * FARADAY * overpotential / (R_GAS * temperature);
    let anodic = (transfer_coefficient * scale).exp();
    let cathodic = (-(1.0 - transfer_coefficient) * scale).exp();
    let value = exchange_current_density * (anodic - cathodic);
    value.is_finite().then_some(value)
}

/// Exchange current density from a rate constant:
/// `i0 = n F k0 C_ox^(1-alpha) C_red^alpha`.
pub fn exchange_current_density(
    standard_rate_constant: f64,
    electrons: f64,
    transfer_coefficient: f64,
    oxidized_concentration: f64,
    reduced_concentration: f64,
) -> Option<f64> {
    if !standard_rate_constant.is_finite()
        || standard_rate_constant <= 0.0
        || !electrons.is_finite()
        || electrons <= 0.0
        || !transfer_coefficient.is_finite()
        || transfer_coefficient <= 0.0
        || transfer_coefficient >= 1.0
        || !oxidized_concentration.is_finite()
        || oxidized_concentration <= 0.0
        || !reduced_concentration.is_finite()
        || reduced_concentration <= 0.0
    {
        return None;
    }
    let value = electrons
        * FARADAY
        * standard_rate_constant
        * oxidized_concentration.powf(1.0 - transfer_coefficient)
        * reduced_concentration.powf(transfer_coefficient);
    value.is_finite().then_some(value)
}

/// Tafel overpotential `eta = RT/(alpha n F) ln(i/i0)`.
pub fn tafel_overpotential(
    current_density: f64,
    exchange_current_density: f64,
    transfer_coefficient: f64,
    electrons: f64,
    temperature: f64,
) -> Option<f64> {
    if !current_density.is_finite()
        || current_density <= 0.0
        || !exchange_current_density.is_finite()
        || exchange_current_density <= 0.0
        || !transfer_coefficient.is_finite()
        || transfer_coefficient <= 0.0
        || transfer_coefficient >= 1.0
        || !electrons.is_finite()
        || electrons <= 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let value = (R_GAS * temperature / (transfer_coefficient * electrons * FARADAY))
        * (current_density / exchange_current_density).ln();
    value.is_finite().then_some(value)
}

/// Diffusion-limited current density `i_L = n F D C / delta`.
pub fn diffusion_limited_current_density(
    electrons: f64,
    diffusion_coefficient: f64,
    concentration: f64,
    diffusion_layer_thickness: f64,
) -> Option<f64> {
    if !electrons.is_finite()
        || electrons <= 0.0
        || !diffusion_coefficient.is_finite()
        || diffusion_coefficient <= 0.0
        || !concentration.is_finite()
        || concentration < 0.0
        || !diffusion_layer_thickness.is_finite()
        || diffusion_layer_thickness <= 0.0
    {
        return None;
    }
    let value =
        electrons * FARADAY * diffusion_coefficient * concentration / diffusion_layer_thickness;
    value.is_finite().then_some(value)
}

/// Cottrell current density `i(t) = n F C sqrt(D/(pi t))`.
pub fn cottrell_current_density(
    electrons: f64,
    diffusion_coefficient: f64,
    concentration: f64,
    time: f64,
) -> Option<f64> {
    if !electrons.is_finite()
        || electrons <= 0.0
        || !diffusion_coefficient.is_finite()
        || diffusion_coefficient <= 0.0
        || !concentration.is_finite()
        || concentration < 0.0
        || !time.is_finite()
        || time <= 0.0
    {
        return None;
    }
    let value = electrons * FARADAY * concentration * (diffusion_coefficient / (PI * time)).sqrt();
    value.is_finite().then_some(value)
}

/// Randles-Sevcik peak current for a reversible planar diffusion wave.
///
/// `i_p = 0.4463 n F A C sqrt(n F D v/(R T))`.
pub fn randles_sevcik_peak_current(
    electrons: f64,
    electrode_area: f64,
    diffusion_coefficient: f64,
    concentration: f64,
    scan_rate: f64,
    temperature: f64,
) -> Option<f64> {
    if !electrons.is_finite()
        || electrons <= 0.0
        || !electrode_area.is_finite()
        || electrode_area <= 0.0
        || !diffusion_coefficient.is_finite()
        || diffusion_coefficient <= 0.0
        || !concentration.is_finite()
        || concentration < 0.0
        || !scan_rate.is_finite()
        || scan_rate <= 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let value = 0.4463
        * electrons
        * FARADAY
        * electrode_area
        * concentration
        * (electrons * FARADAY * diffusion_coefficient * scan_rate / (R_GAS * temperature)).sqrt();
    value.is_finite().then_some(value)
}

/// Warburg coefficient in `R T/(n^2 F^2 A sqrt(2 D)) (1/C_ox + 1/C_red)`.
pub fn warburg_coefficient(
    electrons: f64,
    electrode_area: f64,
    diffusion_coefficient: f64,
    oxidized_concentration: f64,
    reduced_concentration: f64,
    temperature: f64,
) -> Option<f64> {
    if !electrons.is_finite()
        || electrons <= 0.0
        || !electrode_area.is_finite()
        || electrode_area <= 0.0
        || !diffusion_coefficient.is_finite()
        || diffusion_coefficient <= 0.0
        || !oxidized_concentration.is_finite()
        || oxidized_concentration <= 0.0
        || !reduced_concentration.is_finite()
        || reduced_concentration <= 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let value = R_GAS * temperature
        / (electrons
            * electrons
            * FARADAY
            * FARADAY
            * electrode_area
            * (2.0 * diffusion_coefficient).sqrt())
        * (1.0 / oxidized_concentration + 1.0 / reduced_concentration);
    value.is_finite().then_some(value)
}

/// Magnitude of the semi-infinite Warburg impedance `|Z_W| = sigma/sqrt(omega)`.
pub fn warburg_impedance_magnitude(
    warburg_coefficient: f64,
    angular_frequency: f64,
) -> Option<f64> {
    if !warburg_coefficient.is_finite()
        || warburg_coefficient < 0.0
        || !angular_frequency.is_finite()
        || angular_frequency <= 0.0
    {
        return None;
    }
    let value = warburg_coefficient / angular_frequency.sqrt();
    value.is_finite().then_some(value)
}

/// Parallel-plate double-layer capacitance `C = epsilon A/d`.
pub fn double_layer_capacitance(
    permittivity: f64,
    electrode_area: f64,
    thickness: f64,
) -> Option<f64> {
    if !permittivity.is_finite()
        || permittivity <= 0.0
        || !electrode_area.is_finite()
        || electrode_area <= 0.0
        || !thickness.is_finite()
        || thickness <= 0.0
    {
        return None;
    }
    let value = permittivity * electrode_area / thickness;
    value.is_finite().then_some(value)
}

/// State of charge `SOC = Q_remaining/Q_capacity`.
pub fn battery_soc(charge_remaining_ah: f64, capacity_ah: f64) -> Option<f64> {
    if !charge_remaining_ah.is_finite()
        || charge_remaining_ah < 0.0
        || !capacity_ah.is_finite()
        || capacity_ah <= 0.0
        || charge_remaining_ah > capacity_ah
    {
        return None;
    }
    let value = charge_remaining_ah / capacity_ah;
    value.is_finite().then_some(value)
}

/// Remaining charge `Q = capacity * SOC`.
pub fn battery_remaining_capacity_ah(capacity_ah: f64, state_of_charge: f64) -> Option<f64> {
    if !capacity_ah.is_finite()
        || capacity_ah <= 0.0
        || !state_of_charge.is_finite()
        || !(0.0..=1.0).contains(&state_of_charge)
    {
        return None;
    }
    let value = capacity_ah * state_of_charge;
    value.is_finite().then_some(value)
}

/// Peukert discharge time in hours:
/// `t = (C/I_ref) (I_ref/I)^k`.
pub fn battery_peukert_time(
    capacity_ah: f64,
    discharge_current: f64,
    reference_current: f64,
    peukert_exponent: f64,
) -> Option<f64> {
    if !capacity_ah.is_finite()
        || capacity_ah <= 0.0
        || !discharge_current.is_finite()
        || discharge_current <= 0.0
        || !reference_current.is_finite()
        || reference_current <= 0.0
        || !peukert_exponent.is_finite()
        || peukert_exponent <= 0.0
    {
        return None;
    }
    let value = capacity_ah / reference_current
        * (reference_current / discharge_current).powf(peukert_exponent);
    value.is_finite().then_some(value)
}

/// Nominal battery energy `E = capacity * voltage` in watt-hours.
pub fn battery_energy_wh(capacity_ah: f64, voltage: f64) -> Option<f64> {
    if !capacity_ah.is_finite() || capacity_ah <= 0.0 || !voltage.is_finite() || voltage <= 0.0 {
        return None;
    }
    let value = capacity_ah * voltage;
    value.is_finite().then_some(value)
}

/// Irreversible battery heat `Q = I (V_oc - V_terminal)`.
pub fn battery_heat_generation(
    current: f64,
    open_circuit_voltage: f64,
    terminal_voltage: f64,
) -> Option<f64> {
    if !current.is_finite() || !open_circuit_voltage.is_finite() || !terminal_voltage.is_finite() {
        return None;
    }
    let value = current * (open_circuit_voltage - terminal_voltage);
    value.is_finite().then_some(value)
}

/// Joule heat in the battery internal resistance `Q = I^2 R_internal`.
pub fn battery_joule_heat(current: f64, internal_resistance: f64) -> Option<f64> {
    if !current.is_finite() || !internal_resistance.is_finite() || internal_resistance < 0.0 {
        return None;
    }
    let value = current * current * internal_resistance;
    value.is_finite().then_some(value)
}

/// C-rate magnitude `|I|/capacity`.
pub fn battery_c_rate(current: f64, capacity_ah: f64) -> Option<f64> {
    if !current.is_finite() || !capacity_ah.is_finite() || capacity_ah <= 0.0 {
        return None;
    }
    let value = current.abs() / capacity_ah;
    value.is_finite().then_some(value)
}

/// Charge time in hours `t = C/(I efficiency)`.
pub fn battery_charge_time(
    capacity_ah: f64,
    charge_current: f64,
    coulombic_efficiency: f64,
) -> Option<f64> {
    if !capacity_ah.is_finite()
        || capacity_ah <= 0.0
        || !charge_current.is_finite()
        || charge_current <= 0.0
        || !coulombic_efficiency.is_finite()
        || coulombic_efficiency <= 0.0
        || coulombic_efficiency > 1.0
    {
        return None;
    }
    let value = capacity_ah / (charge_current * coulombic_efficiency);
    value.is_finite().then_some(value)
}
