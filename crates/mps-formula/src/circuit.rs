//! Lumped electrical circuits and a dynamic DC-motor armature.
//!
//! The module covers resistor/capacitor/inductor combinations, RC and RL
//! transients, series-RLC resonance and damping, and the electrical side of a
//! permanent-magnet DC machine. It is a closed-form layer; no netlist parser or
//! matrix solver is included yet.
//!
//! References:
//! - P. Horowitz and W. Hill, The Art of Electronics, 3rd ed. (2015).
//! - J. Nilsson and S. Riedel, Electric Circuits, 11th ed. (2019).
//! - S. J. Chapman, Electric Machinery Fundamentals, 5th ed. (2012).

use std::f64::consts::PI;

/// A resistor between two nodes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Resistor {
    pub from: usize,
    pub to: usize,
    pub resistance: f64,
}

/// An ideal voltage source: `V_from - V_to = voltage`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoltageSource {
    pub from: usize,
    pub to: usize,
    pub voltage: f64,
}

/// An ideal current source: current flows from `from` to `to` inside the source.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurrentSource {
    pub from: usize,
    pub to: usize,
    pub current: f64,
}

#[allow(clippy::needless_range_loop)]
fn solve_dense(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for column in 0..n {
        let mut pivot = column;
        let mut best = a[column][column].abs();
        for row in (column + 1)..n {
            let magnitude = a[row][column].abs();
            if magnitude > best {
                best = magnitude;
                pivot = row;
            }
        }
        if !best.is_finite() || best < 1.0e-12 {
            return None;
        }
        if pivot != column {
            a.swap(column, pivot);
            b.swap(column, pivot);
        }
        let diagonal = a[column][column];
        for row in (column + 1)..n {
            let factor = a[row][column] / diagonal;
            if factor == 0.0 {
                continue;
            }
            for entry in column..n {
                a[row][entry] -= factor * a[column][entry];
            }
            b[row] -= factor * b[column];
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let mut sum = b[row];
        for column in (row + 1)..n {
            sum -= a[row][column] * x[column];
        }
        let diagonal = a[row][row];
        if !diagonal.is_finite() || diagonal.abs() < 1.0e-12 {
            return None;
        }
        x[row] = sum / diagonal;
        if !x[row].is_finite() {
            return None;
        }
    }
    Some(x)
}

/// Solves a multi-node DC resistor network by modified nodal analysis.
///
/// Node `0` is ground and is not an unknown. `VoltageSource` adds one branch
/// current unknown; `CurrentSource` injects current without adding an unknown.
/// Returns one voltage per node, with `voltages[0] == 0`. Returns `None` for an
/// invalid node index, non-positive resistance, or a singular matrix (for
/// example a voltage-source loop with no resistance).
pub fn solve_dc_network(
    node_count: usize,
    resistors: &[Resistor],
    voltage_sources: &[VoltageSource],
    current_sources: &[CurrentSource],
) -> Option<Vec<f64>> {
    if node_count == 0
        || resistors.iter().any(|resistor| {
            resistor.from >= node_count
                || resistor.to >= node_count
                || resistor.from == resistor.to
                || !resistor.resistance.is_finite()
                || resistor.resistance <= 0.0
        })
        || voltage_sources.iter().any(|source| {
            source.from >= node_count
                || source.to >= node_count
                || source.from == source.to
                || !source.voltage.is_finite()
        })
        || current_sources.iter().any(|source| {
            source.from >= node_count
                || source.to >= node_count
                || source.from == source.to
                || !source.current.is_finite()
        })
    {
        return None;
    }

    let voltage_nodes = node_count - 1;
    let voltage_source_count = voltage_sources.len();
    let dimension = voltage_nodes + voltage_source_count;
    if dimension == 0 {
        return Some(vec![0.0; node_count]);
    }
    let mut a = vec![vec![0.0; dimension]; dimension];
    let mut b = vec![0.0; dimension];

    for resistor in resistors {
        let conductance = 1.0 / resistor.resistance;
        if resistor.from != 0 {
            a[resistor.from - 1][resistor.from - 1] += conductance;
        }
        if resistor.to != 0 {
            a[resistor.to - 1][resistor.to - 1] += conductance;
        }
        if resistor.from != 0 && resistor.to != 0 {
            a[resistor.from - 1][resistor.to - 1] -= conductance;
            a[resistor.to - 1][resistor.from - 1] -= conductance;
        }
    }
    for source in current_sources {
        if source.from != 0 {
            b[source.from - 1] -= source.current;
        }
        if source.to != 0 {
            b[source.to - 1] += source.current;
        }
    }
    for (index, source) in voltage_sources.iter().enumerate() {
        let branch = voltage_nodes + index;
        if source.from != 0 {
            a[source.from - 1][branch] += 1.0;
            a[branch][source.from - 1] += 1.0;
        }
        if source.to != 0 {
            a[source.to - 1][branch] -= 1.0;
            a[branch][source.to - 1] -= 1.0;
        }
        b[branch] = source.voltage;
    }

    let solution = solve_dense(a, b)?;
    let mut voltages = vec![0.0; node_count];
    for (node, voltage) in voltages.iter_mut().enumerate().skip(1) {
        *voltage = solution[node - 1];
    }
    Some(voltages)
}

/// Ohm's law: `V = I R`.
pub fn ohms_law_voltage(current: f64, resistance: f64) -> Option<f64> {
    if !current.is_finite() || !resistance.is_finite() || resistance < 0.0 {
        return None;
    }
    let value = current * resistance;
    value.is_finite().then_some(value)
}

/// Ohm's law: `I = V/R`.
pub fn ohms_law_current(voltage: f64, resistance: f64) -> Option<f64> {
    if !voltage.is_finite() || !resistance.is_finite() || resistance <= 0.0 {
        return None;
    }
    let value = voltage / resistance;
    value.is_finite().then_some(value)
}

/// Ohm's law: `R = V/I`.
pub fn ohms_law_resistance(voltage: f64, current: f64) -> Option<f64> {
    if !voltage.is_finite() || !current.is_finite() || current == 0.0 {
        return None;
    }
    let value = voltage / current;
    value.is_finite().then_some(value)
}

/// Series resistance: `sum R_i`.
pub fn series_resistance(resistances: &[f64]) -> Option<f64> {
    if resistances.is_empty()
        || resistances
            .iter()
            .any(|resistance| !resistance.is_finite() || *resistance < 0.0)
    {
        return None;
    }
    let value: f64 = resistances.iter().sum();
    value.is_finite().then_some(value)
}

/// Parallel resistance: `1 / sum(1/R_i)`.
pub fn parallel_resistance(resistances: &[f64]) -> Option<f64> {
    if resistances.is_empty()
        || resistances
            .iter()
            .any(|resistance| !resistance.is_finite() || *resistance < 0.0)
    {
        return None;
    }
    if resistances.contains(&0.0) {
        return Some(0.0);
    }
    let conductance: f64 = resistances.iter().map(|resistance| 1.0 / resistance).sum();
    if conductance <= 0.0 || !conductance.is_finite() {
        return None;
    }
    let value = 1.0 / conductance;
    value.is_finite().then_some(value)
}

/// Voltage divider: `V_out = V_in R_bottom/(R_top + R_bottom)`.
pub fn voltage_divider(
    input_voltage: f64,
    top_resistance: f64,
    bottom_resistance: f64,
) -> Option<f64> {
    if !input_voltage.is_finite()
        || !top_resistance.is_finite()
        || top_resistance < 0.0
        || !bottom_resistance.is_finite()
        || bottom_resistance < 0.0
        || top_resistance + bottom_resistance <= 0.0
    {
        return None;
    }
    let value = input_voltage * bottom_resistance / (top_resistance + bottom_resistance);
    value.is_finite().then_some(value)
}

/// Series capacitance: `1 / sum(1/C_i)`.
pub fn series_capacitance(capacitances: &[f64]) -> Option<f64> {
    if capacitances.is_empty()
        || capacitances
            .iter()
            .any(|capacitance| !capacitance.is_finite() || *capacitance <= 0.0)
    {
        return None;
    }
    let reciprocal: f64 = capacitances
        .iter()
        .map(|capacitance| 1.0 / capacitance)
        .sum();
    if reciprocal <= 0.0 || !reciprocal.is_finite() {
        return None;
    }
    let value = 1.0 / reciprocal;
    value.is_finite().then_some(value)
}

/// Parallel capacitance: `sum C_i`.
pub fn parallel_capacitance(capacitances: &[f64]) -> Option<f64> {
    if capacitances.is_empty()
        || capacitances
            .iter()
            .any(|capacitance| !capacitance.is_finite() || *capacitance < 0.0)
    {
        return None;
    }
    let value: f64 = capacitances.iter().sum();
    value.is_finite().then_some(value)
}

/// Series inductance: `sum L_i`.
pub fn series_inductance(inductances: &[f64]) -> Option<f64> {
    if inductances.is_empty()
        || inductances
            .iter()
            .any(|inductance| !inductance.is_finite() || *inductance < 0.0)
    {
        return None;
    }
    let value: f64 = inductances.iter().sum();
    value.is_finite().then_some(value)
}

/// Parallel inductance: `1 / sum(1/L_i)`.
pub fn parallel_inductance(inductances: &[f64]) -> Option<f64> {
    if inductances.is_empty()
        || inductances
            .iter()
            .any(|inductance| !inductance.is_finite() || *inductance <= 0.0)
    {
        return None;
    }
    let reciprocal: f64 = inductances.iter().map(|inductance| 1.0 / inductance).sum();
    if reciprocal <= 0.0 || !reciprocal.is_finite() {
        return None;
    }
    let value = 1.0 / reciprocal;
    value.is_finite().then_some(value)
}

/// Capacitor energy `E = 1/2 C V^2`.
pub fn capacitor_energy(capacitance: f64, voltage: f64) -> Option<f64> {
    if !capacitance.is_finite() || capacitance < 0.0 || !voltage.is_finite() {
        return None;
    }
    let value = 0.5 * capacitance * voltage * voltage;
    value.is_finite().then_some(value)
}

/// Inductor energy `E = 1/2 L I^2`.
pub fn inductor_energy(inductance: f64, current: f64) -> Option<f64> {
    if !inductance.is_finite() || inductance < 0.0 || !current.is_finite() {
        return None;
    }
    let value = 0.5 * inductance * current * current;
    value.is_finite().then_some(value)
}

/// Series-RC charging voltage `V_C(t) = V_s(1 - exp(-t/RC))`.
pub fn rc_charge_voltage(
    source_voltage: f64,
    resistance: f64,
    capacitance: f64,
    time: f64,
) -> Option<f64> {
    if !source_voltage.is_finite()
        || !resistance.is_finite()
        || resistance <= 0.0
        || !capacitance.is_finite()
        || capacitance <= 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = source_voltage * (1.0 - (-time / (resistance * capacitance)).exp());
    value.is_finite().then_some(value)
}

/// Series-RC discharging voltage `V_C(t) = V0 exp(-t/RC)`.
pub fn rc_discharge_voltage(
    initial_voltage: f64,
    resistance: f64,
    capacitance: f64,
    time: f64,
) -> Option<f64> {
    if !initial_voltage.is_finite()
        || !resistance.is_finite()
        || resistance <= 0.0
        || !capacitance.is_finite()
        || capacitance <= 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = initial_voltage * (-time / (resistance * capacitance)).exp();
    value.is_finite().then_some(value)
}

/// Series-RL current rise `I(t) = (V/R)(1 - exp(-Rt/L))`.
pub fn rl_current_rise(
    source_voltage: f64,
    resistance: f64,
    inductance: f64,
    time: f64,
) -> Option<f64> {
    if !source_voltage.is_finite()
        || !resistance.is_finite()
        || resistance <= 0.0
        || !inductance.is_finite()
        || inductance <= 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = source_voltage / resistance * (1.0 - (-resistance * time / inductance).exp());
    value.is_finite().then_some(value)
}

/// Series-RLC resonant frequency `f0 = 1/(2 pi sqrt(L C))`.
pub fn rlc_resonant_frequency(inductance: f64, capacitance: f64) -> Option<f64> {
    if !inductance.is_finite()
        || inductance <= 0.0
        || !capacitance.is_finite()
        || capacitance <= 0.0
    {
        return None;
    }
    let value = 1.0 / (2.0 * PI * (inductance * capacitance).sqrt());
    value.is_finite().then_some(value)
}

/// Series-RLC damping ratio `zeta = R/2 sqrt(C/L)`.
pub fn rlc_damping_ratio(resistance: f64, inductance: f64, capacitance: f64) -> Option<f64> {
    if !resistance.is_finite()
        || resistance < 0.0
        || !inductance.is_finite()
        || inductance <= 0.0
        || !capacitance.is_finite()
        || capacitance <= 0.0
    {
        return None;
    }
    let value = 0.5 * resistance * (capacitance / inductance).sqrt();
    value.is_finite().then_some(value)
}

/// DC motor armature current after one step at fixed shaft speed.
///
/// `L dI/dt = V - R I - k_e omega`; the exact exponential update is
/// `I_new = I_inf + (I - I_inf) exp(-R dt/L)`.
pub fn dc_motor_current_step(
    current: f64,
    voltage: f64,
    resistance: f64,
    inductance: f64,
    back_emf_constant: f64,
    angular_velocity: f64,
    delta_time: f64,
) -> Option<f64> {
    if !current.is_finite()
        || !voltage.is_finite()
        || !resistance.is_finite()
        || resistance <= 0.0
        || !inductance.is_finite()
        || inductance <= 0.0
        || !back_emf_constant.is_finite()
        || !angular_velocity.is_finite()
        || !delta_time.is_finite()
        || delta_time < 0.0
    {
        return None;
    }
    let steady_current = (voltage - back_emf_constant * angular_velocity) / resistance;
    let decay = (-resistance * delta_time / inductance).exp();
    let value = steady_current + (current - steady_current) * decay;
    value.is_finite().then_some(value)
}

/// DC motor electromagnetic torque `tau = k_t I`.
pub fn dc_motor_torque(torque_constant: f64, current: f64) -> Option<f64> {
    if !torque_constant.is_finite() || !current.is_finite() {
        return None;
    }
    let value = torque_constant * current;
    value.is_finite().then_some(value)
}

/// Rotor angular acceleration `alpha = (k_t I - b omega - tau_load)/J`.
pub fn dc_motor_angular_acceleration(
    torque_constant: f64,
    current: f64,
    load_torque: f64,
    damping: f64,
    angular_velocity: f64,
    inertia: f64,
) -> Option<f64> {
    if !torque_constant.is_finite()
        || !current.is_finite()
        || !load_torque.is_finite()
        || !damping.is_finite()
        || damping < 0.0
        || !angular_velocity.is_finite()
        || !inertia.is_finite()
        || inertia <= 0.0
    {
        return None;
    }
    let value = (torque_constant * current - damping * angular_velocity - load_torque) / inertia;
    value.is_finite().then_some(value)
}

/// Battery terminal voltage `V = V_oc - I R_internal`.
pub fn battery_terminal_voltage(
    open_circuit_voltage: f64,
    internal_resistance: f64,
    current: f64,
) -> Option<f64> {
    if !open_circuit_voltage.is_finite()
        || !internal_resistance.is_finite()
        || internal_resistance < 0.0
        || !current.is_finite()
    {
        return None;
    }
    let value = open_circuit_voltage - current * internal_resistance;
    value.is_finite().then_some(value)
}

/// Wheatstone bridge differential output
/// `V_out = V_in [R2/(R1+R2) - R4/(R3+R4)]`.
pub fn wheatstone_bridge_voltage(
    input_voltage: f64,
    r1: f64,
    r2: f64,
    r3: f64,
    r4: f64,
) -> Option<f64> {
    if !input_voltage.is_finite()
        || [r1, r2, r3, r4]
            .iter()
            .any(|resistance| !resistance.is_finite() || *resistance <= 0.0)
    {
        return None;
    }
    let left = r2 / (r1 + r2);
    let right = r4 / (r3 + r4);
    let value = input_voltage * (left - right);
    value.is_finite().then_some(value)
}
