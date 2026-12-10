//! `spaceflight::propulsion` submodule — propulsion & power (CO2 mass balance, Hall thruster, Sabatier, solar panel, battery, SPE oxygen)
//!
//! Split out of the original 2040-line `spaceflight.rs` per OPTIMIZATION.md §N8.
//! See [`super`] for the shared helpers (`finite`, `clamp_unit`,
//! `stumpff_functions`) and numeric constants (`EPS`, `SIGMA`,
//! `SPEED_OF_LIGHT`, `PI`, `TAU`).
//!
//! All public functions keep their `pub fn` names and signatures
//! unchanged; the crate-level `pub use` in `super::mod` keeps the
//! downstream `mps-core::rapier::spaceflight::*` path stable.

use super::*;

pub fn battery_equivalent_circuit(
    open_circuit_voltage: f64,
    current: f64,
    ohmic_resistance: f64,
    rc_voltage: f64,
    rc_resistance: f64,
    rc_capacitance: f64,
    capacity_coulombs: f64,
) -> Option<BatteryEquivalentCircuit> {
    if !finite(&[
        open_circuit_voltage,
        current,
        ohmic_resistance,
        rc_voltage,
        rc_resistance,
        rc_capacitance,
        capacity_coulombs,
    ]) || ohmic_resistance < 0.0
        || rc_resistance <= 0.0
        || rc_capacitance <= 0.0
        || capacity_coulombs <= 0.0
    {
        return None;
    }
    Some(BatteryEquivalentCircuit {
        terminal_voltage: open_circuit_voltage - current * ohmic_resistance - rc_voltage,
        rc_voltage_dot: -rc_voltage / (rc_resistance * rc_capacitance) + current / rc_capacitance,
        state_of_charge_dot: -current / capacity_coulombs,
    })
}

pub fn co2_mass_balance(
    current_mass: f64,
    generation_rate: f64,
    removal_rate: f64,
    leakage_rate: f64,
    volume: f64,
    dt: f64,
) -> Option<Co2MassBalance> {
    if !finite(&[
        current_mass,
        generation_rate,
        removal_rate,
        leakage_rate,
        volume,
        dt,
    ]) || volume <= 0.0
        || dt < 0.0
    {
        return None;
    }
    let mass_rate = generation_rate - removal_rate - leakage_rate;
    let next_mass = (current_mass + mass_rate * dt).max(0.0);
    Some(Co2MassBalance {
        mass_rate,
        next_mass,
        concentration_rate: mass_rate / volume,
    })
}

pub fn hall_thruster_performance(
    mass_flow_rate: f64,
    exhaust_velocity: f64,
    input_power: f64,
    standard_gravity: f64,
) -> Option<HallThrusterPerformance> {
    if !finite(&[
        mass_flow_rate,
        exhaust_velocity,
        input_power,
        standard_gravity,
    ]) || mass_flow_rate < 0.0
        || exhaust_velocity < 0.0
        || input_power <= 0.0
        || standard_gravity <= 0.0
    {
        return None;
    }
    let thrust = mass_flow_rate * exhaust_velocity;
    Some(HallThrusterPerformance {
        thrust,
        specific_impulse: exhaust_velocity / standard_gravity,
        efficiency: 0.5 * mass_flow_rate * exhaust_velocity * exhaust_velocity / input_power,
    })
}

/// Ideal exhaust speed corrected by the one-dimensional steady nozzle pressure term.
///
/// `chamber_or_vacuum_exhaust_speed` is the ideal exhaust speed `v_e` supplied
/// by the caller (chamber or vacuum). This is only the pressure contribution of
/// a one-dimensional steady nozzle,
///
/// ```text
/// v_eff = v_e + (p_e - p_a) * A_e / m_dot
/// ```
///
/// and not a complete engine thermodynamic cycle. `v_eff` may fall below `v_e`
/// when the nozzle is over-expanded (`p_a > p_e`), but a negative result is
/// clamped to 0 so the correction cannot reverse the exhaust.
///
/// Returns `None` when any input is non-finite, `mass_flow` is not strictly
/// positive, or `exit_area` is negative. Either pressure may be zero.
pub fn nozzle_exit_velocity(
    chamber_or_vacuum_exhaust_speed: f64,
    exit_pressure: f64,
    ambient_pressure: f64,
    exit_area: f64,
    mass_flow: f64,
) -> Option<f64> {
    if !finite(&[
        chamber_or_vacuum_exhaust_speed,
        exit_pressure,
        ambient_pressure,
        exit_area,
        mass_flow,
    ]) || mass_flow <= 0.0
        || exit_area < 0.0
    {
        return None;
    }
    let effective = chamber_or_vacuum_exhaust_speed
        + (exit_pressure - ambient_pressure) * exit_area / mass_flow;
    if !effective.is_finite() {
        return None;
    }
    Some(effective.max(0.0))
}

pub fn sabatier_methane_rate(
    co2_molar_rate: f64,
    h2_molar_rate: f64,
    conversion: f64,
) -> Option<ChemicalReactionRate> {
    if !finite(&[co2_molar_rate, h2_molar_rate, conversion])
        || co2_molar_rate < 0.0
        || h2_molar_rate < 0.0
        || !(0.0..=1.0).contains(&conversion)
    {
        return None;
    }
    let methane = co2_molar_rate.min(h2_molar_rate / 4.0) * conversion;
    Some(ChemicalReactionRate {
        reactant_rate: methane,
        product_rate: methane,
    })
}

pub fn solar_panel_power(
    solar_flux: f64,
    area: f64,
    efficiency: f64,
    incidence_angle: f64,
    degradation: f64,
) -> Option<SolarPanelPower> {
    if !finite(&[solar_flux, area, efficiency, incidence_angle, degradation])
        || solar_flux < 0.0
        || area < 0.0
        || efficiency < 0.0
        || degradation < 0.0
    {
        return None;
    }
    let incident = solar_flux * area * incidence_angle.cos().max(0.0);
    Some(SolarPanelPower {
        incident_power: incident,
        electrical_power: incident * efficiency * degradation,
    })
}

pub fn spe_oxygen_rate(
    current: f64,
    cells: f64,
    faraday_efficiency: f64,
) -> Option<ChemicalReactionRate> {
    if !finite(&[current, cells, faraday_efficiency])
        || current < 0.0
        || cells <= 0.0
        || !(0.0..=1.0).contains(&faraday_efficiency)
    {
        return None;
    }
    let faraday = 96_485.332_12;
    let oxygen = current * cells * faraday_efficiency / (4.0 * faraday);
    Some(ChemicalReactionRate {
        reactant_rate: current * cells / (2.0 * faraday),
        product_rate: oxygen,
    })
}

/// Electrical power of a solar panel under a hard solar occultation.
///
/// `sun_visible == false` is a binary shadow: electrical power is `Some(0.0)`.
/// There is no penumbra, and this function does not apply an incidence angle.
/// Incidence, when the Sun is visible, stays inside [`solar_panel_power`],
/// which already projects flux by `cos(incidence_angle)`.
///
/// A visible Sun forwards to [`solar_panel_power`] and returns that result's
/// `electrical_power`. `None` from the existing function is returned unchanged
/// and the photovoltaic formula is not rewritten here. An occulted panel does
/// not evaluate that formula.
pub fn solar_panel_power_occulted(
    solar_flux: f64,
    area: f64,
    efficiency: f64,
    incidence_angle: f64,
    degradation: f64,
    sun_visible: bool,
) -> Option<f64> {
    if !sun_visible {
        return Some(0.0);
    }
    solar_panel_power(
        solar_flux,
        area,
        efficiency,
        incidence_angle,
        degradation,
    )
    .map(|power| power.electrical_power)
}

/// Limits Hall-thruster thrust by the jet power the available electricity can supply.
///
/// Requested thrust is `T_req = mass_flow * exhaust_speed`. Jet power is
/// `P = T * v_e / (2 * efficiency)`, so the largest thrust that power can
/// support is
///
/// ```text
/// T_max = 2 * efficiency * available_power / v_e
/// ```
///
/// The result is `min(T_req, T_max)`. This is a jet-power constraint only.
/// It does not include power-supply internal resistance or thermal losses.
///
/// Returns `None` when `efficiency` is outside `(0, 1]`, `available_power` is
/// negative, `mass_flow` is negative, `exhaust_speed` is not strictly positive,
/// any argument is non-finite, or the thrust itself is non-finite.
pub fn hall_thrust_limited(
    mass_flow: f64,
    exhaust_speed: f64,
    available_power: f64,
    efficiency: f64,
) -> Option<f64> {
    if !finite(&[mass_flow, exhaust_speed, available_power, efficiency])
        || !(efficiency > 0.0 && efficiency <= 1.0)
        || available_power < 0.0
        || mass_flow < 0.0
        || exhaust_speed <= 0.0
    {
        return None;
    }
    let requested = mass_flow * exhaust_speed;
    let max_thrust = 2.0 * efficiency * available_power / exhaust_speed;
    if !requested.is_finite() || !max_thrust.is_finite() {
        return None;
    }
    Some(requested.min(max_thrust))
}

/// Electrical power of a solar panel that sits in Saturn's ring volume.
///
/// This is a hard occultation from the flat ring slab, not a projection along
/// the Sun direction. [`crate::planetary_science::ring_shadow_covers`] only
/// answers whether the point is inside that volume. `Some(true)` means the
/// Sun is blocked, so this forwards to [`solar_panel_power_occulted`] with
/// `sun_visible = false`. `Some(false)` forwards with `sun_visible = true`.
/// `None` from the ring test is returned unchanged. The ring test and the
/// photovoltaic formula are not rewritten here.
pub fn solar_panel_power_in_ring(
    solar_flux: f64,
    area: f64,
    efficiency: f64,
    incidence_angle: f64,
    degradation: f64,
    radial_distance_m: f64,
    height_above_ring_plane_m: f64,
) -> Option<f64> {
    let covered = crate::planetary_science::ring_shadow_covers(
        radial_distance_m,
        height_above_ring_plane_m,
    )?;
    solar_panel_power_occulted(
        solar_flux,
        area,
        efficiency,
        incidence_angle,
        degradation,
        !covered,
    )
}

/// Illuminated panel area when a point sits in Saturn's ring volume.
///
/// Hard occultation counts the illuminated area as zero. This is not a
/// projection along the Sun direction, and it does not modify the panel's
/// true area.
///
/// [`crate::planetary_science::ring_shadow_covers`] only answers whether the
/// point is inside that volume. `Some(true)` returns `Some(0.0)`.
/// `Some(false)` returns `Some(area)`. `None` is returned unchanged.
///
/// Returns `None` when `area` is negative or non-finite, even outside the
/// ring. A negative area inside the ring is still `None`; an illegal area is
/// never turned into zero.
pub fn illuminated_area_in_ring(
    area: f64,
    radial_distance_m: f64,
    height_above_ring_plane_m: f64,
) -> Option<f64> {
    if !area.is_finite() || area < 0.0 {
        return None;
    }
    match crate::planetary_science::ring_shadow_covers(
        radial_distance_m,
        height_above_ring_plane_m,
    ) {
        Some(true) => Some(0.0),
        Some(false) => Some(area),
        None => None,
    }
}
