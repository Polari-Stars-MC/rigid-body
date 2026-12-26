//! General chemistry: mole conversions, solutions, equilibrium, kinetics,
//! electrochemistry and polymer/surface relations.
//!
//! Solution concentrations are in `mol/L` (molarity) where the function is
//! named for chemistry; gas volumes and pressures use SI. The module is a
//! closed-form formula layer, not a species database or a reaction-network
//! solver. Activity coefficients are not modelled: pH and the equilibrium
//! relations use concentrations as activities.
//!
//! References:
//! - P. W. Atkins and J. de Paula, Atkins' Physical Chemistry, 11th ed. (2018).
//! - IUPAC, Quantities, Units and Symbols in Physical Chemistry, 3rd ed. (2007).
//! - G. S. Nernst, Z. Phys. Chem. 4, 129 (1889) (Nernst equation).
//! - J. H. van't Hoff, Études de Dynamique Chimique (1884).
//! - F. M. Raoult, Z. Phys. Chem. 1, 481 (1887); W. Henry, Philos. Trans. R.
//!   Soc. 93, 29 (1803); T. Graham, Philos. Trans. R. Soc. 123, 385 (1833).
//! - I. Langmuir, J. Am. Chem. Soc. 38, 2221 (1916).

use crate::constants::{FARADAY, N_A, R_GAS};
use std::f64::consts::LN_2;

/// Amount in moles from mass and molar mass: `n = m/M`.
pub fn moles_from_mass(mass: f64, molar_mass: f64) -> Option<f64> {
    if !mass.is_finite() || mass < 0.0 || !molar_mass.is_finite() || molar_mass <= 0.0 {
        return None;
    }
    let value = mass / molar_mass;
    value.is_finite().then_some(value)
}

/// Mass from amount in moles: `m = n M`.
pub fn mass_from_moles(moles: f64, molar_mass: f64) -> Option<f64> {
    if !moles.is_finite() || moles < 0.0 || !molar_mass.is_finite() || molar_mass <= 0.0 {
        return None;
    }
    let value = moles * molar_mass;
    value.is_finite().then_some(value)
}

/// Molar mass from mass and amount: `M = m/n`.
pub fn molar_mass_from_mass_and_moles(mass: f64, moles: f64) -> Option<f64> {
    if !mass.is_finite() || mass < 0.0 || !moles.is_finite() || moles <= 0.0 {
        return None;
    }
    let value = mass / moles;
    value.is_finite().then_some(value)
}

/// Number of particles `N = n N_A`.
pub fn number_of_particles(moles: f64) -> Option<f64> {
    if !moles.is_finite() || moles < 0.0 {
        return None;
    }
    let value = moles * N_A;
    value.is_finite().then_some(value)
}

/// Molar concentration `c = n/V` in `mol/L`; `volume_liters` is in litres.
pub fn molarity(moles: f64, volume_liters: f64) -> Option<f64> {
    if !moles.is_finite() || moles < 0.0 || !volume_liters.is_finite() || volume_liters <= 0.0 {
        return None;
    }
    let value = moles / volume_liters;
    value.is_finite().then_some(value)
}

/// Amount of solute `n = c V` from molarity (`mol/L`) and litres.
pub fn moles_from_molarity(molarity: f64, volume_liters: f64) -> Option<f64> {
    if !molarity.is_finite() || molarity < 0.0 || !volume_liters.is_finite() || volume_liters < 0.0
    {
        return None;
    }
    let value = molarity * volume_liters;
    value.is_finite().then_some(value)
}

/// Dilution `c1 V1 = c2 V2`; returns the final concentration.
pub fn dilution_concentration(
    initial_concentration: f64,
    initial_volume: f64,
    final_volume: f64,
) -> Option<f64> {
    if !initial_concentration.is_finite()
        || initial_concentration < 0.0
        || !initial_volume.is_finite()
        || initial_volume <= 0.0
        || !final_volume.is_finite()
        || final_volume <= 0.0
    {
        return None;
    }
    let value = initial_concentration * initial_volume / final_volume;
    value.is_finite().then_some(value)
}

/// Mole fraction of a component in a mixture.
pub fn mole_fraction(component_moles: f64, total_moles: f64) -> Option<f64> {
    if !component_moles.is_finite()
        || component_moles < 0.0
        || !total_moles.is_finite()
        || total_moles <= 0.0
        || component_moles > total_moles
    {
        return None;
    }
    let value = component_moles / total_moles;
    value.is_finite().then_some(value)
}

/// Molality `m = n_solute / mass_solvent` in `mol/kg`.
pub fn molality(moles_solute: f64, solvent_mass_kg: f64) -> Option<f64> {
    if !moles_solute.is_finite()
        || moles_solute < 0.0
        || !solvent_mass_kg.is_finite()
        || solvent_mass_kg <= 0.0
    {
        return None;
    }
    let value = moles_solute / solvent_mass_kg;
    value.is_finite().then_some(value)
}

/// Mass percent `100 m_solute / m_solution`.
pub fn mass_percent(solute_mass: f64, solution_mass: f64) -> Option<f64> {
    if !solute_mass.is_finite()
        || solute_mass < 0.0
        || !solution_mass.is_finite()
        || solution_mass <= 0.0
        || solute_mass > solution_mass
    {
        return None;
    }
    let value = 100.0 * solute_mass / solution_mass;
    value.is_finite().then_some(value)
}

/// Percent yield `100 * actual / theoretical`.
pub fn percent_yield(actual_yield: f64, theoretical_yield: f64) -> Option<f64> {
    if !actual_yield.is_finite()
        || actual_yield < 0.0
        || !theoretical_yield.is_finite()
        || theoretical_yield <= 0.0
    {
        return None;
    }
    let value = 100.0 * actual_yield / theoretical_yield;
    value.is_finite().then_some(value)
}

/// Ideal-gas density `rho = P M/(R T)`; `molar_mass` in `kg/mol`.
pub fn gas_density(molar_mass: f64, pressure: f64, temperature: f64) -> Option<f64> {
    if !molar_mass.is_finite()
        || molar_mass <= 0.0
        || !pressure.is_finite()
        || pressure < 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let value = pressure * molar_mass / (R_GAS * temperature);
    value.is_finite().then_some(value)
}

/// Molar volume of an ideal gas `V_m = R T/P` in `m^3/mol`.
pub fn molar_volume_ideal_gas(temperature: f64, pressure: f64) -> Option<f64> {
    if !temperature.is_finite() || temperature <= 0.0 || !pressure.is_finite() || pressure <= 0.0 {
        return None;
    }
    let value = R_GAS * temperature / pressure;
    value.is_finite().then_some(value)
}

/// Dalton's law: partial pressure `p_i = x_i P_total`.
pub fn dalton_partial_pressure(mole_fraction: f64, total_pressure: f64) -> Option<f64> {
    if !mole_fraction.is_finite()
        || !(0.0..=1.0).contains(&mole_fraction)
        || !total_pressure.is_finite()
        || total_pressure < 0.0
    {
        return None;
    }
    let value = mole_fraction * total_pressure;
    value.is_finite().then_some(value)
}

/// Graham's effusion-rate ratio `rate_a/rate_b = sqrt(M_b/M_a)`.
pub fn graham_effusion_rate_ratio(molar_mass_a: f64, molar_mass_b: f64) -> Option<f64> {
    if !molar_mass_a.is_finite()
        || molar_mass_a <= 0.0
        || !molar_mass_b.is_finite()
        || molar_mass_b <= 0.0
    {
        return None;
    }
    let value = (molar_mass_b / molar_mass_a).sqrt();
    value.is_finite().then_some(value)
}

/// Raoult's law: `p_solvent = x_solvent p_pure`.
pub fn raoult_vapor_pressure(solvent_mole_fraction: f64, pure_vapor_pressure: f64) -> Option<f64> {
    if !solvent_mole_fraction.is_finite()
        || !(0.0..=1.0).contains(&solvent_mole_fraction)
        || !pure_vapor_pressure.is_finite()
        || pure_vapor_pressure < 0.0
    {
        return None;
    }
    let value = solvent_mole_fraction * pure_vapor_pressure;
    value.is_finite().then_some(value)
}

/// Henry's law `c = k_H p`; the units of `k_H` set the concentration unit.
pub fn henry_law_concentration(henry_constant: f64, partial_pressure: f64) -> Option<f64> {
    if !henry_constant.is_finite()
        || henry_constant < 0.0
        || !partial_pressure.is_finite()
        || partial_pressure < 0.0
    {
        return None;
    }
    let value = henry_constant * partial_pressure;
    value.is_finite().then_some(value)
}

/// Van't Hoff osmotic pressure `Pi = i c R T`; `molarity` is in `mol/L`.
///
/// The factor 1000 converts the litre-based molarity to `mol/m^3`.
pub fn osmotic_pressure(molarity: f64, temperature: f64, van_t_hoff_factor: f64) -> Option<f64> {
    if !molarity.is_finite()
        || molarity < 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
        || !van_t_hoff_factor.is_finite()
        || van_t_hoff_factor <= 0.0
    {
        return None;
    }
    let value = van_t_hoff_factor * molarity * 1000.0 * R_GAS * temperature;
    value.is_finite().then_some(value)
}

/// Boiling-point elevation `Delta T_b = K_b m` (molality in `mol/kg`).
pub fn boiling_point_elevation(ebullioscopic_constant: f64, molality: f64) -> Option<f64> {
    if !ebullioscopic_constant.is_finite()
        || ebullioscopic_constant <= 0.0
        || !molality.is_finite()
        || molality < 0.0
    {
        return None;
    }
    let value = ebullioscopic_constant * molality;
    value.is_finite().then_some(value)
}

/// Freezing-point depression `Delta T_f = K_f m` (molality in `mol/kg`).
pub fn freezing_point_depression(cryoscopic_constant: f64, molality: f64) -> Option<f64> {
    if !cryoscopic_constant.is_finite()
        || cryoscopic_constant <= 0.0
        || !molality.is_finite()
        || molality < 0.0
    {
        return None;
    }
    let value = cryoscopic_constant * molality;
    value.is_finite().then_some(value)
}

/// Equilibrium constant `K = exp(-Delta G_standard/(R T))`.
pub fn equilibrium_constant_from_gibbs(delta_g_standard: f64, temperature: f64) -> Option<f64> {
    if !delta_g_standard.is_finite() || !temperature.is_finite() || temperature <= 0.0 {
        return None;
    }
    let value = (-delta_g_standard / (R_GAS * temperature)).exp();
    (value.is_finite() && value > 0.0).then_some(value)
}

/// Standard Gibbs energy `Delta G_standard = -R T ln K`.
pub fn gibbs_standard_from_equilibrium(equilibrium_constant: f64, temperature: f64) -> Option<f64> {
    if !equilibrium_constant.is_finite()
        || equilibrium_constant <= 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let value = -R_GAS * temperature * equilibrium_constant.ln();
    value.is_finite().then_some(value)
}

/// Reaction Gibbs energy `Delta G = Delta G_standard + R T ln Q`.
pub fn reaction_gibbs(
    delta_g_standard: f64,
    reaction_quotient: f64,
    temperature: f64,
) -> Option<f64> {
    if !delta_g_standard.is_finite()
        || !reaction_quotient.is_finite()
        || reaction_quotient <= 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let value = delta_g_standard + R_GAS * temperature * reaction_quotient.ln();
    value.is_finite().then_some(value)
}

/// Van't Hoff relation: `K2 = K1 exp[-Delta H/R (1/T2 - 1/T1)]`.
pub fn van_t_hoff_equilibrium(
    equilibrium_constant_1: f64,
    reaction_enthalpy: f64,
    temperature_1: f64,
    temperature_2: f64,
) -> Option<f64> {
    if !equilibrium_constant_1.is_finite()
        || equilibrium_constant_1 <= 0.0
        || !reaction_enthalpy.is_finite()
        || !temperature_1.is_finite()
        || temperature_1 <= 0.0
        || !temperature_2.is_finite()
        || temperature_2 <= 0.0
    {
        return None;
    }
    let exponent = -reaction_enthalpy / R_GAS * (1.0 / temperature_2 - 1.0 / temperature_1);
    let value = equilibrium_constant_1 * exponent.exp();
    (value.is_finite() && value > 0.0).then_some(value)
}

/// pH from hydrogen-ion concentration in `mol/L`: `pH = -log10 [H+]`.
pub fn ph_from_hydrogen_concentration(hydrogen_concentration: f64) -> Option<f64> {
    if !hydrogen_concentration.is_finite() || hydrogen_concentration <= 0.0 {
        return None;
    }
    let value = -hydrogen_concentration.log10();
    value.is_finite().then_some(value)
}

/// Hydrogen-ion concentration in `mol/L` from pH: `[H+] = 10^-pH`.
pub fn hydrogen_concentration_from_ph(ph: f64) -> Option<f64> {
    if !ph.is_finite() {
        return None;
    }
    let value = 10.0_f64.powf(-ph);
    (value.is_finite() && value > 0.0).then_some(value)
}

/// pOH from hydroxide-ion concentration in `mol/L`: `pOH = -log10 [OH-]`.
pub fn poh_from_hydroxide_concentration(hydroxide_concentration: f64) -> Option<f64> {
    if !hydroxide_concentration.is_finite() || hydroxide_concentration <= 0.0 {
        return None;
    }
    let value = -hydroxide_concentration.log10();
    value.is_finite().then_some(value)
}

/// `pKa = -log10 Ka`.
pub fn pka_from_ka(acid_dissociation_constant: f64) -> Option<f64> {
    if !acid_dissociation_constant.is_finite() || acid_dissociation_constant <= 0.0 {
        return None;
    }
    let value = -acid_dissociation_constant.log10();
    value.is_finite().then_some(value)
}

/// `Ka = 10^-pKa`.
pub fn ka_from_pka(pka: f64) -> Option<f64> {
    if !pka.is_finite() {
        return None;
    }
    let value = 10.0_f64.powf(-pka);
    (value.is_finite() && value > 0.0).then_some(value)
}

/// Henderson-Hasselbalch: `pH = pKa + log10([base]/[acid])`.
pub fn henderson_hasselbalch(
    pka: f64,
    base_concentration: f64,
    acid_concentration: f64,
) -> Option<f64> {
    if !pka.is_finite()
        || !base_concentration.is_finite()
        || base_concentration <= 0.0
        || !acid_concentration.is_finite()
        || acid_concentration <= 0.0
    {
        return None;
    }
    let value = pka + (base_concentration / acid_concentration).log10();
    value.is_finite().then_some(value)
}

/// Solubility of a 1:1 salt `s = sqrt(Ksp)` in `mol/L`.
pub fn solubility_from_ksp_1_1(solubility_product: f64) -> Option<f64> {
    if !solubility_product.is_finite() || solubility_product < 0.0 {
        return None;
    }
    let value = solubility_product.sqrt();
    value.is_finite().then_some(value)
}

/// Solubility product of a 1:1 salt `Ksp = s^2`.
pub fn ksp_from_solubility_1_1(solubility: f64) -> Option<f64> {
    if !solubility.is_finite() || solubility < 0.0 {
        return None;
    }
    let value = solubility * solubility;
    value.is_finite().then_some(value)
}

/// Zero-order concentration `c(t) = max(0, c0 - k t)`.
pub fn zero_order_concentration(
    initial_concentration: f64,
    rate_constant: f64,
    time: f64,
) -> Option<f64> {
    if !initial_concentration.is_finite()
        || initial_concentration < 0.0
        || !rate_constant.is_finite()
        || rate_constant < 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = (initial_concentration - rate_constant * time).max(0.0);
    value.is_finite().then_some(value)
}

/// First-order concentration `c(t) = c0 exp(-k t)`.
pub fn first_order_concentration(
    initial_concentration: f64,
    rate_constant: f64,
    time: f64,
) -> Option<f64> {
    if !initial_concentration.is_finite()
        || initial_concentration < 0.0
        || !rate_constant.is_finite()
        || rate_constant < 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = initial_concentration * (-rate_constant * time).exp();
    value.is_finite().then_some(value)
}

/// Second-order concentration `c(t) = c0/(1 + k c0 t)`.
pub fn second_order_concentration(
    initial_concentration: f64,
    rate_constant: f64,
    time: f64,
) -> Option<f64> {
    if !initial_concentration.is_finite()
        || initial_concentration < 0.0
        || !rate_constant.is_finite()
        || rate_constant < 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = initial_concentration / (1.0 + rate_constant * initial_concentration * time);
    value.is_finite().then_some(value)
}

/// Zero-order half-life `t_1/2 = c0/(2k)`.
pub fn zero_order_half_life(initial_concentration: f64, rate_constant: f64) -> Option<f64> {
    if !initial_concentration.is_finite()
        || initial_concentration < 0.0
        || !rate_constant.is_finite()
        || rate_constant <= 0.0
    {
        return None;
    }
    let value = initial_concentration / (2.0 * rate_constant);
    value.is_finite().then_some(value)
}

/// First-order half-life `t_1/2 = ln 2/k`.
pub fn first_order_half_life(rate_constant: f64) -> Option<f64> {
    if !rate_constant.is_finite() || rate_constant <= 0.0 {
        return None;
    }
    let value = LN_2 / rate_constant;
    value.is_finite().then_some(value)
}

/// Second-order half-life `t_1/2 = 1/(k c0)`.
pub fn second_order_half_life(initial_concentration: f64, rate_constant: f64) -> Option<f64> {
    if !initial_concentration.is_finite()
        || initial_concentration <= 0.0
        || !rate_constant.is_finite()
        || rate_constant <= 0.0
    {
        return None;
    }
    let value = 1.0 / (rate_constant * initial_concentration);
    value.is_finite().then_some(value)
}

/// Nernst equation `E = E0 - (R T/(n F)) ln Q`.
pub fn nernst_potential(
    standard_potential: f64,
    electrons: f64,
    reaction_quotient: f64,
    temperature: f64,
) -> Option<f64> {
    if !standard_potential.is_finite()
        || !electrons.is_finite()
        || electrons <= 0.0
        || !reaction_quotient.is_finite()
        || reaction_quotient <= 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let value =
        standard_potential - R_GAS * temperature / (electrons * FARADAY) * reaction_quotient.ln();
    value.is_finite().then_some(value)
}

/// Cell potential from Gibbs energy `E = -Delta G/(n F)`.
pub fn cell_potential_from_gibbs(gibbs_energy: f64, electrons: f64) -> Option<f64> {
    if !gibbs_energy.is_finite() || !electrons.is_finite() || electrons <= 0.0 {
        return None;
    }
    let value = -gibbs_energy / (electrons * FARADAY);
    value.is_finite().then_some(value)
}

/// Gibbs energy from cell potential `Delta G = -n F E`.
pub fn gibbs_from_cell_potential(cell_potential: f64, electrons: f64) -> Option<f64> {
    if !cell_potential.is_finite() || !electrons.is_finite() || electrons <= 0.0 {
        return None;
    }
    let value = -electrons * FARADAY * cell_potential;
    value.is_finite().then_some(value)
}

/// Faraday electrolysis mass `m = I t M/(n F)`; `molar_mass` is in `kg/mol`.
pub fn faraday_mass_deposited(
    current: f64,
    time: f64,
    molar_mass: f64,
    electrons: f64,
) -> Option<f64> {
    if !current.is_finite()
        || current < 0.0
        || !time.is_finite()
        || time < 0.0
        || !molar_mass.is_finite()
        || molar_mass <= 0.0
        || !electrons.is_finite()
        || electrons <= 0.0
    {
        return None;
    }
    let value = current * time * molar_mass / (electrons * FARADAY);
    value.is_finite().then_some(value)
}

/// Langmuir coverage `theta = K c/(1 + K c)`.
pub fn langmuir_coverage(equilibrium_constant: f64, concentration: f64) -> Option<f64> {
    if !equilibrium_constant.is_finite()
        || equilibrium_constant < 0.0
        || !concentration.is_finite()
        || concentration < 0.0
    {
        return None;
    }
    let product = equilibrium_constant * concentration;
    let value = product / (1.0 + product);
    value.is_finite().then_some(value)
}

/// Degree of polymerization `DP = M_polymer/M_monomer`.
pub fn degree_of_polymerization(polymer_molar_mass: f64, monomer_molar_mass: f64) -> Option<f64> {
    if !polymer_molar_mass.is_finite()
        || polymer_molar_mass <= 0.0
        || !monomer_molar_mass.is_finite()
        || monomer_molar_mass <= 0.0
    {
        return None;
    }
    let value = polymer_molar_mass / monomer_molar_mass;
    value.is_finite().then_some(value)
}

/// Carothers number-average degree of polymerization `Xn = 1/(1-p)`.
pub fn carothers_number_average(extent_of_reaction: f64) -> Option<f64> {
    if !extent_of_reaction.is_finite() || !(0.0..1.0).contains(&extent_of_reaction) {
        return None;
    }
    let value = 1.0 / (1.0 - extent_of_reaction);
    value.is_finite().then_some(value)
}

/// Gibbs energy `Delta G = Delta H - T Delta S`.
pub fn gibbs_free_energy(
    enthalpy_change: f64,
    temperature: f64,
    entropy_change: f64,
) -> Option<f64> {
    if !enthalpy_change.is_finite()
        || !temperature.is_finite()
        || temperature <= 0.0
        || !entropy_change.is_finite()
    {
        return None;
    }
    let value = enthalpy_change - temperature * entropy_change;
    value.is_finite().then_some(value)
}

/// Calorimetry heat `q = m c Delta T`.
pub fn calorimetry_heat(mass: f64, specific_heat: f64, temperature_change: f64) -> Option<f64> {
    if !mass.is_finite()
        || mass < 0.0
        || !specific_heat.is_finite()
        || specific_heat < 0.0
        || !temperature_change.is_finite()
    {
        return None;
    }
    let value = mass * specific_heat * temperature_change;
    value.is_finite().then_some(value)
}
