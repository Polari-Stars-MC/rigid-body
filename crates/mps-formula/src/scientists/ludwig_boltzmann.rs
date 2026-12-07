//! Ludwig Boltzmann — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "ludwig_boltzmann",
    name: "Ludwig Boltzmann",
    birth_year: Some(1844),
    death_year: Some(1906),
    field_id: "statistical",
    nationality: "Austrian",
    contribution: "Statistical mechanics; S=k·ln W",
    key_constants: "k_B",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    pub const G: f64 = crate::constants::G;
    use crate::math::finite_5;

    pub use crate::thermodynamics::{
        brayton_efficiency, carnot_efficiency, carnot_refrigeration_cop,
        clausius_clapeyron_pressure, diesel_efficiency, entropy_change_constant_pressure,
        entropy_change_constant_volume, heat_pump_cop, ideal_gas_pressure, ideal_gas_temperature,
        ideal_gas_volume, otto_efficiency, polytropic_pressure, polytropic_work, reynolds_number,
        van_der_waals_critical_point,
    };
    /// Van der Waals pressure: P = RT/(V-b) - a/V²
    pub fn van_der_waals_pressure(
        temperature: f64,
        molar_volume: f64,
        a: f64,
        b: f64,
    ) -> Option<f64> {
        if !finite_5(temperature, molar_volume, a, b, 0.0)
            || temperature <= 0.0
            || molar_volume <= 0.0
            || molar_volume <= b
            || a < 0.0
            || b < 0.0
        {
            return None;
        }
        let r = crate::constants::R_GAS;
        Some(r * temperature / (molar_volume - b) - a / (molar_volume * molar_volume))
    }

    /// Maxwell relation 1 is not evaluable from state scalars alone.
    ///
    /// An equation of state and thermodynamic derivatives are required; return
    /// `None` instead of presenting a silent zero as a computed result.
    pub fn maxwell_relation_1(
        _temperature: f64,
        _volume: f64,
        _entropy: f64,
        _pressure: f64,
    ) -> Option<f64> {
        None
    }

    /// Helmholtz free energy — see the note above (re-exported to keep the path stable).
    pub use crate::scientists::hermann_von_helmholtz::formulas::helmholtz_free_energy;
    /// Enthalpy / Helmholtz / Gibbs free energy — the implementations moved to
    /// `scientists::willard_gibbs::formulas` and
    /// `scientists::hermann_von_helmholtz::formulas`; they are re-exported with `pub use` here
    /// to keep the `mps_formula::scientists::ludwig_boltzmann::formulas::*` path stable.
    pub use crate::scientists::willard_gibbs::formulas::enthalpy;
    /// Gibbs free energy — see the note above (re-exported to keep the path stable).
    pub use crate::scientists::willard_gibbs::formulas::gibbs_free_energy;

    /// Joule-Thomson effect — implementation moved to
    /// `scientists::james_thomson::formulas`; re-exported here to preserve the
    /// existing `mps_formula::scientists::ludwig_boltzmann::formulas::*` path.
    pub use crate::scientists::james_thomson::formulas::joule_thomson_coefficient;
    pub use crate::scientists::james_thomson::formulas::joule_thomson_inversion_temperature;

    /// Debye heat capacity — the implementation moved to `scientists::peter_debye::formulas`;
    /// it is re-exported with `pub use` here to keep
    /// the `mps_formula::scientists::ludwig_boltzmann::formulas::*` path stable.
    pub use crate::scientists::peter_debye::formulas::debye_heat_capacity_low_t;

    /// Einstein heat capacity — the implementation moved to
    /// `scientists::albert_einstein::formulas`; it is re-exported with `pub use` here to keep
    /// the `mps_formula::scientists::ludwig_boltzmann::formulas::*` path stable.
    pub use crate::scientists::albert_einstein::formulas::einstein_heat_capacity;
}
