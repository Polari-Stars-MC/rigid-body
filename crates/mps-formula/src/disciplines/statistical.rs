//! Thermodynamics & Statistical Physics — first-level discipline record.
//!
//! Aligned with the `scientists` module through `field_id = "statistical"`. Pure data plus a
//! `pub use` window for the formulas: this file re-exports every scientist's `formulas::`
//! entry points in this discipline, so `crate::disciplines::statistical::*` yields all of its
//! formulas. A name-colliding function keeps the first owner's binding (lexicographic order)
//! and later namesakes are re-exported under the `_<owner>` alias to avoid an E0252 duplicate
//! definition. It does not depend on Rapier / `WorldHandle`.

use super::Discipline;

/// Record of this discipline.
#[allow(dead_code)]
pub const DISCIPLINE: Discipline = Discipline {
    field_id: "statistical",
    name_zh: "热力学与统计物理",
    name_en: "Thermodynamics & Statistical Physics",
    parent_id: "",
    summary: "Heat, work, entropy and the statistical behaviour of many particles",
    key_symbols: "k_B, S, Carnot",
};

/// Re-export window for the formula functions of every scientist in this discipline (sorted lexicographically).
/// Later owners of a name-colliding function import it under the `_<owner>` alias, avoiding an E0252 duplicate definition.
///
/// It covers the `formulas` modules of the following scientists:
///   - `crate::scientists::james_watt::formulas`
///   - `crate::scientists::lord_kelvin::formulas`
///   - `crate::scientists::ludwig_boltzmann::formulas`
///   - `crate::scientists::rudolf_clausius::formulas`
///   - `crate::scientists::sadi_carnot::formulas`
#[allow(unused_imports)]
pub use self::__formulas_reexports::*;

/// Private re-export relay module carrying every `pub use crate::scientists::...`.
/// The public layer is exposed only through the glob on the line above, which isolates the scope of `#[allow(unused_imports)]`.
mod __formulas_reexports {
    pub use crate::scientists::albert_einstein::formulas::einstein_heat_capacity;
    pub use crate::scientists::hermann_von_helmholtz::formulas::helmholtz_free_energy;
    pub use crate::scientists::james_thomson::formulas::joule_thomson_coefficient;
    pub use crate::scientists::james_thomson::formulas::joule_thomson_inversion_temperature;
    pub use crate::scientists::james_watt::formulas::governor_speed;
    pub use crate::scientists::james_watt::formulas::horsepower_metric;
    pub use crate::scientists::james_watt::formulas::mechanical_efficiency;
    pub use crate::scientists::james_watt::formulas::rotational_work;
    pub use crate::scientists::lord_kelvin::formulas::prandtl_number;
    pub use crate::scientists::ludwig_boltzmann::formulas::brayton_efficiency;
    pub use crate::scientists::ludwig_boltzmann::formulas::carnot_efficiency;
    pub use crate::scientists::ludwig_boltzmann::formulas::carnot_refrigeration_cop;
    pub use crate::scientists::ludwig_boltzmann::formulas::clausius_clapeyron_pressure;
    pub use crate::scientists::ludwig_boltzmann::formulas::diesel_efficiency;
    pub use crate::scientists::ludwig_boltzmann::formulas::entropy_change_constant_pressure;
    pub use crate::scientists::ludwig_boltzmann::formulas::entropy_change_constant_volume;
    pub use crate::scientists::ludwig_boltzmann::formulas::heat_pump_cop;
    pub use crate::scientists::ludwig_boltzmann::formulas::ideal_gas_pressure;
    pub use crate::scientists::ludwig_boltzmann::formulas::ideal_gas_temperature;
    pub use crate::scientists::ludwig_boltzmann::formulas::ideal_gas_volume;
    pub use crate::scientists::ludwig_boltzmann::formulas::maxwell_relation_1;
    pub use crate::scientists::ludwig_boltzmann::formulas::otto_efficiency;
    pub use crate::scientists::ludwig_boltzmann::formulas::polytropic_pressure;
    pub use crate::scientists::ludwig_boltzmann::formulas::polytropic_work;
    pub use crate::scientists::ludwig_boltzmann::formulas::reynolds_number;
    pub use crate::scientists::ludwig_boltzmann::formulas::van_der_waals_critical_point;
    pub use crate::scientists::ludwig_boltzmann::formulas::van_der_waals_pressure;
    pub use crate::scientists::peter_debye::formulas::debye_heat_capacity_low_t;
    pub use crate::scientists::rudolf_clausius::formulas::clausius_clapeyron_pressure as clausius_clapeyron_pressure_rudolf_clausius;
    pub use crate::scientists::sadi_carnot::formulas::brayton_efficiency as brayton_efficiency_sadi_carnot;
    pub use crate::scientists::sadi_carnot::formulas::carnot_efficiency as carnot_efficiency_sadi_carnot;
    pub use crate::scientists::sadi_carnot::formulas::carnot_refrigeration_cop as carnot_refrigeration_cop_sadi_carnot;
    pub use crate::scientists::sadi_carnot::formulas::diesel_efficiency as diesel_efficiency_sadi_carnot;
    pub use crate::scientists::sadi_carnot::formulas::heat_pump_cop as heat_pump_cop_sadi_carnot;
    pub use crate::scientists::sadi_carnot::formulas::otto_efficiency as otto_efficiency_sadi_carnot;
    pub use crate::scientists::willard_gibbs::formulas::enthalpy;
    pub use crate::scientists::willard_gibbs::formulas::gibbs_free_energy;
}
