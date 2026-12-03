//! Fluid Mechanics — first-level discipline record.
//!
//! Aligned with the `scientists` module through `field_id = "fluid"`. Pure data plus a
//! `pub use` window for the formulas: this file re-exports every scientist's `formulas::`
//! entry points in this discipline, so `crate::disciplines::fluid::*` yields all of its
//! formulas. A name-colliding function keeps the first owner's binding (lexicographic order)
//! and later namesakes are re-exported under the `_<owner>` alias to avoid an E0252 duplicate
//! definition. It does not depend on Rapier / `WorldHandle`.

use super::Discipline;

/// Record of this discipline.
#[allow(dead_code)]
pub const DISCIPLINE: Discipline = Discipline {
    field_id: "fluid",
    name_zh: "流体力学",
    name_en: "Fluid Mechanics",
    parent_id: "",
    summary: "The motion of gases and liquids, turbulence and boundary layers",
    key_symbols: "Re, Mach, Bernoulli",
};

/// Re-export window for the formula functions of every scientist in this discipline (sorted lexicographically).
/// Later owners of a name-colliding function import it under the `_<owner>` alias, avoiding an E0252 duplicate definition.
///
/// It covers the `formulas` modules of the following scientists:
///   - `crate::scientists::archimedes::formulas`
///   - `crate::scientists::claude_louis_navier::formulas`
///   - `crate::scientists::daniel_bernoulli::formulas`
///   - `crate::scientists::ernst_mach::formulas`
///   - `crate::scientists::george_stokes::formulas`
///   - `crate::scientists::osborne_reynolds::formulas`
#[allow(unused_imports)]
pub use self::__formulas_reexports::*;

/// Private re-export relay module carrying every `pub use crate::scientists::...`.
/// The public layer is exposed only through the glob on the line above, which isolates the scope of `#[allow(unused_imports)]`.
mod __formulas_reexports {
    pub use crate::scientists::archimedes::formulas::archimedes_screw_lift;
    pub use crate::scientists::archimedes::formulas::buoyancy_force;
    pub use crate::scientists::archimedes::formulas::displaced_volume;
    pub use crate::scientists::archimedes::formulas::lever_balance;
    pub use crate::scientists::archimedes::formulas::specific_gravity;
    pub use crate::scientists::claude_louis_navier::formulas::atwood_number;
    pub use crate::scientists::claude_louis_navier::formulas::kelvin_helmholtz_growth_rate;
    pub use crate::scientists::claude_louis_navier::formulas::minor_loss_pressure_drop;
    pub use crate::scientists::claude_louis_navier::formulas::rayleigh_taylor_growth_rate;
    pub use crate::scientists::claude_louis_navier::formulas::water_hammer_pressure_surge;
    pub use crate::scientists::daniel_bernoulli::formulas::bernoulli_pressure;
    pub use crate::scientists::daniel_bernoulli::formulas::bernoulli_report;
    pub use crate::scientists::daniel_bernoulli::formulas::compute_surface_force;
    pub use crate::scientists::daniel_bernoulli::formulas::darcy_friction_factor;
    pub use crate::scientists::daniel_bernoulli::formulas::estimate_surface_force;
    pub use crate::scientists::daniel_bernoulli::formulas::flow_regime;
    pub use crate::scientists::daniel_bernoulli::formulas::re_n;
    pub use crate::scientists::ernst_mach::formulas::mach_angle;
    pub use crate::scientists::ernst_mach::formulas::mach_area;
    pub use crate::scientists::ernst_mach::formulas::mach_line_angle;
    pub use crate::scientists::ernst_mach::formulas::mach_number_simple;
    pub use crate::scientists::ernst_mach::formulas::supersonic_shock_angle;
    pub use crate::scientists::george_stokes::formulas::area_mach_ratio;
    pub use crate::scientists::george_stokes::formulas::bingham_stress;
    pub use crate::scientists::george_stokes::formulas::doublet_stream_function_2d;
    pub use crate::scientists::george_stokes::formulas::epsilon_equation_source;
    pub use crate::scientists::george_stokes::formulas::isentropic_density_ratio;
    pub use crate::scientists::george_stokes::formulas::isentropic_pressure_ratio;
    pub use crate::scientists::george_stokes::formulas::isentropic_temperature_ratio;
    pub use crate::scientists::george_stokes::formulas::k_epsilon_constants;
    pub use crate::scientists::george_stokes::formulas::k_epsilon_eddy_viscosity;
    pub use crate::scientists::george_stokes::formulas::k_epsilon_production;
    pub use crate::scientists::george_stokes::formulas::k_equation_source;
    pub use crate::scientists::george_stokes::formulas::normal_shock_density_ratio;
    pub use crate::scientists::george_stokes::formulas::normal_shock_downstream_mach;
    pub use crate::scientists::george_stokes::formulas::normal_shock_pressure_ratio;
    pub use crate::scientists::george_stokes::formulas::power_law_viscosity;
    pub use crate::scientists::george_stokes::formulas::prandtl_meyer_angle;
    pub use crate::scientists::george_stokes::formulas::source_potential_2d;
    pub use crate::scientists::george_stokes::formulas::turbulent_length_scale;
    pub use crate::scientists::george_stokes::formulas::turbulent_reynolds;
    pub use crate::scientists::osborne_reynolds::formulas::critical_velocity;
    pub use crate::scientists::osborne_reynolds::formulas::darcy_weisbach_pressure_drop;
    pub use crate::scientists::osborne_reynolds::formulas::reynolds_number_pipe;
    pub use crate::scientists::osborne_reynolds::formulas::turbulent_shear_stress;
}
