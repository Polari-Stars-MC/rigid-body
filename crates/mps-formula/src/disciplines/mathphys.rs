//! Mathematical Physics — first-level discipline record.
//!
//! Aligned with the `scientists` module through `field_id = "mathphys"`. Pure data plus a
//! `pub use` window for the formulas: this file re-exports every scientist's `formulas::`
//! entry points in this discipline, so `crate::disciplines::mathphys::*` yields all of its
//! formulas. A name-colliding function keeps the first owner's binding (lexicographic order)
//! and later namesakes are re-exported under the `_<owner>` alias to avoid an E0252 duplicate
//! definition. It does not depend on Rapier / `WorldHandle`.

use super::Discipline;

/// Record of this discipline.
#[allow(dead_code)]
pub const DISCIPLINE: Discipline = Discipline {
    field_id: "mathphys",
    name_zh: "数学物理",
    name_en: "Mathematical Physics",
    parent_id: "",
    summary: "The discipline that supplies mathematics for physics: Fourier analysis, geometry, equations",
    key_symbols: "Fourier, Riemannian",
};

/// Re-export window for the formula functions of every scientist in this discipline (sorted lexicographically).
/// Later owners of a name-colliding function import it under the `_<owner>` alias, avoiding an E0252 duplicate definition.
///
/// It covers the `formulas` modules of the following scientists:
///   - `crate::scientists::bernhard_riemann::formulas`
///   - `crate::scientists::carl_friedrich_gauss::formulas`
///   - `crate::scientists::henri_poincare::formulas`
///   - `crate::scientists::joseph_fourier::formulas`
#[allow(unused_imports)]
pub use self::__formulas_reexports::*;

/// Private re-export relay module carrying every `pub use crate::scientists::...`.
/// The public layer is exposed only through the glob on the line above, which isolates the scope of `#[allow(unused_imports)]`.
mod __formulas_reexports {
    pub use crate::scientists::bernhard_riemann::formulas::christoffel_gamma;
    pub use crate::scientists::bernhard_riemann::formulas::riemann_metric_distance;
    pub use crate::scientists::bernhard_riemann::formulas::riemann_zeta_two;
    pub use crate::scientists::carl_friedrich_gauss::formulas::normalized_legendre;
    pub use crate::scientists::henri_poincare::formulas::cosmological_redshift;
    pub use crate::scientists::henri_poincare::formulas::gravitational_redshift;
    pub use crate::scientists::henri_poincare::formulas::redshift_from_wavelengths;
    pub use crate::scientists::henri_poincare::formulas::relativistic_aberration;
    pub use crate::scientists::henri_poincare::formulas::relativistic_doppler_beaming_factor;
    pub use crate::scientists::henri_poincare::formulas::relativistic_doppler_longitudinal;
    pub use crate::scientists::henri_poincare::formulas::relativistic_doppler_transverse;
    pub use crate::scientists::henri_poincare::formulas::relativistic_energy_from_momentum;
    pub use crate::scientists::henri_poincare::formulas::relativistic_momentum;
    pub use crate::scientists::henri_poincare::formulas::relativistic_total_energy;
    pub use crate::scientists::joseph_fourier::formulas::convective_heat_flux;
    pub use crate::scientists::joseph_fourier::formulas::dittus_boelter_nusselt;
    pub use crate::scientists::joseph_fourier::formulas::heat_capacity_rate;
    pub use crate::scientists::joseph_fourier::formulas::homogeneous_void_fraction;
    pub use crate::scientists::joseph_fourier::formulas::htc_from_nusselt;
    pub use crate::scientists::joseph_fourier::formulas::lmtd_counter_flow;
    pub use crate::scientists::joseph_fourier::formulas::lmtd_parallel_flow;
    pub use crate::scientists::joseph_fourier::formulas::ntu;
    pub use crate::scientists::joseph_fourier::formulas::ntu_epsilon_counter_flow;
    pub use crate::scientists::joseph_fourier::formulas::prandtl_number;
    pub use crate::scientists::joseph_fourier::formulas::quality;
    pub use crate::scientists::joseph_fourier::formulas::view_factor_coaxial_disks;
    pub use crate::scientists::joseph_fourier::formulas::view_factor_parallel_rectangles;
    pub use crate::scientists::joseph_fourier::formulas::virial_second_coefficient;
}
