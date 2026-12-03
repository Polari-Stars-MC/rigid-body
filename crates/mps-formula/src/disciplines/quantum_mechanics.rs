//! Quantum Mechanics — first-level discipline record.
//!
//! Aligned with the `scientists` module through `field_id = "quantum_mechanics"`. Pure data plus a
//! `pub use` window for the formulas: this file re-exports every scientist's `formulas::`
//! entry points in this discipline, so `crate::disciplines::quantum_mechanics::*` yields all of its
//! formulas. A name-colliding function keeps the first owner's binding (lexicographic order)
//! and later namesakes are re-exported under the `_<owner>` alias to avoid an E0252 duplicate
//! definition. It does not depend on Rapier / `WorldHandle`.

use super::Discipline;

/// Record of this discipline.
#[allow(dead_code)]
pub const DISCIPLINE: Discipline = Discipline {
    field_id: "quantum_mechanics",
    name_zh: "量子力学",
    name_en: "Quantum Mechanics",
    parent_id: "",
    summary: "The laws of motion of microscopic particles, described by wavefunctions and operators",
    key_symbols: "ħ, Schrödinger eq, [x,p]=iħ",
};

/// Re-export window for the formula functions of every scientist in this discipline (sorted lexicographically).
/// Later owners of a name-colliding function import it under the `_<owner>` alias, avoiding an E0252 duplicate definition.
///
/// It covers the `formulas` modules of the following scientists:
///   - `crate::scientists::enrico_fermi::formulas`
///   - `crate::scientists::erwin_schrodinger::formulas`
///   - `crate::scientists::max_planck::formulas`
///   - `crate::scientists::niels_bohr::formulas`
///   - `crate::scientists::paul_dirac::formulas`
///   - `crate::scientists::richard_feynman::formulas`
///   - `crate::scientists::satyendra_nath_bose::formulas`
///   - `crate::scientists::werner_heisenberg::formulas`
///   - `crate::scientists::wolfgang_pauli::formulas`
#[allow(unused_imports)]
pub use self::__formulas_reexports::*;

/// Private re-export relay module carrying every `pub use crate::scientists::...`.
/// The public layer is exposed only through the glob on the line above, which isolates the scope of `#[allow(unused_imports)]`.
mod __formulas_reexports {
    pub use crate::scientists::chen_ning_yang::formulas::superconducting_flux_quantum;
    pub use crate::scientists::chen_ning_yang::formulas::weak_parity_asymmetry;
    pub use crate::scientists::chen_ning_yang::formulas::yang_baxter_weight;
    pub use crate::scientists::chen_ning_yang::formulas::yang_mills_coupling;
    pub use crate::scientists::enrico_fermi::formulas::*;
    pub use crate::scientists::erwin_schrodinger::formulas::angular_momentum_squared;
    pub use crate::scientists::erwin_schrodinger::formulas::coherent_state_alpha;
    pub use crate::scientists::erwin_schrodinger::formulas::coherent_state_photon_probability;
    pub use crate::scientists::erwin_schrodinger::formulas::free_particle_energy;
    pub use crate::scientists::erwin_schrodinger::formulas::free_particle_wave_function;
    pub use crate::scientists::erwin_schrodinger::formulas::harmonic_oscillator_energy;
    pub use crate::scientists::erwin_schrodinger::formulas::infinite_well_energy;
    pub use crate::scientists::erwin_schrodinger::formulas::infinite_well_probability_density;
    pub use crate::scientists::erwin_schrodinger::formulas::infinite_well_wave_function;
    pub use crate::scientists::erwin_schrodinger::formulas::probability_current;
    pub use crate::scientists::erwin_schrodinger::formulas::spherical_harmonic_real;
    pub use crate::scientists::erwin_schrodinger::formulas::time_evolution_phase;
    pub use crate::scientists::max_planck::formulas::einstein_a_coefficient;
    pub use crate::scientists::max_planck::formulas::fine_structure_constant;
    pub use crate::scientists::max_planck::formulas::landau_level;
    pub use crate::scientists::max_planck::formulas::planck_energy;
    pub use crate::scientists::max_planck::formulas::planck_length;
    pub use crate::scientists::max_planck::formulas::planck_mass;
    pub use crate::scientists::max_planck::formulas::planck_radiation_spectral_density;
    pub use crate::scientists::max_planck::formulas::planck_time;
    pub use crate::scientists::niels_bohr::formulas::angular_momentum_quantum;
    pub use crate::scientists::niels_bohr::formulas::bohr_magneton;
    pub use crate::scientists::niels_bohr::formulas::bohr_radius;
    pub use crate::scientists::niels_bohr::formulas::hydrogen_energy_level;
    pub use crate::scientists::niels_bohr::formulas::hydrogen_orbital_radius;
    pub use crate::scientists::niels_bohr::formulas::hydrogen_transition_wavelength;
    pub use crate::scientists::niels_bohr::formulas::rydberg_energy;
    pub use crate::scientists::other::formulas::de_broglie_wavelength;
    pub use crate::scientists::paul_dirac::formulas::clebsch_gordan_allowed;
    pub use crate::scientists::paul_dirac::formulas::compton_scattered_wavelength;
    pub use crate::scientists::paul_dirac::formulas::compton_wavelength_shift;
    pub use crate::scientists::paul_dirac::formulas::dirac_equation_energy;
    pub use crate::scientists::paul_dirac::formulas::rabi_oscillation_probability;
    pub use crate::scientists::richard_feynman::formulas::born_yukawa_cross_section;
    pub use crate::scientists::richard_feynman::formulas::degenerate_perturbation_2x2;
    pub use crate::scientists::richard_feynman::formulas::spin_orbit_energy;
    pub use crate::scientists::richard_feynman::formulas::variational_hydrogen_energy;
    pub use crate::scientists::richard_feynman::formulas::variational_hydrogen_optimal_alpha;
    pub use crate::scientists::satyendra_nath_bose::formulas::bose_einstein_critical_temperature;
    pub use crate::scientists::satyendra_nath_bose::formulas::bose_einstein_distribution;
    pub use crate::scientists::satyendra_nath_bose::formulas::bose_number_density;
    pub use crate::scientists::satyendra_nath_bose::formulas::phonon_thermal_wavelength;
    pub use crate::scientists::werner_heisenberg::formulas::heisenberg_uncertainty_satisfied;
    pub use crate::scientists::werner_heisenberg::formulas::minimum_uncertainty_product;
    pub use crate::scientists::werner_heisenberg::formulas::uncertainty_energy_time;
    pub use crate::scientists::werner_heisenberg::formulas::uncertainty_momentum;
    pub use crate::scientists::wolfgang_pauli::formulas::pauli_sigma_x;
    pub use crate::scientists::wolfgang_pauli::formulas::pauli_sigma_y;
    pub use crate::scientists::wolfgang_pauli::formulas::pauli_sigma_z;
    pub use crate::scientists::wolfgang_pauli::formulas::spin_expectation;
}
