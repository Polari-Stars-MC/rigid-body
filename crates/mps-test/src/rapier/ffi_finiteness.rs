//! **Finiteness sweep** of the zero-reference C ABI (ROADMAP "still open" item 6).
//!
//! ## Why this file exists
//!
//! The roadmap's "still open" item 6 states it plainly:
//!
//! > **Correctness has no lower bound.** All-green tests only prove "nothing crashed, nothing changed", not "the math is right"...
//! > What is missing is analytic-solution comparisons, conservation-law assertions, and basic finiteness
//! > checks for entry points that have **neither a JNI binding nor a test reference**.
//!
//! The capability map counts **143 entry points** with neither a JNI binding nor a test reference. This file mechanistically
//! sweeps the **86** of them whose signature shape is strictly `Bool f(double…, double *out)`.
//!
//! ## What is checked
//!
//! Each entry point is fed 8 input vectors (normal values, spanning 6 orders of magnitude, zero, negative, `NaN`,
//! `INFINITY`), asserting:
//!
//! 1. **no panic** - a broken `ffi_guard` blows up here
//! 2. **when it returns `TRUE` the output must be finite** - this is the core. If a `NaN`/`Inf` input is silently
//!    accepted and produces a non-finite value, that entry point lacks input validation
//!
//! Returning `FALSE` is a **legitimate** result (input rejected) and is not asserted further - the valid domains differ per
//! entry point, so one common input cannot hit them all.
//!
//! ## This is not a proof that "the math is right"
//!
//! Finiteness is only the **lowest of lower bounds**. It cannot catch dimensional errors, inverted formulas or a missing coefficient.
//! Those need analytic-solution comparisons (for the method see the ~0033 batch).
//!
//! ## The remaining 57 entry points
//!
//! Entry points whose signatures need a `WorldHandle`, `int32_t`/`struct Bool` parameters, or several output pointers
//! are not uniform and cannot be table-driven. The `tyndall_*` ones already have scene-level tests; the rest are still uncovered,
//! and no surviving document lists them.

use mps_core::rapier::ffi::Bool;

type F0 = extern "C" fn(*mut f64) -> Bool;
type F1 = extern "C" fn(f64, *mut f64) -> Bool;
type F2 = extern "C" fn(f64, f64, *mut f64) -> Bool;
type F3 = extern "C" fn(f64, f64, f64, *mut f64) -> Bool;
type F4 = extern "C" fn(f64, f64, f64, f64, *mut f64) -> Bool;
type F5 = extern "C" fn(f64, f64, f64, f64, f64, *mut f64) -> Bool;

/// Input vector pool. The first four groups are "physically plausible" magnitudes, the last four are boundary and invalid values.
///
/// Only the first `arity` components are used, so short entry points reuse the same table.
const VECTORS: &[[f64; 6]] = &[
    // Typical physical magnitudes
    [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
    // First/second order mixed
    [0.5, 2.0, 1.0, 3.0, 1.0, 1.0],
    // Spanning 6 orders of magnitude
    [1e-3, 1e3, 1.0, 1e6, 0.5, 2.0],
    // Astronomical/microscopic magnitudes
    [1.989e30, 6.96e8, 3.0e8, 1.5e11, 5.97e24, 6.37e6],
    // All zero (usually an invalid domain)
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    // All negative (usually an invalid domain)
    [-1.0, -1.0, -1.0, -1.0, -1.0, -1.0],
    // NaN input
    [f64::NAN, 1.0, 1.0, 1.0, 1.0, 1.0],
    // Infinite input
    [f64::INFINITY, 1.0, 1.0, 1.0, 1.0, 1.0],
];

/// Record one violation (no panic, so a single run reports every problem).
fn record(violations: &mut Vec<String>, name: &str, ok: Bool, out: f64, args: &[f64]) {
    if ok == Bool::TRUE && !out.is_finite() {
        violations.push(format!(
            "{name} returned TRUE but output {out}, input {args:?}"
        ));
    }
}

/// Shared closing assertion for the scanners of all six arities.
fn finish(violations: Vec<String>) {
    assert!(
        violations.is_empty(),
        "found {} entry points returning TRUE while producing non-finite output:\n{:#?}",
        violations.len(),
        violations
    );
}

#[test]
fn zero_arg_entries_are_finite() {
    let mut v = Vec::new();
    for (name, f) in A0 {
        let mut out = f64::NAN;
        let ok = f(&mut out);
        record(&mut v, name, ok, out, &[]);
    }
    finish(v);
}

#[test]
fn one_arg_entries_are_finite() {
    let mut v = Vec::new();
    for (name, f) in A1 {
        for a in VECTORS {
            let mut out = f64::NAN;
            let ok = f(a[0], &mut out);
            record(&mut v, name, ok, out, &a[..1]);
        }
    }
    finish(v);
}

#[test]
fn two_arg_entries_are_finite() {
    let mut v = Vec::new();
    for (name, f) in A2 {
        for a in VECTORS {
            let mut out = f64::NAN;
            let ok = f(a[0], a[1], &mut out);
            record(&mut v, name, ok, out, &a[..2]);
        }
    }
    finish(v);
}

#[test]
fn three_arg_entries_are_finite() {
    let mut v = Vec::new();
    for (name, f) in A3 {
        for a in VECTORS {
            let mut out = f64::NAN;
            let ok = f(a[0], a[1], a[2], &mut out);
            record(&mut v, name, ok, out, &a[..3]);
        }
    }
    finish(v);
}

#[test]
fn four_arg_entries_are_finite() {
    let mut v = Vec::new();
    for (name, f) in A4 {
        for a in VECTORS {
            let mut out = f64::NAN;
            let ok = f(a[0], a[1], a[2], a[3], &mut out);
            record(&mut v, name, ok, out, &a[..4]);
        }
    }
    finish(v);
}

#[test]
fn five_arg_entries_are_finite() {
    let mut v = Vec::new();
    for (name, f) in A5 {
        for a in VECTORS {
            let mut out = f64::NAN;
            let ok = f(a[0], a[1], a[2], a[3], a[4], &mut out);
            record(&mut v, name, ok, out, &a[..5]);
        }
    }
    finish(v);
}
/// The table must be non-empty, otherwise the six tests above are "all green but test nothing".
#[test]
fn tables_cover_every_drivable_entry() {
    let total = A0.len() + A1.len() + A2.len() + A3.len() + A4.len() + A5.len();
    assert_eq!(
        total, 86,
        "the finiteness table should cover 86 table-drivable entry points, got {total}"
    );
}
const A0: &[(&str, F0)] = &[
    (
        "nuclear_dd_fusion_branch1_energy",
        mps_core::rapier::nucphys::nuclear_dd_fusion_branch1_energy,
    ),
    (
        "nuclear_dd_fusion_branch2_energy",
        mps_core::rapier::nucphys::nuclear_dd_fusion_branch2_energy,
    ),
    (
        "quantum_minimum_uncertainty_product",
        mps_core::rapier::qphys::quantum_minimum_uncertainty_product,
    ),
    (
        "quantum_variational_hydrogen_optimal_alpha",
        mps_core::rapier::qphys::quantum_variational_hydrogen_optimal_alpha,
    ),
];

const A1: &[(&str, F1)] = &[
    (
        "acoustics_maekawa_barrier_attenuation",
        mps_core::rapier::acoustics_ffi::acoustics_maekawa_barrier_attenuation,
    ),
    (
        "acoustics_thorp_absorption",
        mps_core::rapier::acoustics_ffi::acoustics_thorp_absorption,
    ),
    (
        "astrophysics_lane_emden_first_zero",
        mps_core::rapier::astrocalc::astrophysics_lane_emden_first_zero,
    ),
    (
        "astrophysics_main_sequence_lifetime",
        mps_core::rapier::astrocalc::astrophysics_main_sequence_lifetime,
    ),
    (
        "astrophysics_mass_radius_relation",
        mps_core::rapier::astrocalc::astrophysics_mass_radius_relation,
    ),
    (
        "electromagnetism_poynting_magnitude_plane_wave",
        mps_core::rapier::emag::electromagnetism_poynting_magnitude_plane_wave,
    ),
    (
        "electromagnetism_return_loss",
        mps_core::rapier::emag::electromagnetism_return_loss,
    ),
    (
        "nuclear_half_value_layer",
        mps_core::rapier::nucphys::nuclear_half_value_layer,
    ),
    (
        "nuclear_mean_lifetime",
        mps_core::rapier::nucphys::nuclear_mean_lifetime,
    ),
    (
        "quantum_angular_momentum_squared",
        mps_core::rapier::qphys::quantum_angular_momentum_squared,
    ),
    (
        "quantum_compton_wavelength_shift",
        mps_core::rapier::qphys::quantum_compton_wavelength_shift,
    ),
    (
        "quantum_photoelectric_threshold",
        mps_core::rapier::qphys::quantum_photoelectric_threshold,
    ),
    (
        "quantum_variational_hydrogen_energy",
        mps_core::rapier::qphys::quantum_variational_hydrogen_energy,
    ),
];

const A2: &[(&str, F2)] = &[
    (
        "acoustics_acoustic_impedance",
        mps_core::rapier::acoustics_ffi::acoustics_acoustic_impedance,
    ),
    (
        "acoustics_mass_law_tl",
        mps_core::rapier::acoustics_ffi::acoustics_mass_law_tl,
    ),
    (
        "astrophysics_binary_semi_major_axis",
        mps_core::rapier::astrocalc::astrophysics_binary_semi_major_axis,
    ),
    (
        "astrophysics_blackbody_spectral_radiance",
        mps_core::rapier::astrocalc::astrophysics_blackbody_spectral_radiance,
    ),
    (
        "astrophysics_eddington_luminosity",
        mps_core::rapier::astrocalc::astrophysics_eddington_luminosity,
    ),
    (
        "astrophysics_eddington_luminosity_solar",
        mps_core::rapier::astrocalc::astrophysics_eddington_luminosity_solar,
    ),
    (
        "astrophysics_mass_function",
        mps_core::rapier::astrocalc::astrophysics_mass_function,
    ),
    (
        "astrophysics_mass_luminosity_relation",
        mps_core::rapier::astrocalc::astrophysics_mass_luminosity_relation,
    ),
    (
        "astrophysics_nickel56_decay_luminosity",
        mps_core::rapier::astrocalc::astrophysics_nickel56_decay_luminosity,
    ),
    (
        "astrophysics_transit_depth",
        mps_core::rapier::astrocalc::astrophysics_transit_depth,
    ),
    (
        "electromagnetism_dipole_radiation_resistance",
        mps_core::rapier::emag::electromagnetism_dipole_radiation_resistance,
    ),
    (
        "electromagnetism_effective_aperture",
        mps_core::rapier::emag::electromagnetism_effective_aperture,
    ),
    (
        "electromagnetism_far_field_distance",
        mps_core::rapier::emag::electromagnetism_far_field_distance,
    ),
    (
        "electromagnetism_intrinsic_impedance",
        mps_core::rapier::emag::electromagnetism_intrinsic_impedance,
    ),
    (
        "electromagnetism_quarter_wave_transformer",
        mps_core::rapier::emag::electromagnetism_quarter_wave_transformer,
    ),
    (
        "electromagnetism_wavelength_in_medium",
        mps_core::rapier::emag::electromagnetism_wavelength_in_medium,
    ),
    (
        "nuclear_atomic_mass_approx",
        mps_core::rapier::nucphys::nuclear_atomic_mass_approx,
    ),
    (
        "nuclear_bethe_weizsaecker_binding_energy",
        mps_core::rapier::nucphys::nuclear_bethe_weizsaecker_binding_energy,
    ),
    (
        "nuclear_binding_energy_per_nucleon",
        mps_core::rapier::nucphys::nuclear_binding_energy_per_nucleon,
    ),
    (
        "nuclear_reaction_rate",
        mps_core::rapier::nucphys::nuclear_reaction_rate,
    ),
    (
        "nuclear_specific_activity",
        mps_core::rapier::nucphys::nuclear_specific_activity,
    ),
    (
        "quantum_compton_scattered_wavelength",
        mps_core::rapier::qphys::quantum_compton_scattered_wavelength,
    ),
    (
        "quantum_einstein_a_coefficient",
        mps_core::rapier::qphys::quantum_einstein_a_coefficient,
    ),
    (
        "quantum_fermi_golden_rule_linear",
        mps_core::rapier::qphys::quantum_fermi_golden_rule_linear,
    ),
    (
        "quantum_free_particle_energy",
        mps_core::rapier::qphys::quantum_free_particle_energy,
    ),
    (
        "quantum_photoelectric_max_kinetic",
        mps_core::rapier::qphys::quantum_photoelectric_max_kinetic,
    ),
    (
        "relativity_flat_universe_lookback_time",
        mps_core::rapier::rel::relativity_flat_universe_lookback_time,
    ),
    (
        "relativity_gw_frequency_derivative",
        mps_core::rapier::rel::relativity_gw_frequency_derivative,
    ),
    (
        "relativity_gw_inspiral_time_to_coalescence",
        mps_core::rapier::rel::relativity_gw_inspiral_time_to_coalescence,
    ),
    (
        "relativity_hawking_temperature",
        mps_core::rapier::rel::relativity_hawking_temperature,
    ),
    (
        "relativity_hubble_distance",
        mps_core::rapier::rel::relativity_hubble_distance,
    ),
    (
        "relativity_hubble_recession_velocity",
        mps_core::rapier::rel::relativity_hubble_recession_velocity,
    ),
    (
        "relativity_photon_sphere_radius",
        mps_core::rapier::rel::relativity_photon_sphere_radius,
    ),
    (
        "relativity_relativistic_aberration",
        mps_core::rapier::rel::relativity_relativistic_aberration,
    ),
    (
        "relativity_relativistic_doppler_beaming_factor",
        mps_core::rapier::rel::relativity_relativistic_doppler_beaming_factor,
    ),
    (
        "relativity_relativistic_doppler_transverse",
        mps_core::rapier::rel::relativity_relativistic_doppler_transverse,
    ),
    (
        "relativity_relativistic_energy_from_momentum",
        mps_core::rapier::rel::relativity_relativistic_energy_from_momentum,
    ),
    (
        "relativity_relativistic_momentum",
        mps_core::rapier::rel::relativity_relativistic_momentum,
    ),
    (
        "relativity_relativistic_total_energy",
        mps_core::rapier::rel::relativity_relativistic_total_energy,
    ),
    (
        "tyndall_mie_extinction_efficiency_exact",
        mps_core::rapier::emag::tyndall_mie_extinction_efficiency_exact,
    ),
    (
        "tyndall_mie_scattering_efficiency_best",
        mps_core::rapier::emag::tyndall_mie_scattering_efficiency_best,
    ),
    (
        "tyndall_mie_scattering_efficiency_exact",
        mps_core::rapier::emag::tyndall_mie_scattering_efficiency_exact,
    ),
];

const A3: &[(&str, F3)] = &[
    (
        "acoustics_eyring_rt60",
        mps_core::rapier::acoustics_ffi::acoustics_eyring_rt60,
    ),
    (
        "acoustics_sabine_rt60",
        mps_core::rapier::acoustics_ffi::acoustics_sabine_rt60,
    ),
    (
        "astrophysics_jeans_length",
        mps_core::rapier::astrocalc::astrophysics_jeans_length,
    ),
    (
        "astrophysics_jeans_mass",
        mps_core::rapier::astrocalc::astrophysics_jeans_mass,
    ),
    (
        "astrophysics_nfw_circular_velocity",
        mps_core::rapier::astrocalc::astrophysics_nfw_circular_velocity,
    ),
    (
        "astrophysics_nfw_density",
        mps_core::rapier::astrocalc::astrophysics_nfw_density,
    ),
    (
        "astrophysics_nfw_enclosed_mass",
        mps_core::rapier::astrocalc::astrophysics_nfw_enclosed_mass,
    ),
    (
        "electromagnetism_coaxial_cutoff_frequency",
        mps_core::rapier::emag::electromagnetism_coaxial_cutoff_frequency,
    ),
    (
        "electromagnetism_coaxial_impedance",
        mps_core::rapier::emag::electromagnetism_coaxial_impedance,
    ),
    (
        "electromagnetism_faraday_rotation",
        mps_core::rapier::emag::electromagnetism_faraday_rotation,
    ),
    (
        "electromagnetism_rayleigh_scattering_cross_section",
        mps_core::rapier::emag::electromagnetism_rayleigh_scattering_cross_section,
    ),
    (
        "electromagnetism_skin_depth",
        mps_core::rapier::emag::electromagnetism_skin_depth,
    ),
    (
        "quantum_rabi_oscillation_probability",
        mps_core::rapier::qphys::quantum_rabi_oscillation_probability,
    ),
    (
        "relativity_gravitational_redshift",
        mps_core::rapier::rel::relativity_gravitational_redshift,
    ),
    (
        "relativity_gw_strain_amplitude",
        mps_core::rapier::rel::relativity_gw_strain_amplitude,
    ),
    (
        "relativity_lense_thirring_angular_frequency",
        mps_core::rapier::rel::relativity_lense_thirring_angular_frequency,
    ),
    (
        "relativity_schwarzschild_effective_potential",
        mps_core::rapier::rel::relativity_schwarzschild_effective_potential,
    ),
    (
        "tyndall_single_scattering_albedo_complex",
        mps_core::rapier::emag::tyndall_single_scattering_albedo_complex,
    ),
];

const A4: &[(&str, F4)] = &[
    (
        "astrophysics_radial_velocity_semi_amplitude",
        mps_core::rapier::astrocalc::astrophysics_radial_velocity_semi_amplitude,
    ),
    (
        "astrophysics_ss73_disk_temperature",
        mps_core::rapier::astrocalc::astrophysics_ss73_disk_temperature,
    ),
    (
        "nuclear_four_factor_formula",
        mps_core::rapier::nucphys::nuclear_four_factor_formula,
    ),
    (
        "quantum_spin_orbit_energy",
        mps_core::rapier::qphys::quantum_spin_orbit_energy,
    ),
    (
        "relativity_einstein_radius",
        mps_core::rapier::rel::relativity_einstein_radius,
    ),
    (
        "relativity_gw_inspiral_snr",
        mps_core::rapier::rel::relativity_gw_inspiral_snr,
    ),
    (
        "relativity_kerr_ergosphere_radius",
        mps_core::rapier::rel::relativity_kerr_ergosphere_radius,
    ),
];

const A5: &[(&str, F5)] = &[
    (
        "electromagnetism_friis_power_received",
        mps_core::rapier::emag::electromagnetism_friis_power_received,
    ),
    (
        "relativity_kerr_frame_dragging_frequency",
        mps_core::rapier::rel::relativity_kerr_frame_dragging_frequency,
    ),
];
