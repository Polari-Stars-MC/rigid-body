//! `spaceflight::debris` submodule — SGP4 secular rates & debris collision probability
//!
//! Split out of the original 2610-line `spaceflight.rs`. See [`super`]
//! for the shared helpers (`finite`, `write_out`, `invalid_nan`, `cross`, `clamp_unit`)
//! and numeric constants (`EPS`, `SIGMA`, `SPEED_OF_LIGHT`, `PI/TAU`).
//! Every `extern "C" fn space_*` in this file retains its
//! `#[unsafe(no_mangle)]` name, signature, and behaviour — the crate-level
//! `pub use` in `super::mod` keeps ABI paths stable.

use super::*;

/// # Safety
/// `out_probability` must be null or point to a valid, writable `CollisionProbability`.
#[unsafe(no_mangle)]
pub extern "C" fn space_debris_collision_probability(
    miss_distance: f64,
    combined_radius: f64,
    sigma_radial: f64,
    sigma_intrack: f64,
    out_probability: *mut CollisionProbability,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[miss_distance, combined_radius, sigma_radial, sigma_intrack])
            || combined_radius < 0.0
            || sigma_radial <= 0.0
            || sigma_intrack <= 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid debris collision probability parameters",
            );
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::debris::debris_collision_probability(
            miss_distance,
            combined_radius,
            sigma_radial,
            sigma_intrack,
        ) {
            Some(value) => write_out(out_probability, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid debris collision probability parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_rates` must be null or point to a valid, writable `Sgp4SecularRates`.
#[unsafe(no_mangle)]
pub extern "C" fn space_sgp4_j2_secular_rates(
    semi_major_axis: f64,
    eccentricity: f64,
    inclination: f64,
    mean_motion: f64,
    equatorial_radius: f64,
    j2: f64,
    out_rates: *mut Sgp4SecularRates,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[
            semi_major_axis,
            eccentricity,
            inclination,
            mean_motion,
            equatorial_radius,
            j2,
        ]) || semi_major_axis <= 0.0
            || !(0.0..1.0).contains(&eccentricity)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid SGP4 secular parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::perturbation::sgp4_j2_secular_rates(
            semi_major_axis,
            eccentricity,
            inclination,
            mean_motion,
            equatorial_radius,
            j2,
        ) {
            Some(value) => write_out(out_rates, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid SGP4 secular parameters");
                Bool::FALSE
            }
        }
    })
}
