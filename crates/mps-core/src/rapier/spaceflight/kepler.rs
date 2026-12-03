//! `spaceflight::kepler` submodule — orbital-mechanics primitives (Kepler period/semi-major, elements↔state, Lambert, Hohmann, Tsiolkovsky, decay rate)
//!
//! Split out of the original 2610-line `spaceflight.rs`. See [`super`]
//! for the shared helpers (`finite`, `write_out`, `invalid_nan`, `cross`, `clamp_unit`)
//! and numeric constants (`EPS`, `SIGMA`, `SPEED_OF_LIGHT`, `PI/TAU`).
//! Every `extern "C" fn space_*` in this file retains its
//! `#[unsafe(no_mangle)]` name, signature, and behaviour — the crate-level
//! `pub use` in `super::mod` keeps ABI paths stable.

use super::*;

/// # Safety
/// `out_state` must be null or point to a valid, writable `StateVector`.
#[unsafe(no_mangle)]
pub extern "C" fn space_elements_to_state(
    elements: OrbitalElements,
    mu: f64,
    out_state: *mut StateVector,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[
            elements.semi_major_axis,
            elements.eccentricity,
            elements.inclination,
            elements.raan,
            elements.argument_of_periapsis,
            elements.true_anomaly,
            mu,
        ]) || mu <= 0.0
            || elements.semi_major_axis <= 0.0
            || elements.eccentricity < 0.0
            || elements.eccentricity >= 1.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid orbital elements");
            return Bool::FALSE;
        }

        let p = elements.semi_major_axis * (1.0 - elements.eccentricity * elements.eccentricity);
        if p <= 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid orbital semi-latus rectum");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::kepler::elements_to_state(elements, mu) {
            Some(value) => write_out(out_state, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid orbital elements");
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_transfer` must be null or point to a valid, writable `HohmannTransfer`.
#[unsafe(no_mangle)]
pub extern "C" fn space_hohmann_transfer(
    mu: f64,
    radius1: f64,
    radius2: f64,
    out_transfer: *mut HohmannTransfer,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[mu, radius1, radius2]) || mu <= 0.0 || radius1 <= 0.0 || radius2 <= 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "invalid Hohmann transfer parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::kepler::hohmann_transfer(mu, radius1, radius2) {
            Some(value) => write_out(out_transfer, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid Hohmann transfer parameters");
                Bool::FALSE
            }
        }
    })
}

/// Computes the orbital period from the gravitational parameter and semi-major axis
/// (Kepler's third law).
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_kepler_period(mu: f64, semi_major_axis: f64) -> f64 {
    ffi_guard(0.0, || {
        mps_formula::ffi::formula_result(mps_formula::spaceflight::kepler_period_checked(
            mu,
            semi_major_axis,
        ))
        .unwrap_or(f64::NAN)
    })
}

/// Computes the semi-major axis from the gravitational parameter and orbital period.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_kepler_semi_major_axis(mu: f64, period: f64) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[mu, period]) || mu <= 0.0 || period <= 0.0 {
            return invalid_nan("invalid Kepler semi-major-axis parameters");
        }
        clear_error();
        match mps_formula::spaceflight::kepler::kepler_semi_major_axis(mu, period) {
            Some(value) => value,
            None => invalid_nan("invalid Kepler semi-major-axis parameters"),
        }
    })
}

/// Computes the time of flight for an elliptic Lambert arc.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_lambert_time_elliptic(
    mu: f64,
    semi_major_axis: f64,
    alpha: f64,
    beta: f64,
    revolutions: u32,
) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[mu, semi_major_axis, alpha, beta]) || mu <= 0.0 || semi_major_axis <= 0.0 {
            return invalid_nan("invalid Lambert time parameters");
        }
        clear_error();
        match mps_formula::spaceflight::kepler::lambert_time_elliptic(
            mu,
            semi_major_axis,
            alpha,
            beta,
            revolutions,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid Lambert time parameters"),
        }
    })
}

/// Computes the semi-major axis decay rate due to atmospheric drag.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_semi_major_axis_decay_rate(
    semi_major_axis: f64,
    density: f64,
    drag_coefficient: f64,
    area: f64,
    mass: f64,
    mu: f64,
) -> f64 {
    ffi_guard(0.0, || {
        mps_formula::ffi::formula_result(
            mps_formula::spaceflight::semi_major_axis_decay_rate_checked(
                semi_major_axis,
                density,
                drag_coefficient,
                area,
                mass,
                mu,
            ),
        )
        .unwrap_or(f64::NAN)
    })
}

/// # Safety
/// `out_elements` must be null or point to a valid, writable `OrbitalElements`.
#[unsafe(no_mangle)]
pub extern "C" fn space_state_to_elements(
    state: StateVector,
    mu: f64,
    out_elements: *mut OrbitalElements,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(state.position)
            || !vec3_finite(state.velocity)
            || !mu.is_finite()
            || mu <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid state vector");
            return Bool::FALSE;
        }

        let r_vec = vec3_to_rapier(state.position);
        let v_vec = vec3_to_rapier(state.velocity);
        let r = r_vec.length();
        if r <= EPS {
            set_error(ERR_INVALID_ARGUMENT, "position magnitude is zero");
            return Bool::FALSE;
        }
        if cross(r_vec, v_vec).length() <= EPS {
            set_error(ERR_INVALID_ARGUMENT, "angular momentum magnitude is zero");
            return Bool::FALSE;
        }
        if (0.5 * v_vec.length_squared() - mu / r).abs() <= EPS {
            set_error(ERR_INVALID_ARGUMENT, "parabolic orbit is unsupported");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::kepler::state_to_elements(state, mu) {
            Some(value) => write_out(out_elements, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid state vector");
                Bool::FALSE
            }
        }
    })
}

/// Computes the Tsiolkovsky rocket equation delta-v.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_tsiolkovsky_delta_v(
    specific_impulse: f64,
    standard_gravity: f64,
    initial_mass: f64,
    final_mass: f64,
) -> f64 {
    ffi_guard(0.0, || {
        mps_formula::ffi::formula_result(mps_formula::spaceflight::tsiolkovsky_delta_v_checked(
            specific_impulse,
            standard_gravity,
            initial_mass,
            final_mass,
        ))
        .unwrap_or(f64::NAN)
    })
}
