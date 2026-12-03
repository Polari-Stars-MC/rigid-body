//! `spaceflight::rotation` submodule — attitude determination & control (quaternion derivative, Euler, CMG, TRIAD, EKF, least-squares, magnetic torquers, surface charging)
//!
//! Split out of the original 2610-line `spaceflight.rs`. See [`super`]
//! for the shared helpers (`finite`, `write_out`, `invalid_nan`, `cross`, `clamp_unit`)
//! and numeric constants (`EPS`, `SIGMA`, `SPEED_OF_LIGHT`, `PI/TAU`).
//! Every `extern "C" fn space_*` in this file retains its
//! `#[unsafe(no_mangle)]` name, signature, and behaviour — the crate-level
//! `pub use` in `super::mod` keeps ABI paths stable.

use crate::rapier::ffi::types::world_mut;

use super::*;

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_exchange` must be null or point to a valid, writable `CmgExchange`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_cmg_torque_to_body(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    gimbal_axis: Vec3,
    wheel_momentum: Vec3,
    gimbal_rate: f64,
    wake_up: Bool,
    out_exchange: *mut CmgExchange,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = world
            .inner
            .bodies
            .get_mut(unpack_rigid_body_handle(body_handle))
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        let mut exchange = CmgExchange::default();
        if space_cmg_exchange(gimbal_axis, wheel_momentum, gimbal_rate, &mut exchange)
            == Bool::FALSE
        {
            return Bool::FALSE;
        }
        body.add_torque(vec3_to_rapier(exchange.body_torque), wake_up.0 != 0);
        write_optional_out(out_exchange, exchange);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_exchange` must be null or point to a valid, writable `CmgExchange`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_cmg_torque_to_body_flag(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    gimbal_axis: Vec3,
    wheel_momentum: Vec3,
    gimbal_rate: f64,
    wake_up: Bool,
    out_exchange: *mut CmgExchange,
) -> u8 {
    ffi_guard(0, || {
        space_apply_cmg_torque_to_body(
            world,
            body_handle,
            gimbal_axis,
            wheel_momentum,
            gimbal_rate,
            wake_up,
            out_exchange,
        )
        .0
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_dipole` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_magnetic_torquer_to_body(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    commanded_torque: Vec3,
    magnetic_field: Vec3,
    max_dipole: f64,
    wake_up: Bool,
    out_dipole: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(body) = world
            .inner
            .bodies
            .get_mut(unpack_rigid_body_handle(body_handle))
        else {
            set_error(ERR_NOT_FOUND, "body was not found");
            return Bool::FALSE;
        };
        let mut dipole = Vec3::default();
        if space_magnetic_torquer_dipole(commanded_torque, magnetic_field, max_dipole, &mut dipole)
            == Bool::FALSE
        {
            return Bool::FALSE;
        }
        let torque = cross(vec3_to_rapier(dipole), vec3_to_rapier(magnetic_field));
        body.add_torque(torque, wake_up.0 != 0);
        write_optional_out(out_dipole, dipole);
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
/// `world` must be a valid pointer to a `WorldHandle` created by this library.
/// `out_dipole` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_apply_magnetic_torquer_to_body_flag(
    world: *mut WorldHandle,
    body_handle: RigidBodyHandleRaw,
    commanded_torque: Vec3,
    magnetic_field: Vec3,
    max_dipole: f64,
    wake_up: Bool,
    out_dipole: *mut Vec3,
) -> u8 {
    ffi_guard(0, || {
        space_apply_magnetic_torquer_to_body(
            world,
            body_handle,
            commanded_torque,
            magnetic_field,
            max_dipole,
            wake_up,
            out_dipole,
        )
        .0
    })
}

/// # Safety
/// `out_exchange` must be null or point to a valid, writable `CmgExchange`.
#[unsafe(no_mangle)]
pub extern "C" fn space_cmg_exchange(
    gimbal_axis: Vec3,
    wheel_momentum: Vec3,
    gimbal_rate: f64,
    out_exchange: *mut CmgExchange,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(gimbal_axis) || !vec3_finite(wheel_momentum) || !gimbal_rate.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "invalid CMG parameters");
            return Bool::FALSE;
        }
        if vec3_to_rapier(gimbal_axis).try_normalize().is_none() {
            set_error(ERR_INVALID_ARGUMENT, "CMG gimbal axis is zero");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::rotation::cmg_exchange(
            gimbal_axis,
            wheel_momentum,
            gimbal_rate,
        ) {
            Some(value) => write_out(out_exchange, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid CMG parameters");
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_inverse` must be null or point to a valid, writable `CmgRobustInverse`.
#[unsafe(no_mangle)]
pub extern "C" fn space_cmg_robust_pseudoinverse_diag(
    jacobian_diag: Vec3,
    desired_torque: Vec3,
    damping: f64,
    out_inverse: *mut CmgRobustInverse,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(jacobian_diag)
            || !vec3_finite(desired_torque)
            || !damping.is_finite()
            || damping < 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid CMG robust inverse parameters",
            );
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::rotation::cmg_robust_pseudoinverse_diag(
            jacobian_diag,
            desired_torque,
            damping,
        ) {
            Some(value) => write_out(out_inverse, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid CMG robust inverse parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// Computes the scalar Kalman gain.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_ekf_gain_scalar(
    covariance: f64,
    measurement_jacobian: f64,
    measurement_noise: f64,
) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[covariance, measurement_jacobian, measurement_noise])
            || covariance < 0.0
            || measurement_noise < 0.0
        {
            return invalid_nan("invalid EKF gain parameters");
        }
        let innovation_covariance =
            measurement_jacobian * covariance * measurement_jacobian + measurement_noise;
        if innovation_covariance <= EPS {
            return invalid_nan("invalid EKF innovation covariance");
        }
        clear_error();
        match mps_formula::spaceflight::rotation::ekf_gain_scalar(
            covariance,
            measurement_jacobian,
            measurement_noise,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid EKF gain parameters"),
        }
    })
}

/// # Safety
/// `out_prediction` must be null or point to a valid, writable `ScalarKalman`.
#[unsafe(no_mangle)]
pub extern "C" fn space_ekf_predict_scalar(
    state: f64,
    covariance: f64,
    nonlinear_delta: f64,
    jacobian: f64,
    process_noise: f64,
    out_prediction: *mut ScalarKalman,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[state, covariance, nonlinear_delta, jacobian, process_noise])
            || covariance < 0.0
            || process_noise < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid EKF prediction parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::rotation::ekf_predict_scalar(
            state,
            covariance,
            nonlinear_delta,
            jacobian,
            process_noise,
        ) {
            Some(value) => write_out(out_prediction, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid EKF prediction parameters");
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_update` must be null or point to a valid, writable `ScalarKalman`.
#[unsafe(no_mangle)]
pub extern "C" fn space_ekf_update_scalar(
    predicted_state: f64,
    predicted_covariance: f64,
    measurement: f64,
    predicted_measurement: f64,
    kalman_gain: f64,
    measurement_jacobian: f64,
    out_update: *mut ScalarKalman,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[
            predicted_state,
            predicted_covariance,
            measurement,
            predicted_measurement,
            kalman_gain,
            measurement_jacobian,
        ]) || predicted_covariance < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid EKF update parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::rotation::ekf_update_scalar(
            predicted_state,
            predicted_covariance,
            measurement,
            predicted_measurement,
            kalman_gain,
            measurement_jacobian,
        ) {
            Some(value) => write_out(out_update, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid EKF update parameters");
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_attitude` must be null or point to a valid, writable `LeastSquaresAttitude`.
#[unsafe(no_mangle)]
pub extern "C" fn space_least_squares_attitude_two_vector(
    body_primary: Vec3,
    body_secondary: Vec3,
    reference_primary: Vec3,
    reference_secondary: Vec3,
    out_attitude: *mut LeastSquaresAttitude,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let mut quat = Quat::default();
        if space_triad_attitude(
            body_primary,
            body_secondary,
            reference_primary,
            reference_secondary,
            &mut quat,
        ) != Bool::TRUE
        {
            return Bool::FALSE;
        }
        write_out(
            out_attitude,
            LeastSquaresAttitude {
                attitude: quat,
                rms_error: 0.0,
            },
        )
    })
}

/// # Safety
/// `out_dipole` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_magnetic_torquer_dipole(
    commanded_torque: Vec3,
    magnetic_field: Vec3,
    max_dipole: f64,
    out_dipole: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(commanded_torque)
            || !vec3_finite(magnetic_field)
            || !max_dipole.is_finite()
            || max_dipole < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid magnetic torquer parameters");
            return Bool::FALSE;
        }
        let b = vec3_to_rapier(magnetic_field);
        if b.length_squared() <= EPS {
            set_error(ERR_INVALID_ARGUMENT, "magnetic field is zero");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::rotation::magnetic_torquer_dipole(
            commanded_torque,
            magnetic_field,
            max_dipole,
        ) {
            Some(value) => write_out(out_dipole, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid magnetic torquer parameters");
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_derivative` must be null or point to a valid, writable `QuaternionDerivative`.
#[unsafe(no_mangle)]
pub extern "C" fn space_quaternion_derivative(
    attitude: Quat,
    angular_velocity: Vec3,
    out_derivative: *mut QuaternionDerivative,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[attitude.i, attitude.j, attitude.k, attitude.w])
            || !vec3_finite(angular_velocity)
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid quaternion kinematics parameters",
            );
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::rotation::quaternion_derivative(attitude, angular_velocity)
        {
            Some(value) => write_out(out_derivative, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid quaternion kinematics parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_derivative` must be null or point to a valid, writable `RigidBodyEulerDerivative`.
#[unsafe(no_mangle)]
pub extern "C" fn space_rigid_body_euler_derivative(
    inertia_diag: Vec3,
    angular_velocity: Vec3,
    torque: Vec3,
    out_derivative: *mut RigidBodyEulerDerivative,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(inertia_diag)
            || !vec3_finite(angular_velocity)
            || !vec3_finite(torque)
            || inertia_diag.x <= 0.0
            || inertia_diag.y <= 0.0
            || inertia_diag.z <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid Euler rigid-body parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::rotation::rigid_body_euler_derivative(
            inertia_diag,
            angular_velocity,
            torque,
        ) {
            Some(value) => write_out(out_derivative, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid Euler rigid-body parameters");
                Bool::FALSE
            }
        }
    })
}

/// Computes the PD control torque for a solar array drive.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_solar_array_pd_torque(
    angle_error: f64,
    rate_error: f64,
    kp: f64,
    kd: f64,
) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[angle_error, rate_error, kp, kd]) {
            return invalid_nan("invalid solar array PD parameters");
        }
        clear_error();
        match mps_formula::spaceflight::rotation::solar_array_pd_torque(
            angle_error,
            rate_error,
            kp,
            kd,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid solar array PD parameters"),
        }
    })
}

/// Computes the net spacecraft surface charging current balance.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_surface_charging_current_balance(
    photo_current: f64,
    secondary_current: f64,
    backscatter_current: f64,
    electron_current: f64,
    ion_current: f64,
) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[
            photo_current,
            secondary_current,
            backscatter_current,
            electron_current,
            ion_current,
        ]) {
            return invalid_nan("invalid surface charging current parameters");
        }
        clear_error();
        match mps_formula::spaceflight::debris::surface_charging_current_balance(
            photo_current,
            secondary_current,
            backscatter_current,
            electron_current,
            ion_current,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid surface charging current parameters"),
        }
    })
}

/// # Safety
/// `out_attitude` must be null or point to a valid, writable `Quat`.
#[unsafe(no_mangle)]
pub extern "C" fn space_triad_attitude(
    body_primary: Vec3,
    body_secondary: Vec3,
    reference_primary: Vec3,
    reference_secondary: Vec3,
    out_attitude: *mut Quat,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !triad_pair_is_valid(body_primary, body_secondary) {
            set_error(ERR_INVALID_ARGUMENT, "invalid TRIAD body vectors");
            return Bool::FALSE;
        }
        if !triad_pair_is_valid(reference_primary, reference_secondary) {
            set_error(ERR_INVALID_ARGUMENT, "invalid TRIAD reference vectors");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::rotation::triad_attitude(
            body_primary,
            body_secondary,
            reference_primary,
            reference_secondary,
        ) {
            Some(value) => write_out(out_attitude, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid TRIAD vectors");
                Bool::FALSE
            }
        }
    })
}

/// Returns `true` when the `(a, b)` pair spans a usable TRIAD basis, i.e. both
/// a normalised primary and the transverse axis built from it exist.
///
/// Only used to keep the distinct body/reference error messages of
/// [`space_triad_attitude`]; the quaternion itself comes from
/// `mps_formula::spaceflight::rotation::triad_attitude`.
fn triad_pair_is_valid(a: Vec3, b: Vec3) -> bool {
    let Some(t1) = vec3_to_rapier(a).try_normalize() else {
        return false;
    };
    cross(t1, vec3_to_rapier(b)).try_normalize().is_some()
}
