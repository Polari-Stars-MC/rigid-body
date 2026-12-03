//! `spaceflight::dynamics` submodule — relative motion & guidance (Clohessy-Wiltshire, dh-transform, manipulator, flexible, slosh, docking, mass props, bang-off-bang, variational)
//!
//! Split out of the original 2610-line `spaceflight.rs`. See [`super`]
//! for the shared helpers (`finite`, `write_out`, `invalid_nan`, `cross`, `clamp_unit`)
//! and numeric constants (`EPS`, `SIGMA`, `SPEED_OF_LIGHT`, `PI/TAU`).
//! Every `extern "C" fn space_*` in this file retains its
//! `#[unsafe(no_mangle)]` name, signature, and behaviour — the crate-level
//! `pub use` in `super::mod` keeps ABI paths stable.

use super::*;

/// Computes the first (base) joint angle of a planar arm from the wrist position.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_arm_first_joint_inverse(wrist_x: f64, wrist_y: f64) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[wrist_x, wrist_y]) || (wrist_x.abs() <= EPS && wrist_y.abs() <= EPS) {
            return invalid_nan("invalid first joint inverse parameters");
        }
        clear_error();
        match mps_formula::spaceflight::dynamics::arm_first_joint_inverse(wrist_x, wrist_y) {
            Some(value) => value,
            None => invalid_nan("invalid first joint inverse parameters"),
        }
    })
}

/// Computes the third joint angle of a planar arm via the law of cosines.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_arm_third_joint_angle(
    planar_radius: f64,
    vertical_offset: f64,
    link2: f64,
    link3: f64,
    elbow_up: Bool,
) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[planar_radius, vertical_offset, link2, link3]) || link2 <= 0.0 || link3 <= 0.0
        {
            return invalid_nan("invalid third joint inverse parameters");
        }
        let c3 = (planar_radius * planar_radius + vertical_offset * vertical_offset
            - link2 * link2
            - link3 * link3)
            / (2.0 * link2 * link3);
        if !(-1.0..=1.0).contains(&c3) {
            return invalid_nan("third joint target is unreachable");
        }
        clear_error();
        match mps_formula::spaceflight::dynamics::arm_third_joint_angle(
            planar_radius,
            vertical_offset,
            link2,
            link3,
            elbow_up.0 != 0,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid third joint inverse parameters"),
        }
    })
}

/// # Safety
/// `out_command` must be null or point to a valid, writable `Vec3`.
#[unsafe(no_mangle)]
pub extern "C" fn space_artificial_potential_guidance(
    position: Vec3,
    target: Vec3,
    obstacle: Vec3,
    attractive_gain: f64,
    repulsive_gain: f64,
    influence_radius: f64,
    out_command: *mut Vec3,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position)
            || !vec3_finite(target)
            || !vec3_finite(obstacle)
            || !finite(&[attractive_gain, repulsive_gain, influence_radius])
            || influence_radius <= 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid artificial potential guidance parameters",
            );
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::dynamics::artificial_potential_guidance(
            position,
            target,
            obstacle,
            attractive_gain,
            repulsive_gain,
            influence_radius,
        ) {
            Some(value) => write_out(out_command, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid artificial potential guidance parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_profile` must be null or point to a valid, writable `BangOffBangProfile`.
#[unsafe(no_mangle)]
pub extern "C" fn space_bang_off_bang_profile(
    angle: f64,
    max_acceleration: f64,
    max_rate: f64,
    out_profile: *mut BangOffBangProfile,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[angle, max_acceleration, max_rate])
            || max_acceleration <= 0.0
            || max_rate <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid bang-off-bang parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::dynamics::bang_off_bang_profile(
            angle,
            max_acceleration,
            max_rate,
        ) {
            Some(value) => write_out(out_profile, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid bang-off-bang parameters");
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_derivative` must be null or point to a valid, writable `CwDerivative`.
#[unsafe(no_mangle)]
pub extern "C" fn space_cw_derivative(
    state: CwState,
    mean_motion: f64,
    out_derivative: *mut CwDerivative,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(state.position) || !vec3_finite(state.velocity) || !mean_motion.is_finite()
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid Clohessy-Wiltshire parameters",
            );
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::dynamics::cw_derivative(state, mean_motion) {
            Some(value) => write_out(out_derivative, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid Clohessy-Wiltshire parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_transform` must be null or point to a valid, writable `DhTransform`.
#[unsafe(no_mangle)]
pub extern "C" fn space_dh_transform(
    theta: f64,
    d: f64,
    a: f64,
    alpha: f64,
    out_transform: *mut DhTransform,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[theta, d, a, alpha]) {
            set_error(ERR_INVALID_ARGUMENT, "invalid D-H parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::dynamics::dh_transform(theta, d, a, alpha) {
            Some(value) => write_out(out_transform, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid D-H parameters");
                Bool::FALSE
            }
        }
    })
}

/// Computes the kinetic energy a docking buffer must absorb, scaled by its efficiency.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_docking_buffer_energy(
    relative_speed: f64,
    reduced_mass: f64,
    stroke: f64,
    efficiency: f64,
) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[relative_speed, reduced_mass, stroke, efficiency])
            || reduced_mass < 0.0
            || stroke <= 0.0
            || efficiency <= 0.0
        {
            return invalid_nan("invalid docking buffer parameters");
        }
        clear_error();
        match mps_formula::spaceflight::dynamics::docking_buffer_energy(
            relative_speed,
            reduced_mass,
            stroke,
            efficiency,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid docking buffer parameters"),
        }
    })
}

/// Computes a clamped closing-speed command for a docking glideslope.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_docking_glideslope_command(
    range: f64,
    desired_slope: f64,
    closing_speed_limit: f64,
) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[range, desired_slope, closing_speed_limit]) || closing_speed_limit < 0.0 {
            return invalid_nan("invalid docking glideslope parameters");
        }
        clear_error();
        match mps_formula::spaceflight::dynamics::docking_glideslope_command(
            range,
            desired_slope,
            closing_speed_limit,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid docking glideslope parameters"),
        }
    })
}

/// # Safety
/// `out_derivative` must be null or point to a valid, writable `FlexibleModeDerivative`.
#[unsafe(no_mangle)]
pub extern "C" fn space_flexible_mode_derivative(
    displacement: f64,
    velocity: f64,
    natural_frequency: f64,
    damping_ratio: f64,
    modal_force: f64,
    modal_mass: f64,
    out_derivative: *mut FlexibleModeDerivative,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[
            displacement,
            velocity,
            natural_frequency,
            damping_ratio,
            modal_force,
            modal_mass,
        ]) || natural_frequency < 0.0
            || damping_ratio < 0.0
            || modal_mass <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid flexible mode parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::dynamics::flexible_mode_derivative(
            displacement,
            velocity,
            natural_frequency,
            damping_ratio,
            modal_force,
            modal_mass,
        ) {
            Some(value) => write_out(out_derivative, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid flexible mode parameters");
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_dynamics` must be null or point to a valid, writable `ManipulatorDynamics`.
#[unsafe(no_mangle)]
pub extern "C" fn space_manipulator_dynamics_diag(
    mass_matrix_diag: Vec3,
    joint_acceleration: Vec3,
    coriolis: Vec3,
    gravity: Vec3,
    out_dynamics: *mut ManipulatorDynamics,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(mass_matrix_diag)
            || !vec3_finite(joint_acceleration)
            || !vec3_finite(coriolis)
            || !vec3_finite(gravity)
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid manipulator dynamics parameters",
            );
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::dynamics::manipulator_dynamics_diag(
            mass_matrix_diag,
            joint_acceleration,
            coriolis,
            gravity,
        ) {
            Some(value) => write_out(out_dynamics, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid manipulator dynamics parameters",
                );
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_properties` must be null or point to a valid, writable `MassProperties`.
#[unsafe(no_mangle)]
pub extern "C" fn space_mass_properties_two_body(
    mass1: f64,
    position1: Vec3,
    inertia1_diag: Vec3,
    mass2: f64,
    position2: Vec3,
    inertia2_diag: Vec3,
    out_properties: *mut MassProperties,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[mass1, mass2])
            || mass1 < 0.0
            || mass2 < 0.0
            || mass1 + mass2 <= 0.0
            || !vec3_finite(position1)
            || !vec3_finite(position2)
            || !vec3_finite(inertia1_diag)
            || !vec3_finite(inertia2_diag)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid mass properties parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::dynamics::mass_properties_two_body(
            mass1,
            position1,
            inertia1_diag,
            mass2,
            position2,
            inertia2_diag,
        ) {
            Some(value) => write_out(out_properties, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid mass properties parameters");
                Bool::FALSE
            }
        }
    })
}

/// Computes the absorbed radiation dose including a quality factor.
///
/// # Safety
/// This function takes no pointers and transfers no ownership; it is safe to call with
/// any argument values. Invalid inputs return `f64::NAN` and set `ERR_INVALID_ARGUMENT`.
#[unsafe(no_mangle)]
pub extern "C" fn space_radiation_absorbed_dose(
    energy_joules: f64,
    mass_kg: f64,
    quality_factor: f64,
) -> f64 {
    ffi_guard(0.0, || {
        if !finite(&[energy_joules, mass_kg, quality_factor])
            || mass_kg <= 0.0
            || quality_factor < 0.0
        {
            return invalid_nan("invalid radiation dose parameters");
        }
        clear_error();
        match mps_formula::spaceflight::debris::radiation_absorbed_dose(
            energy_joules,
            mass_kg,
            quality_factor,
        ) {
            Some(value) => value,
            None => invalid_nan("invalid radiation dose parameters"),
        }
    })
}

/// # Safety
/// `out_derivative` must be null or point to a valid, writable `SloshPendulumDerivative`.
#[unsafe(no_mangle)]
pub extern "C" fn space_slosh_pendulum_derivative(
    angle: f64,
    angular_rate: f64,
    length: f64,
    damping: f64,
    lateral_acceleration: f64,
    gravity: f64,
    out_derivative: *mut SloshPendulumDerivative,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !finite(&[
            angle,
            angular_rate,
            length,
            damping,
            lateral_acceleration,
            gravity,
        ]) || length <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid slosh pendulum parameters");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::dynamics::slosh_pendulum_derivative(
            angle,
            angular_rate,
            length,
            damping,
            lateral_acceleration,
            gravity,
        ) {
            Some(value) => write_out(out_derivative, value),
            None => {
                set_error(ERR_INVALID_ARGUMENT, "invalid slosh pendulum parameters");
                Bool::FALSE
            }
        }
    })
}

/// # Safety
/// `out_derivative` must be null or point to a valid, writable `VariationalState`.
#[unsafe(no_mangle)]
pub extern "C" fn space_variational_two_body(
    position: Vec3,
    velocity: Vec3,
    mu: f64,
    out_derivative: *mut VariationalState,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if !vec3_finite(position) || !vec3_finite(velocity) || !mu.is_finite() || mu <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid variational equation parameters",
            );
            return Bool::FALSE;
        }
        if vec3_to_rapier(position).length() <= EPS {
            set_error(ERR_INVALID_ARGUMENT, "variational position is zero");
            return Bool::FALSE;
        }
        match mps_formula::spaceflight::dynamics::variational_two_body(position, velocity, mu) {
            Some(value) => write_out(out_derivative, value),
            None => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "invalid variational equation parameters",
                );
                Bool::FALSE
            }
        }
    })
}
