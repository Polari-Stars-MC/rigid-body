//! `spaceflight::rotation` submodule — attitude determination & control (quaternion derivative, Euler, CMG, TRIAD, EKF, least-squares, gravity gradient torque, magnetic torquer, solar array PD torque, RCS force and torque, RCS propellant step)
//!
//! Split out of the original 2040-line `spaceflight.rs` per OPTIMIZATION.md §N8.
//! See [`super`] for the shared helpers (`finite`, `clamp_unit`,
//! `stumpff_functions`) and numeric constants (`EPS`, `SIGMA`,
//! `SPEED_OF_LIGHT`, `PI`, `TAU`).
//!
//! All public functions keep their `pub fn` names and signatures
//! unchanged; the crate-level `pub use` in `super::mod` keeps the
//! downstream `mps-core::rapier::spaceflight::*` path stable.

use super::*;

pub fn cmg_exchange(
    gimbal_axis: Vec3,
    wheel_momentum: Vec3,
    gimbal_rate: f64,
) -> Option<CmgExchange> {
    if !vec3_finite(gimbal_axis) || !vec3_finite(wheel_momentum) || !gimbal_rate.is_finite() {
        return None;
    }
    let axis = vec3_to_rapier(gimbal_axis).try_normalize()?;
    let h_dot = (axis * gimbal_rate).cross(vec3_to_rapier(wheel_momentum));
    Some(CmgExchange {
        body_torque: vec3_from_rapier(-h_dot),
        wheel_momentum_dot: vec3_from_rapier(h_dot),
    })
}

pub fn cmg_robust_pseudoinverse_diag(
    jacobian_diag: Vec3,
    desired_torque: Vec3,
    damping: f64,
) -> Option<CmgRobustInverse> {
    if !vec3_finite(jacobian_diag)
        || !vec3_finite(desired_torque)
        || !damping.is_finite()
        || damping < 0.0
    {
        return None;
    }
    let solve = |j: f64, t: f64| j * t / (j * j + damping * damping);
    Some(CmgRobustInverse {
        gimbal_rates: Vec3 {
            x: solve(jacobian_diag.x, desired_torque.x),
            y: solve(jacobian_diag.y, desired_torque.y),
            z: solve(jacobian_diag.z, desired_torque.z),
        },
        damping,
    })
}

pub fn ekf_gain_scalar(
    covariance: f64,
    measurement_jacobian: f64,
    measurement_noise: f64,
) -> Option<f64> {
    if !finite(&[covariance, measurement_jacobian, measurement_noise])
        || covariance < 0.0
        || measurement_noise < 0.0
    {
        return None;
    }
    let innovation_covariance =
        measurement_jacobian * covariance * measurement_jacobian + measurement_noise;
    if innovation_covariance <= EPS {
        return None;
    }
    Some(covariance * measurement_jacobian / innovation_covariance)
}

pub fn ekf_predict_scalar(
    state: f64,
    covariance: f64,
    nonlinear_delta: f64,
    jacobian: f64,
    process_noise: f64,
) -> Option<ScalarKalman> {
    if !finite(&[state, covariance, nonlinear_delta, jacobian, process_noise])
        || covariance < 0.0
        || process_noise < 0.0
    {
        return None;
    }
    Some(ScalarKalman {
        value: state + nonlinear_delta,
        covariance: jacobian * covariance * jacobian + process_noise,
    })
}

pub fn ekf_update_scalar(
    predicted_state: f64,
    predicted_covariance: f64,
    measurement: f64,
    predicted_measurement: f64,
    kalman_gain: f64,
    measurement_jacobian: f64,
) -> Option<ScalarKalman> {
    if !finite(&[
        predicted_state,
        predicted_covariance,
        measurement,
        predicted_measurement,
        kalman_gain,
        measurement_jacobian,
    ]) || predicted_covariance < 0.0
    {
        return None;
    }
    Some(ScalarKalman {
        value: predicted_state + kalman_gain * (measurement - predicted_measurement),
        covariance: (1.0 - kalman_gain * measurement_jacobian) * predicted_covariance,
    })
}

pub fn gravity_gradient_torque(position: Vec3, inertia_diag: Vec3, mu: f64) -> Option<Vec3> {
    if !vec3_finite(position) || !vec3_finite(inertia_diag) || !mu.is_finite() || mu <= 0.0 {
        return None;
    }
    let r = vec3_to_rapier(position);
    let rn = r.length();
    if rn <= EPS {
        return None;
    }
    let n = r / rn;
    let in_vec = crate::math::Vector3f64::new(
        inertia_diag.x * n.x,
        inertia_diag.y * n.y,
        inertia_diag.z * n.z,
    );
    Some(vec3_from_rapier(
        n.cross(in_vec) * (3.0 * mu / (rn * rn.sqrt())),
    ))
}

pub fn least_squares_attitude_two_vector(
    body_primary: Vec3,
    body_secondary: Vec3,
    reference_primary: Vec3,
    reference_secondary: Vec3,
) -> Option<LeastSquaresAttitude> {
    let quat = triad_attitude(
        body_primary,
        body_secondary,
        reference_primary,
        reference_secondary,
    )?;
    Some(LeastSquaresAttitude {
        attitude: quat,
        rms_error: 0.0,
    })
}

pub fn magnetic_torquer_dipole(
    commanded_torque: Vec3,
    magnetic_field: Vec3,
    max_dipole: f64,
) -> Option<Vec3> {
    if !vec3_finite(commanded_torque)
        || !vec3_finite(magnetic_field)
        || !max_dipole.is_finite()
        || max_dipole < 0.0
    {
        return None;
    }
    let b = vec3_to_rapier(magnetic_field);
    let b2 = b.length_squared();
    if b2 <= EPS {
        return None;
    }
    let mut m = b.cross(vec3_to_rapier(commanded_torque)) / b2;
    let mn = m.length();
    if mn > max_dipole && mn > EPS {
        m *= max_dipole / mn;
    }
    Some(vec3_from_rapier(m))
}

pub fn quaternion_derivative(
    attitude: Quat,
    angular_velocity: Vec3,
) -> Option<QuaternionDerivative> {
    if !finite(&[attitude.i, attitude.j, attitude.k, attitude.w]) || !vec3_finite(angular_velocity)
    {
        return None;
    }
    let wx = angular_velocity.x;
    let wy = angular_velocity.y;
    let wz = angular_velocity.z;
    Some(QuaternionDerivative {
        i_dot: 0.5 * (attitude.w * wx + attitude.j * wz - attitude.k * wy),
        j_dot: 0.5 * (attitude.w * wy + attitude.k * wx - attitude.i * wz),
        k_dot: 0.5 * (attitude.w * wz + attitude.i * wy - attitude.j * wx),
        w_dot: -0.5 * (attitude.i * wx + attitude.j * wy + attitude.k * wz),
    })
}

/// Net force and torque of a reaction-control thruster set about the center of mass.
///
/// Each thruster contributes `force = thrust * unit(direction)` and
/// `torque = position × force`. `position` is the thruster location relative
/// to the center of mass, in meters. The three slices must have the same
/// length. The returned pair is the sum of those forces and the sum of those
/// torques, in a right-handed frame (`i × j = +k`).
///
/// Returns `None` when the slices differ in length, a thrust is negative or
/// non-finite, a direction is the zero vector, or any component is non-finite.
/// A thrust of exactly zero contributes a zero force and a zero torque.
///
/// This is an instantaneous rigid-body resultant only. It does not model a
/// minimum impulse bit, on/off pulse modulation, or propellant consumption.
pub fn rcs_force_and_torque(
    positions: &[Vec3],
    directions: &[Vec3],
    thrusts: &[f64],
) -> Option<(Vec3, Vec3)> {
    if positions.len() != directions.len() || positions.len() != thrusts.len() {
        return None;
    }
    let mut force = crate::math::Vector3f64::new(0.0, 0.0, 0.0);
    let mut torque = crate::math::Vector3f64::new(0.0, 0.0, 0.0);
    for index in 0..positions.len() {
        let thrust = thrusts[index];
        if !vec3_finite(positions[index])
            || !vec3_finite(directions[index])
            || !thrust.is_finite()
            || thrust < 0.0
        {
            return None;
        }
        let direction = vec3_to_rapier(directions[index]).try_normalize()?;
        let thruster_force = direction * thrust;
        let thruster_torque = vec3_to_rapier(positions[index]).cross(thruster_force);
        force += thruster_force;
        torque += thruster_torque;
    }
    Some((vec3_from_rapier(force), vec3_from_rapier(torque)))
}

/// One explicit step of RCS force, torque, and propellant mass.
///
/// Mass flow of each thruster is `thrust / (specific_impulse * g0)` with
/// `g0 = 9.80665 m/s^2`. Only thrusters with `thrust > 0` contribute. The step
/// consumption is `min(total_flow * dt, propellant_mass)`.
///
/// When the tank cannot cover the full step, every thrust is scaled by the
/// same remaining fraction `propellant_mass / (total_flow * dt)` and force and
/// torque are evaluated again. There is no minimum impulse bit and no thruster
/// on/off schedule: the shortfall is a uniform scale of the whole set.
///
/// Returns `(force, torque, remaining_propellant)`. Returns `None` when
/// `specific_impulse <= 0`, `propellant_mass < 0`, `dt <= 0`, any of those
/// scalars is non-finite, or [`rcs_force_and_torque`] returns `None`.
pub fn rcs_propellant_step(
    positions: &[Vec3],
    directions: &[Vec3],
    thrusts: &[f64],
    specific_impulse: f64,
    propellant_mass: f64,
    dt: f64,
) -> Option<(Vec3, Vec3, f64)> {
    if !finite(&[specific_impulse, propellant_mass, dt])
        || specific_impulse <= 0.0
        || propellant_mass < 0.0
        || dt <= 0.0
    {
        return None;
    }
    let (force, torque) = rcs_force_and_torque(positions, directions, thrusts)?;
    let mut total_flow = 0.0;
    for &thrust in thrusts {
        if thrust > 0.0 {
            total_flow += thrust / (specific_impulse * crate::constants::G0);
        }
    }
    let demanded = total_flow * dt;
    if demanded <= propellant_mass {
        let remaining = propellant_mass - demanded;
        if !remaining.is_finite() {
            return None;
        }
        return Some((force, torque, remaining));
    }
    if demanded <= 0.0 || !demanded.is_finite() {
        return None;
    }
    let scale = propellant_mass / demanded;
    if !scale.is_finite() {
        return None;
    }
    let scaled: Vec<f64> = thrusts.iter().map(|thrust| thrust * scale).collect();
    let (scaled_force, scaled_torque) = rcs_force_and_torque(positions, directions, &scaled)?;
    Some((scaled_force, scaled_torque, 0.0))
}

pub fn rigid_body_euler_derivative(
    inertia_diag: Vec3,
    angular_velocity: Vec3,
    torque: Vec3,
) -> Option<RigidBodyEulerDerivative> {
    if !vec3_finite(inertia_diag)
        || !vec3_finite(angular_velocity)
        || !vec3_finite(torque)
        || inertia_diag.x <= 0.0
        || inertia_diag.y <= 0.0
        || inertia_diag.z <= 0.0
    {
        return None;
    }
    let omega = vec3_to_rapier(angular_velocity);
    let h = crate::math::Vector3f64::new(
        inertia_diag.x * omega.x,
        inertia_diag.y * omega.y,
        inertia_diag.z * omega.z,
    );
    Some(RigidBodyEulerDerivative {
        angular_acceleration: Vec3 {
            x: (torque.x - (omega.y * h.z - omega.z * h.y)) / inertia_diag.x,
            y: (torque.y - (omega.z * h.x - omega.x * h.z)) / inertia_diag.y,
            z: (torque.z - (omega.x * h.y - omega.y * h.x)) / inertia_diag.z,
        },
    })
}

pub fn solar_array_pd_torque(angle_error: f64, rate_error: f64, kp: f64, kd: f64) -> Option<f64> {
    if !finite(&[angle_error, rate_error, kp, kd]) {
        return None;
    }
    Some(kp * angle_error + kd * rate_error)
}

pub fn triad_attitude(
    body_primary: Vec3,
    body_secondary: Vec3,
    reference_primary: Vec3,
    reference_secondary: Vec3,
) -> Option<Quat> {
    let make_basis = |a: Vec3,
                      b: Vec3|
     -> Option<(
        crate::math::Vector3f64,
        crate::math::Vector3f64,
        crate::math::Vector3f64,
    )> {
        let t1 = vec3_to_rapier(a).try_normalize()?;
        let t2 = t1.cross(vec3_to_rapier(b)).try_normalize()?;
        let t3 = t1.cross(t2);
        Some((t1, t2, t3))
    };
    let (bt1, bt2, bt3) = make_basis(body_primary, body_secondary)?;
    let (rt1, rt2, rt3) = make_basis(reference_primary, reference_secondary)?;
    let m00 = bt1.x * rt1.x + bt2.x * rt2.x + bt3.x * rt3.x;
    let m01 = bt1.x * rt1.y + bt2.x * rt2.y + bt3.x * rt3.y;
    let m02 = bt1.x * rt1.z + bt2.x * rt2.z + bt3.x * rt3.z;
    let m10 = bt1.y * rt1.x + bt2.y * rt2.x + bt3.y * rt3.x;
    let m11 = bt1.y * rt1.y + bt2.y * rt2.y + bt3.y * rt3.y;
    let m12 = bt1.y * rt1.z + bt2.y * rt2.z + bt3.y * rt3.z;
    let m20 = bt1.z * rt1.x + bt2.z * rt2.x + bt3.z * rt3.x;
    let m21 = bt1.z * rt1.y + bt2.z * rt2.y + bt3.z * rt3.y;
    let m22 = bt1.z * rt1.z + bt2.z * rt2.z + bt3.z * rt3.z;
    let trace = m00 + m11 + m22;
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        Quat {
            w: 0.25 * s,
            i: (m21 - m12) / s,
            j: (m02 - m20) / s,
            k: (m10 - m01) / s,
        }
    } else if m00 > m11 && m00 > m22 {
        let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
        Quat {
            w: (m21 - m12) / s,
            i: 0.25 * s,
            j: (m01 + m10) / s,
            k: (m02 + m20) / s,
        }
    } else if m11 > m22 {
        let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
        Quat {
            w: (m02 - m20) / s,
            i: (m01 + m10) / s,
            j: 0.25 * s,
            k: (m12 + m21) / s,
        }
    } else {
        let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
        Quat {
            w: (m10 - m01) / s,
            i: (m02 + m20) / s,
            j: (m12 + m21) / s,
            k: 0.25 * s,
        }
    };
    Some(q)
}

/// Angular-velocity increment of a torque held constant over `dt`.
///
/// Principal-axis frame: `Δω_i = torque_i / inertia_i * dt`. Both `torque`
/// and `inertia` are assumed to already be expressed in the body principal-axis
/// frame. This function does not rotate either vector into a world frame and
/// does not call a rigid body.
///
/// Returns `None` when any inertia component is `<= 0`, `dt <= 0`, or any
/// component of `torque`, `inertia`, or `dt` is non-finite. A non-finite
/// increment is also rejected.
pub fn rcs_angular_kick(torque: Vec3, inertia: Vec3, dt: f64) -> Option<Vec3> {
    if !vec3_finite(torque)
        || !vec3_finite(inertia)
        || !dt.is_finite()
        || inertia.x <= 0.0
        || inertia.y <= 0.0
        || inertia.z <= 0.0
        || dt <= 0.0
    {
        return None;
    }
    let kick = Vec3 {
        x: torque.x / inertia.x * dt,
        y: torque.y / inertia.y * dt,
        z: torque.z / inertia.z * dt,
    };
    if !vec3_finite(kick) {
        return None;
    }
    Some(kick)
}
