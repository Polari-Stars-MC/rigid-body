//! `spaceflight::dynamics` submodule — relative motion & guidance (Clohessy-Wiltshire, dh-transform, manipulator, flexible, slosh, docking, mass props, bang-off-bang, variational, contact force, structural freq, artificial potential, disembark velocity, tank center of mass, finite burn center shift)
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

pub fn arm_first_joint_inverse(wrist_x: f64, wrist_y: f64) -> Option<f64> {
    if !finite(&[wrist_x, wrist_y]) || (wrist_x.abs() <= EPS && wrist_y.abs() <= EPS) {
        return None;
    }
    Some(wrist_y.atan2(wrist_x))
}

pub fn arm_third_joint_angle(
    planar_radius: f64,
    vertical_offset: f64,
    link2: f64,
    link3: f64,
    elbow_up: bool,
) -> Option<f64> {
    if !finite(&[planar_radius, vertical_offset, link2, link3]) || link2 <= 0.0 || link3 <= 0.0 {
        return None;
    }
    let c3 = (planar_radius * planar_radius + vertical_offset * vertical_offset
        - link2 * link2
        - link3 * link3)
        / (2.0 * link2 * link3);
    if !(-1.0..=1.0).contains(&c3) {
        return None;
    }
    let s3 = (1.0 - c3 * c3).sqrt() * if elbow_up { 1.0 } else { -1.0 };
    Some(s3.atan2(c3))
}

pub fn artificial_potential_guidance(
    position: Vec3,
    target: Vec3,
    obstacle: Vec3,
    attractive_gain: f64,
    repulsive_gain: f64,
    influence_radius: f64,
) -> Option<Vec3> {
    if !vec3_finite(position)
        || !vec3_finite(target)
        || !vec3_finite(obstacle)
        || !finite(&[attractive_gain, repulsive_gain, influence_radius])
        || influence_radius <= 0.0
    {
        return None;
    }
    let p = vec3_to_rapier(position);
    let attractive = (vec3_to_rapier(target) - p) * attractive_gain;
    let away = p - vec3_to_rapier(obstacle);
    let d = away.length();
    let repulsive = if d > EPS && d < influence_radius {
        away / d * repulsive_gain * (1.0 / d - 1.0 / influence_radius) / (d * d)
    } else {
        crate::math::Vector3f64::zeros()
    };
    Some(vec3_from_rapier(attractive + repulsive))
}

pub fn bang_off_bang_profile(
    angle: f64,
    max_acceleration: f64,
    max_rate: f64,
) -> Option<BangOffBangProfile> {
    if !finite(&[angle, max_acceleration, max_rate]) || max_acceleration <= 0.0 || max_rate <= 0.0 {
        return None;
    }
    let theta = angle.abs();
    let triangular_angle = max_rate * max_rate / max_acceleration;
    let (coast, total, switch_angle) = if theta <= triangular_angle {
        let t = (theta / max_acceleration).sqrt();
        (0.0, 2.0 * t, 0.5 * theta)
    } else {
        let accel_time = max_rate / max_acceleration;
        let coast = (theta - triangular_angle) / max_rate;
        (coast, 2.0 * accel_time + coast, 0.5 * triangular_angle)
    };
    Some(BangOffBangProfile {
        coast_time: coast,
        total_time: total,
        switch_angle,
    })
}

pub fn contact_force_hunt_crossley(
    penetration: f64,
    penetration_rate: f64,
    stiffness: f64,
    damping: f64,
    exponent: f64,
) -> Option<ContactForceModel> {
    if !finite(&[penetration, penetration_rate, stiffness, damping, exponent])
        || stiffness < 0.0
        || damping < 0.0
        || exponent <= 0.0
    {
        return None;
    }
    let depth = penetration.max(0.0);
    let normal = stiffness * depth.powf(exponent);
    let damping_force = damping * depth.powf(exponent) * penetration_rate.max(0.0);
    Some(ContactForceModel {
        normal_force: normal,
        damping_force,
        total_force: normal + damping_force,
    })
}

pub fn cw_derivative(state: CwState, mean_motion: f64) -> Option<CwDerivative> {
    if !vec3_finite(state.position) || !vec3_finite(state.velocity) || !mean_motion.is_finite() {
        return None;
    }
    let n = mean_motion;
    let r = state.position;
    let v = state.velocity;
    Some(CwDerivative {
        velocity: v,
        acceleration: Vec3 {
            x: 3.0 * n * n * r.x + 2.0 * n * v.y,
            y: -2.0 * n * v.x,
            z: -n * n * r.z,
        },
    })
}

/// Linear velocity a passenger carries away when leaving a rigid vehicle.
///
/// `v = v_cm + ω × r`, where `seat_offset` is the seat position relative to
/// the vehicle center of mass in meters and `vehicle_angular` is in rad/s.
/// This is a velocity only: it does not create a passenger body, a seat, or
/// any embark/disembark constraint. Returns `None` unless every component is
/// finite.
pub fn disembark_velocity(
    vehicle_linear: Vec3,
    vehicle_angular: Vec3,
    seat_offset: Vec3,
) -> Option<Vec3> {
    if !vec3_finite(vehicle_linear) || !vec3_finite(vehicle_angular) || !vec3_finite(seat_offset) {
        return None;
    }
    let carried = vec3_to_rapier(vehicle_angular).cross(vec3_to_rapier(seat_offset));
    Some(vec3_from_rapier(vec3_to_rapier(vehicle_linear) + carried))
}

/// Composite center of mass of a dry vehicle plus one propellant tank.
///
/// Current propellant mass is `propellant_mass * fill_fraction`. The free
/// surface is assumed to fall parallel to itself, so the propellant center
/// moves linearly from `propellant_full_center` at a full tank toward
/// `dry_center` as the tank empties:
///
/// `prop_center = dry_center + fill_fraction * (propellant_full_center - dry_center)`.
///
/// That linear shift is a documented simplification, not a model of an
/// arbitrary tank shape. The composite center is the mass-weighted average of
/// the dry mass at `dry_center` and the current propellant mass at
/// `prop_center`. An empty tank contributes no propellant mass, so the result
/// is `dry_center`. A full tank is the ordinary two-mass weighted center.
///
/// This returns a position only. It does not rewrite a rigid-body inertia
/// tensor, velocity, or any body state. Returns `None` when `fill_fraction`
/// is outside `[0, 1]`, either mass is negative, the total mass is zero, or
/// any input is non-finite.
pub fn tank_center_of_mass(
    dry_mass: f64,
    dry_center: Vec3,
    propellant_mass: f64,
    propellant_full_center: Vec3,
    fill_fraction: f64,
) -> Option<Vec3> {
    if !finite(&[dry_mass, propellant_mass, fill_fraction])
        || !vec3_finite(dry_center)
        || !vec3_finite(propellant_full_center)
        || !(0.0..=1.0).contains(&fill_fraction)
        || dry_mass < 0.0
        || propellant_mass < 0.0
    {
        return None;
    }
    let prop_mass = propellant_mass * fill_fraction;
    let total = dry_mass + prop_mass;
    if total == 0.0 || !total.is_finite() {
        return None;
    }
    let dry = vec3_to_rapier(dry_center);
    let full = vec3_to_rapier(propellant_full_center);
    let prop_center = dry + (full - dry) * fill_fraction;
    let composite = (dry * dry_mass + prop_center * prop_mass) / total;
    if !composite.x.is_finite() || !composite.y.is_finite() || !composite.z.is_finite() {
        return None;
    }
    Some(vec3_from_rapier(composite))
}

/// One finite-burn step that reports the propellant left and the shifted center.
///
/// Remaining propellant is `propellant_mass - consumed_mass`. The fill fraction
/// passed to [`tank_center_of_mass`] is `remaining / propellant_mass`. When
/// `propellant_mass` is zero and nothing is consumed, the fill fraction is zero.
/// The center itself is not recomputed here; it is whatever
/// [`tank_center_of_mass`] returns for that fill.
///
/// The return value is `(remaining propellant, new center of mass)` only. It
/// does not rewrite a rigid-body inertia tensor, velocity, or any body state.
/// Returns `None` when `consumed_mass` is outside `[0, propellant_mass]`, either
/// mass is negative or non-finite, or [`tank_center_of_mass`] returns `None`.
pub fn burn_shifts_center(
    dry_mass: f64,
    dry_center: Vec3,
    propellant_mass: f64,
    propellant_full_center: Vec3,
    consumed_mass: f64,
) -> Option<(f64, Vec3)> {
    if !finite(&[dry_mass, propellant_mass, consumed_mass])
        || dry_mass < 0.0
        || propellant_mass < 0.0
        || consumed_mass < 0.0
        || consumed_mass > propellant_mass
    {
        return None;
    }
    let remaining = propellant_mass - consumed_mass;
    let fill = if propellant_mass == 0.0 {
        0.0
    } else {
        remaining / propellant_mass
    };
    let center = tank_center_of_mass(
        dry_mass,
        dry_center,
        propellant_mass,
        propellant_full_center,
        fill,
    )?;
    if remaining.is_finite() {
        Some((remaining, center))
    } else {
        None
    }
}

pub fn dh_transform(theta: f64, d: f64, a: f64, alpha: f64) -> Option<DhTransform> {
    if !finite(&[theta, d, a, alpha]) {
        return None;
    }
    let (st, ct) = theta.sin_cos();
    let (sa, ca) = alpha.sin_cos();
    Some(DhTransform {
        m00: ct,
        m01: -st * ca,
        m02: st * sa,
        m03: a * ct,
        m10: st,
        m11: ct * ca,
        m12: -ct * sa,
        m13: a * st,
        m20: 0.0,
        m21: sa,
        m22: ca,
        m23: d,
        m30: 0.0,
        m31: 0.0,
        m32: 0.0,
        m33: 1.0,
    })
}

pub fn docking_buffer_energy(
    relative_speed: f64,
    reduced_mass: f64,
    stroke: f64,
    efficiency: f64,
) -> Option<f64> {
    if !finite(&[relative_speed, reduced_mass, stroke, efficiency])
        || reduced_mass < 0.0
        || stroke <= 0.0
        || efficiency <= 0.0
    {
        return None;
    }
    Some(0.5 * reduced_mass * relative_speed * relative_speed / efficiency)
}

pub fn docking_glideslope_command(
    range: f64,
    desired_slope: f64,
    closing_speed_limit: f64,
) -> Option<f64> {
    if !finite(&[range, desired_slope, closing_speed_limit]) || closing_speed_limit < 0.0 {
        return None;
    }
    Some((-desired_slope * range).clamp(-closing_speed_limit, closing_speed_limit))
}

pub fn flexible_mode_derivative(
    displacement: f64,
    velocity: f64,
    natural_frequency: f64,
    damping_ratio: f64,
    modal_force: f64,
    modal_mass: f64,
) -> Option<FlexibleModeDerivative> {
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
        return None;
    }
    Some(FlexibleModeDerivative {
        displacement_dot: velocity,
        velocity_dot: modal_force / modal_mass
            - 2.0 * damping_ratio * natural_frequency * velocity
            - natural_frequency * natural_frequency * displacement,
    })
}

pub fn manipulator_dynamics_diag(
    mass_matrix_diag: Vec3,
    joint_acceleration: Vec3,
    coriolis: Vec3,
    gravity: Vec3,
) -> Option<ManipulatorDynamics> {
    if !vec3_finite(mass_matrix_diag)
        || !vec3_finite(joint_acceleration)
        || !vec3_finite(coriolis)
        || !vec3_finite(gravity)
    {
        return None;
    }
    Some(ManipulatorDynamics {
        torque: Vec3 {
            x: mass_matrix_diag.x * joint_acceleration.x + coriolis.x + gravity.x,
            y: mass_matrix_diag.y * joint_acceleration.y + coriolis.y + gravity.y,
            z: mass_matrix_diag.z * joint_acceleration.z + coriolis.z + gravity.z,
        },
    })
}

pub fn mass_properties_two_body(
    mass1: f64,
    position1: Vec3,
    inertia1_diag: Vec3,
    mass2: f64,
    position2: Vec3,
    inertia2_diag: Vec3,
) -> Option<MassProperties> {
    if !finite(&[mass1, mass2])
        || mass1 < 0.0
        || mass2 < 0.0
        || mass1 + mass2 <= 0.0
        || !vec3_finite(position1)
        || !vec3_finite(position2)
        || !vec3_finite(inertia1_diag)
        || !vec3_finite(inertia2_diag)
    {
        return None;
    }
    let p1 = vec3_to_rapier(position1);
    let p2 = vec3_to_rapier(position2);
    let total = mass1 + mass2;
    let com = (p1 * mass1 + p2 * mass2) / total;
    let parallel = |m: f64, p: crate::math::Vector3f64, i: Vec3| -> Vec3 {
        let d = p - com;
        Vec3 {
            x: i.x + m * (d.y * d.y + d.z * d.z),
            y: i.y + m * (d.x * d.x + d.z * d.z),
            z: i.z + m * (d.x * d.x + d.y * d.y),
        }
    };
    let i1 = parallel(mass1, p1, inertia1_diag);
    let i2 = parallel(mass2, p2, inertia2_diag);
    Some(MassProperties {
        center_of_mass: vec3_from_rapier(com),
        inertia_diag: Vec3 {
            x: i1.x + i2.x,
            y: i1.y + i2.y,
            z: i1.z + i2.z,
        },
    })
}

pub fn slosh_pendulum_derivative(
    angle: f64,
    angular_rate: f64,
    length: f64,
    damping: f64,
    lateral_acceleration: f64,
    gravity: f64,
) -> Option<SloshPendulumDerivative> {
    if !finite(&[
        angle,
        angular_rate,
        length,
        damping,
        lateral_acceleration,
        gravity,
    ]) || length <= 0.0
    {
        return None;
    }
    Some(SloshPendulumDerivative {
        angle_dot: angular_rate,
        angular_rate_dot: -(gravity / length) * angle.sin()
            - damping * angular_rate
            - lateral_acceleration / length,
    })
}

/// One explicit Euler step of the slosh pendulum.
///
/// `angle_next = angle + angle_dot * dt`, `rate_next = angular_rate + angular_rate_dot * dt`,
/// where `(angle_dot, angular_rate_dot)` come from [`slosh_pendulum_derivative`].
/// The pendulum state is not written back onto a rigid body; the return value is
/// only the updated angle and angular rate. `None` when `dt <= 0` or the
/// derivative is `None`.
pub fn slosh_pendulum_step(
    angle: f64,
    angular_rate: f64,
    length: f64,
    damping: f64,
    lateral_acceleration: f64,
    gravity: f64,
    dt: f64,
) -> Option<(f64, f64)> {
    if !dt.is_finite() || dt <= 0.0 {
        return None;
    }
    let derivative = slosh_pendulum_derivative(
        angle,
        angular_rate,
        length,
        damping,
        lateral_acceleration,
        gravity,
    )?;
    let angle_next = angle + derivative.angle_dot * dt;
    let rate_next = angular_rate + derivative.angular_rate_dot * dt;
    if angle_next.is_finite() && rate_next.is_finite() {
        Some((angle_next, rate_next))
    } else {
        None
    }
}

pub fn structural_natural_frequency(stiffness: f64, mass: f64, mode_factor: f64) -> Option<f64> {
    if !finite(&[stiffness, mass, mode_factor]) || stiffness <= 0.0 || mass <= 0.0 {
        return None;
    }
    Some(mode_factor * (stiffness / mass).sqrt() / TAU)
}

pub fn variational_two_body(position: Vec3, velocity: Vec3, mu: f64) -> Option<VariationalState> {
    if !vec3_finite(position) || !vec3_finite(velocity) || !mu.is_finite() || mu <= 0.0 {
        return None;
    }
    let r = vec3_to_rapier(position);
    let rn = r.length();
    if rn <= EPS {
        return None;
    }
    Some(VariationalState {
        position_dot: velocity,
        velocity_dot: vec3_from_rapier(-r * (mu / (rn * rn.sqrt()))),
    })
}

/// Restoring torque of a slosh pendulum about its hang point, in N·m.
///
/// The horizontal moment arm relative to the hang point is `length * sin(angle)`.
/// Gravity pulls the pendulum mass, so the torque magnitude about the center of
/// mass (the hang point) is `pendulum_mass * gravity * length * sin(angle)`.
/// The sign matches `sin(angle)`; the caller chooses the axis.
///
/// This does not advance the pendulum state and does not write the torque back
/// onto a rigid body. `gravity` is taken here because
/// [`slosh_pendulum_derivative`] already receives gravity on its own and this
/// value is the torque, not another derivative. `None` when `pendulum_mass < 0`,
/// `length <= 0`, `gravity < 0`, or any argument is non-finite.
pub fn slosh_torque(pendulum_mass: f64, length: f64, angle: f64, gravity: f64) -> Option<f64> {
    if !finite(&[pendulum_mass, length, angle, gravity])
        || pendulum_mass < 0.0
        || length <= 0.0
        || gravity < 0.0
    {
        return None;
    }
    let torque = pendulum_mass * gravity * length * angle.sin();
    if torque.is_finite() {
        Some(torque)
    } else {
        None
    }
}

/// Single-axis angular-velocity increment from slosh restoring torque, in rad/s.
///
/// `Δω = torque / inertia_about_axis * dt`, where `torque` is [`slosh_torque`].
/// This is one principal-axis kick. It does not write the increment back onto a
/// rigid body and does not advance the pendulum angle.
///
/// `None` when `inertia_about_axis <= 0`, `dt <= 0`, or [`slosh_torque`] returns
/// `None`.
pub fn slosh_angular_kick(
    pendulum_mass: f64,
    length: f64,
    angle: f64,
    gravity: f64,
    inertia_about_axis: f64,
    dt: f64,
) -> Option<f64> {
    if !finite(&[inertia_about_axis, dt]) || inertia_about_axis <= 0.0 || dt <= 0.0 {
        return None;
    }
    let torque = slosh_torque(pendulum_mass, length, angle, gravity)?;
    let kick = torque / inertia_about_axis * dt;
    if kick.is_finite() {
        Some(kick)
    } else {
        None
    }
}

/// Center-of-mass velocity after a center shift that applies no external force.
///
/// Propellant consumed inside the vehicle only moves the center of mass. That
/// redistribution does not apply an external force to the system, so the
/// center-of-mass velocity is unchanged. Exhaust that actually changes the
/// velocity is the burn step's job, not this one.
///
/// This function exists so that invariant is a testable interface. Callers that
/// move the center must not also rewrite the velocity as a side effect of the
/// shift. The returned value is a copy of `velocity` when every component is
/// finite, and `None` otherwise. It does not integrate a force and it does not
/// rewrite a rigid body.
pub fn center_shift_keeps_velocity(velocity: Vec3) -> Option<Vec3> {
    if vec3_finite(velocity) {
        Some(velocity)
    } else {
        None
    }
}
