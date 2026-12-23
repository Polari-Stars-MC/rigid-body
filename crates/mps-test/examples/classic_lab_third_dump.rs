//! Third classic-experiment batch: vibration/waves/acoustics, engineering
//! mechanics demonstrations and everyday mechanics. Companion to
//! `classic_lab_dump.rs` and `classic_lab_advanced_dump.rs`.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example classic_lab_third_dump --features core`

use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution, collider_builder_set_rotation,
    world_insert_collider_with_parent,
};
use mps_core::rapier::ffi::{BodyStatus, Bool, Quat, Vec3};
use mps_core::rapier::joints::{
    joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
    world_insert_impulse_joint, world_joint_set_motor,
};
use mps_core::rapier::rigid_body::{
    rigid_body_add_force, rigid_body_add_torque, rigid_body_builder_build,
    rigid_body_builder_create, rigid_body_builder_set_angvel, rigid_body_builder_set_can_sleep,
    rigid_body_builder_set_gravity_scale, rigid_body_builder_set_linvel,
    rigid_body_builder_set_rotation, rigid_body_builder_set_translation, rigid_body_get_angvel_out,
    rigid_body_get_linvel_out, rigid_body_get_mass, rigid_body_get_rotation_out,
    rigid_body_get_translation_out, rigid_body_reset_force, rigid_body_reset_torque,
    world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const G: f64 = 9.81;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn box_collider(
    world: *mut mps_core::rapier::ffi::WorldHandle,
    body: u64,
    half: Vec3,
    density: f64,
) {
    let builder = collider_builder_create(1, half);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

fn cylinder_collider(
    world: *mut mps_core::rapier::ffi::WorldHandle,
    body: u64,
    radius: f64,
    half_height: f64,
    density: f64,
) {
    let builder = collider_builder_create(5, v(half_height, radius, 0.0));
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

fn cylinder_collider_rotated(
    world: *mut mps_core::rapier::ffi::WorldHandle,
    body: u64,
    radius: f64,
    half_height: f64,
    density: f64,
    friction: f64,
    rotation: Vec3,
) {
    let builder = collider_builder_create(5, v(half_height, radius, 0.0));
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, 0.0);
    collider_builder_set_rotation(builder, rotation);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

fn box_collider_friction(
    world: *mut mps_core::rapier::ffi::WorldHandle,
    body: u64,
    half: Vec3,
    density: f64,
    friction: f64,
) {
    let builder = collider_builder_create(1, half);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

fn ball_collider(
    world: *mut mps_core::rapier::ffi::WorldHandle,
    body: u64,
    radius: f64,
    density: f64,
) {
    let builder = collider_builder_create(0, v(radius, 0.0, 0.0));
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

fn translation(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> Vec3 {
    let mut out = Vec3::default();
    rigid_body_get_translation_out(world, body, &mut out);
    out
}

fn linvel(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> Vec3 {
    let mut out = Vec3::default();
    rigid_body_get_linvel_out(world, body, &mut out);
    out
}

fn rotate_z(value: Vec3, angle: f64) -> Vec3 {
    v(
        value.x * angle.cos() - value.y * angle.sin(),
        value.x * angle.sin() + value.y * angle.cos(),
        value.z,
    )
}

fn angvel(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> Vec3 {
    let mut out = Vec3::default();
    rigid_body_get_angvel_out(world, body, &mut out);
    out
}

fn rotation(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> Quat {
    let mut out = Quat {
        i: 0.0,
        j: 0.0,
        k: 0.0,
        w: 1.0,
    };
    rigid_body_get_rotation_out(world, body, &mut out);
    out
}

/// A 1 kg mass on a frictionless x slide with a force-based position motor
/// stiffness `k`, damping `c`, and target 0.
fn oscillator_world(
    k: f64,
    c: f64,
    x0: f64,
) -> (*mut mps_core::rapier::ffi::WorldHandle, u64, u64) {
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(builder, v(x0, 0.0, 0.0));
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    box_collider(world, body, v(0.05, 0.05, 0.05), 1000.0);
    let joint = joint_builder_create(2, v(1.0, 0.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    let handle = world_insert_impulse_joint(world, pivot, body, joint, Bool::TRUE);
    world_joint_set_motor(world, handle, 0, 0.0, k, c, 1.0e6);
    (world, body, handle)
}

/// Steady-state forced amplitude at `ratio = omega / omega_n` for a 1 kg
/// oscillator with 1 Hz natural frequency, zeta = 0.1 and F0 = 0.1 N.
fn forced_amplitude(ratio: f64) -> (f64, f64) {
    let m = 1.0_f64;
    let omega0 = std::f64::consts::TAU;
    let k = m * omega0 * omega0;
    let zeta = 0.1_f64;
    let c = 2.0 * zeta * (m * k).sqrt();
    let force = 0.1_f64;
    let omega = ratio * omega0;
    let (world, body, _) = oscillator_world(k, c, 0.0);
    let dt = 1.0 / 2000.0;
    let mut measured = 0.0_f64;
    for step in 0..30_000 {
        let t = step as f64 * dt;
        rigid_body_reset_force(world, body, Bool::TRUE);
        rigid_body_add_force(
            world,
            body,
            v(force * (omega * t).sin(), 0.0, 0.0),
            Bool::TRUE,
        );
        world_step(world, dt);
        if t >= 11.0 {
            measured = measured.max(translation(world, body).x.abs());
        }
    }
    world_destroy(world);
    let theory = force / ((k - m * omega * omega).powi(2) + (c * omega).powi(2)).sqrt();
    (measured, theory)
}

/// Free decay of the same oscillator: release from 1 cm and use successive
/// positive peaks to recover zeta from the logarithmic decrement.
fn damping_ratio() -> (f64, Vec<f64>) {
    let m = 1.0_f64;
    let omega0 = std::f64::consts::TAU;
    let k = m * omega0 * omega0;
    let zeta = 0.1_f64;
    let c = 2.0 * zeta * (m * k).sqrt();
    let (world, body, _) = oscillator_world(k, c, 0.01);
    let mut peaks = vec![0.01_f64];
    let mut previous_velocity = 0.0_f64;
    for _ in 0..20_000 {
        world_step(world, 1.0 / 2000.0);
        let velocity = linvel(world, body).x;
        if previous_velocity > 0.0 && velocity <= 0.0 {
            let x = translation(world, body).x;
            if x > 0.0 {
                peaks.push(x);
            }
        }
        previous_velocity = velocity;
    }
    world_destroy(world);
    let n = (peaks.len() - 1).min(5) as f64;
    let decrement = (peaks[0] / peaks[n as usize]).ln() / n;
    let zeta_measured =
        decrement / (4.0 * std::f64::consts::PI.powi(2) + decrement * decrement).sqrt();
    (zeta_measured, peaks)
}

/// Two perpendicular 1D oscillators at frequencies `fx` and `fy` with phase
/// difference `phase`; the pair (x, y) traces a Lissajous figure.
fn lissajous(fx: f64, fy: f64, phase: f64) -> (f64, f64, f64, f64, f64) {
    let amplitude = 0.01_f64;
    let omega_x = std::f64::consts::TAU * fx;
    let omega_y = std::f64::consts::TAU * fy;
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot_x = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let pivot_y_builder = rigid_body_builder_create(BodyStatus::Fixed as u32);
    rigid_body_builder_set_translation(pivot_y_builder, v(0.0, 0.0, 1.0));
    let pivot_y = world_insert_rigid_body(world, rigid_body_builder_build(pivot_y_builder));
    let bx_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(bx_builder, v(amplitude, 0.0, 0.0));
    rigid_body_builder_set_gravity_scale(bx_builder, 0.0);
    rigid_body_builder_set_can_sleep(bx_builder, Bool::FALSE);
    let body_x = world_insert_rigid_body(world, rigid_body_builder_build(bx_builder));
    box_collider(world, body_x, v(0.05, 0.05, 0.05), 1000.0);
    let joint_x = joint_builder_create(2, v(1.0, 0.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint_x, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint_x, v(0.0, 0.0, 0.0));
    let hx = world_insert_impulse_joint(world, pivot_x, body_x, joint_x, Bool::TRUE);
    world_joint_set_motor(world, hx, 0, 0.0, omega_x * omega_x, 0.0, 1.0e6);

    let by_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(by_builder, v(0.0, amplitude * phase.cos(), 1.0));
    rigid_body_builder_set_linvel(by_builder, v(0.0, -amplitude * omega_y * phase.sin(), 0.0));
    rigid_body_builder_set_gravity_scale(by_builder, 0.0);
    rigid_body_builder_set_can_sleep(by_builder, Bool::FALSE);
    let body_y = world_insert_rigid_body(world, rigid_body_builder_build(by_builder));
    box_collider(world, body_y, v(0.05, 0.05, 0.05), 1000.0);
    let joint_y = joint_builder_create(2, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint_y, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint_y, v(0.0, 0.0, 0.0));
    let hy = world_insert_impulse_joint(world, pivot_y, body_y, joint_y, Bool::TRUE);
    world_joint_set_motor(world, hy, 0, 0.0, omega_y * omega_y, 0.0, 1.0e6);

    let dt = 1.0 / 2000.0;
    let mut peaks_x = Vec::new();
    let mut peaks_y = Vec::new();
    let mut x_prev2 = translation(world, body_x).x;
    let mut x_prev1 = x_prev2;
    let mut y_prev2 = translation(world, body_y).y;
    let mut y_prev1 = y_prev2;
    let mut radius_min = f64::MAX;
    let mut radius_max = 0.0_f64;
    let mut closure = 0.0_f64;
    for step in 1..=2200 {
        world_step(world, dt);
        let px = translation(world, body_x).x;
        let py = translation(world, body_y).y;
        let radius = (px * px + py * py).sqrt();
        radius_min = radius_min.min(radius);
        radius_max = radius_max.max(radius);
        if step == 2000 {
            closure = ((px - amplitude).powi(2) + (py - amplitude * phase.cos()).powi(2)).sqrt();
        }
        if step >= 2 {
            if x_prev1 > x_prev2 && x_prev1 >= px && x_prev1 > 0.0 {
                peaks_x.push((step - 1) as f64 * dt);
            }
            if y_prev1 > y_prev2 && y_prev1 >= py && y_prev1 > 0.0 {
                peaks_y.push((step - 1) as f64 * dt);
            }
        }
        x_prev2 = x_prev1;
        x_prev1 = px;
        y_prev2 = y_prev1;
        y_prev1 = py;
    }
    let measured_fx = (peaks_x.len().saturating_sub(1) as f64)
        / (peaks_x.last().copied().unwrap_or(0.0) - peaks_x.first().copied().unwrap_or(0.0));
    let measured_fy = (peaks_y.len().saturating_sub(1) as f64)
        / (peaks_y.last().copied().unwrap_or(0.0) - peaks_y.first().copied().unwrap_or(0.0));
    world_destroy(world);
    (measured_fx, measured_fy, closure, radius_min, radius_max)
}

/// Kater pendulum: a 1 m, 1 kg bar with a fixed knife edge at distance `h`
/// above the centre of mass. Release from 5 degrees and measure the period.
fn kater_period(h: f64) -> f64 {
    let angle = 2.0_f64.to_radians();
    let world = world_create(v(0.0, -G, 0.0));
    let pivot = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    let position = v(h * angle.sin(), -h * angle.cos(), 0.0);
    rigid_body_builder_set_translation(builder, position);
    rigid_body_builder_set_rotation(builder, v(0.0, 0.0, angle));
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let bar = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    box_collider(world, bar, v(0.01, 0.5, 0.01), 2500.0);
    let joint = joint_builder_create(1, v(0.0, 0.0, 1.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, h, 0.0));
    world_insert_impulse_joint(world, pivot, bar, joint, Bool::TRUE);

    let dt = 1.0 / 2000.0;
    let mut previous = 2.0 * rotation(world, bar).k.atan2(rotation(world, bar).w);
    let mut first = -1.0_f64;
    let mut period = -1.0_f64;
    for step in 1..=20_000 {
        world_step(world, dt);
        let q = rotation(world, bar);
        let current = 2.0 * q.k.atan2(q.w);
        if (previous > 0.0 && current <= 0.0) || (previous < 0.0 && current >= 0.0) {
            let t = step as f64 * dt;
            if first < 0.0 {
                first = t;
            } else {
                period = 2.0 * (t - first);
                break;
            }
        }
        previous = current;
    }
    world_destroy(world);
    period
}

/// Fixed-ended string as a chain of 30 spring segments. Tension 4 N and
/// density 0.1 kg/m give v = 6.3249 m/s. The n-th mode is initialized and the
/// antinode's zero crossings give its frequency.
fn string_mode(n: usize) -> f64 {
    let segments = 30_usize;
    let length = 1.2_f64;
    let density = 0.1_f64;
    let tension = 4.0_f64;
    let spacing = length / segments as f64;
    let mass = density * spacing;
    let stiffness = 4000.0_f64;
    let rest_length = spacing - tension / stiffness;
    let amplitude = 0.005_f64;
    let world = world_create(v(0.0, 0.0, 0.0));
    let mut nodes = Vec::new();
    for index in 0..=segments {
        let x = index as f64 * spacing;
        let builder = rigid_body_builder_create(if index == 0 || index == segments {
            BodyStatus::Fixed as u32
        } else {
            BodyStatus::Dynamic as u32
        });
        let y =
            amplitude * (n as f64 * std::f64::consts::PI * index as f64 / segments as f64).sin();
        rigid_body_builder_set_translation(builder, v(x, y, 0.0));
        rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if index != 0 && index != segments {
            box_collider(world, body, v(0.005, 0.005, 0.005), mass / 1.0e-6);
        }
        nodes.push(body);
    }
    for index in 0..segments {
        let joint = joint_builder_create(4, v(rest_length, 0.0, 0.0), stiffness, 0.0);
        joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
        joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
        world_insert_impulse_joint(world, nodes[index], nodes[index + 1], joint, Bool::TRUE);
    }
    let probe = match n {
        1 => segments / 2,
        2 => segments / 4,
        _ => segments / 6,
    };
    let dt = 2.0e-5_f64;
    let mut previous = translation(world, nodes[probe]).y;
    let mut first = -1.0_f64;
    let mut period = -1.0_f64;
    for step in 1..=100_000 {
        world_step(world, dt);
        let current = translation(world, nodes[probe]).y;
        if (previous > 0.0 && current <= 0.0) || (previous < 0.0 && current >= 0.0) {
            let t = step as f64 * dt;
            if first < 0.0 {
                first = t;
            } else {
                period = 2.0 * (t - first);
                break;
            }
        }
        previous = current;
    }
    world_destroy(world);
    1.0 / period
}

/// Ring standing wave: 32 masses on a 1 m circumference loop, tension 4 N and
/// density 0.1 kg/m. A radial guide force in the x-y plane holds the ring at
/// constant radius without adding a z stiffness; the n-th out-of-plane mode is
/// initialized and the antinode frequency is measured.
fn ring_mode(n: usize) -> f64 {
    let count = 32_usize;
    let circumference = 1.0_f64;
    let radius = circumference / (2.0 * std::f64::consts::PI);
    let density = 0.1_f64;
    let tension = 4.0_f64;
    let mass = density * circumference / count as f64;
    let stiffness = 4000.0_f64;
    let chord = 2.0 * radius * (std::f64::consts::PI / count as f64).sin();
    let rest_length = chord - tension / stiffness;
    let amplitude = 0.002_f64;
    let guide = 1.0e5_f64;
    let world = world_create(v(0.0, 0.0, 0.0));
    let mut nodes = Vec::new();
    for index in 0..count {
        let theta = std::f64::consts::TAU * index as f64 / count as f64;
        let z = amplitude * (std::f64::consts::TAU * n as f64 * index as f64 / count as f64).sin();
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(
            builder,
            v(radius * theta.cos(), radius * theta.sin(), -z),
        );
        rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        box_collider(world, body, v(0.005, 0.005, 0.005), mass / 1.0e-6);
        nodes.push(body);
    }
    for index in 0..count {
        let next = (index + 1) % count;
        let joint = joint_builder_create(4, v(rest_length, 0.0, 0.0), stiffness, 0.0);
        joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
        joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
        world_insert_impulse_joint(world, nodes[index], nodes[next], joint, Bool::TRUE);
    }
    let probe = match n {
        2 => count / 8,
        3 => count / 12 + 1,
        _ => count / (2 * n),
    };
    let dt = 1.0e-5_f64;
    let mut previous = translation(world, nodes[probe]).z;
    let mut first = -1.0_f64;
    let mut period = -1.0_f64;
    for step in 1..=50_000 {
        for &node in &nodes {
            let position = translation(world, node);
            let radial = (position.x * position.x + position.y * position.y).sqrt();
            rigid_body_reset_force(world, node, Bool::TRUE);
            if radial > 1.0e-9 {
                let push = guide * (radius - radial);
                rigid_body_add_force(
                    world,
                    node,
                    v(push * position.x / radial, push * position.y / radial, 0.0),
                    Bool::TRUE,
                );
            }
        }
        world_step(world, dt);
        let current = translation(world, nodes[probe]).z;
        if (previous > 0.0 && current <= 0.0) || (previous < 0.0 && current >= 0.0) {
            let t = step as f64 * dt;
            if first < 0.0 {
                first = t;
            } else {
                period = 2.0 * (t - first);
                break;
            }
        }
        previous = current;
    }
    world_destroy(world);
    1.0 / period
}

/// Bearing friction: a 5 kg flywheel on a vertical revolute joint, decaying
/// under tau = tau0 + b * omega. The sampled angular velocities fit both terms.
fn bearing_friction() -> (f64, f64) {
    let radius = 0.2_f64;
    let density = 5.0 / (std::f64::consts::PI * radius * radius * 0.08);
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_angvel(builder, v(0.0, 20.0, 0.0));
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let wheel = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    cylinder_collider(world, wheel, radius, 0.04, density);
    let joint = joint_builder_create(1, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, pivot, wheel, joint, Bool::TRUE);
    let mass = rigid_body_get_mass(world, wheel);
    let inertia = 0.5 * mass * radius * radius;
    let (tau0, viscous) = (0.5_f64, 0.02_f64);
    let mut samples = vec![20.0_f64];
    let sample_every = 500;
    for step in 1..=5000 {
        let omega = angvel(world, wheel).y;
        let sign = if omega >= 0.0 { 1.0 } else { -1.0 };
        rigid_body_reset_torque(world, wheel, Bool::TRUE);
        rigid_body_add_torque(
            world,
            wheel,
            v(0.0, -(tau0 * sign + viscous * omega), 0.0),
            Bool::TRUE,
        );
        world_step(world, 1.0 / 2000.0);
        if step % sample_every == 0 {
            samples.push(angvel(world, wheel).y);
        }
    }
    let dt = sample_every as f64 / 2000.0;
    let mut sum_x = 0.0;
    let mut sum_y = 0.0;
    let mut sum_xx = 0.0;
    let mut sum_xy = 0.0;
    let mut count = 0.0;
    for pair in samples.windows(2) {
        let average = 0.5 * (pair[0] + pair[1]);
        if average < 1.0 {
            continue;
        }
        let torque = inertia * (pair[0] - pair[1]) / dt;
        sum_x += average;
        sum_y += torque;
        sum_xx += average * average;
        sum_xy += average * torque;
        count += 1.0;
    }
    let slope = (count * sum_xy - sum_x * sum_y) / (count * sum_xx - sum_x * sum_x);
    let intercept = (sum_y - slope * sum_x) / count;
    world_destroy(world);
    (intercept, slope)
}

/// Standard ball-mill point-mass model. A ball is held to the drum at radius r;
/// the normal force is N = m (r omega^2 + g cos theta), theta from the bottom.
/// It detaches at N = 0; for omega >= sqrt(g/r) it stays at the top.
fn ball_mill_model() {
    let radius = 0.23_f64;
    let critical = (G / radius).sqrt();
    println!(
        "  critical=sqrt(g/r)={critical:.4} rad/s ({:.3} rev/s)",
        critical / std::f64::consts::TAU
    );
    for omega in [3.0_f64, 4.5, 6.0, 6.5] {
        let ratio = radius * omega * omega / G;
        if ratio >= 1.0 {
            println!("  omega={omega:.1}  held at top (N_top>=0)");
        } else {
            let above_top = ratio.acos().to_degrees();
            let from_bottom = 180.0 - above_top;
            println!(
                "  omega={omega:.1}  detachment from top={above_top:.2} deg  from bottom={from_bottom:.2} deg"
            );
        }
    }
}

/// Rotating wheel with a test tube at radius r. At the top the water-plus-tube
/// normal force per mass is r omega^2 - g; it changes sign at omega = sqrt(g/r).
fn centrifugal_model() {
    let radius = 0.3_f64;
    let critical = (G / radius).sqrt();
    println!(
        "  critical=sqrt(g/r)={critical:.4} rad/s ({:.3} rev/s)",
        critical / std::f64::consts::TAU
    );
    for omega in [4.5_f64, 5.5, 6.5, 7.5] {
        let normal = radius * omega * omega - G;
        println!(
            "  omega={omega:.1}  top N/m={normal:.3} m/s^2  {}",
            if normal >= 0.0 {
                "held"
            } else {
                "leaves the tube"
            }
        );
    }
}

/// Two carts on a frictionless track exchange a 5 kg mass. Cart A (50 kg)
/// recoils after throwing, and cart B (60 kg) catches it; total x momentum
/// stays zero.
fn momentum_exchange() -> (f64, f64, f64, f64) {
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot_a = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let pivot_b_builder = rigid_body_builder_create(BodyStatus::Fixed as u32);
    rigid_body_builder_set_translation(pivot_b_builder, v(2.0, 0.0, 0.0));
    let pivot_b = world_insert_rigid_body(world, rigid_body_builder_build(pivot_b_builder));

    let make_cart = |world, pivot, x, density, velocity| {
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(builder, v(x, 0.0, 0.0));
        rigid_body_builder_set_linvel(builder, v(velocity, 0.0, 0.0));
        rigid_body_builder_set_gravity_scale(builder, 0.0);
        rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        box_collider(world, body, v(0.2, 0.2, 0.2), density);
        let joint = joint_builder_create(2, v(1.0, 0.0, 0.0), 0.0, 0.0);
        joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
        joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
        world_insert_impulse_joint(world, pivot, body, joint, Bool::TRUE);
        body
    };

    let cart_a = make_cart(world, pivot_a, 0.0, 50.0 / 0.064, -0.4);
    let cart_b = make_cart(world, pivot_b, 2.0, 60.0 / 0.064, 0.0);
    let load_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(load_builder, v(0.5, 0.0, 0.0));
    rigid_body_builder_set_linvel(load_builder, v(4.0, 0.0, 0.0));
    rigid_body_builder_set_gravity_scale(load_builder, 0.0);
    rigid_body_builder_set_can_sleep(load_builder, Bool::FALSE);
    let load = world_insert_rigid_body(world, rigid_body_builder_build(load_builder));
    box_collider(world, load, v(0.08, 0.08, 0.08), 5.0 / (0.16 * 0.16 * 0.16));

    for _ in 0..1000 {
        world_step(world, 1.0 / 2000.0);
    }
    let ma = rigid_body_get_mass(world, cart_a);
    let mb = rigid_body_get_mass(world, cart_b);
    let ml = rigid_body_get_mass(world, load);
    let va = linvel(world, cart_a).x;
    let vb = linvel(world, cart_b).x;
    let vl = linvel(world, load).x;
    let total = ma * va + mb * vb + ml * vl;
    world_destroy(world);
    (va, vb, vl, total)
}

/// Monkey and hunter: the projectile starts at (0, 0, 0) with (4, 2, 0) m/s
/// and the target at (2, 1, 0) with zero speed; both fall under the same g.
fn monkey_hunter() -> (f64, f64, f64) {
    let world = world_create(v(0.0, -G, 0.0));
    let projectile_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_linvel(projectile_builder, v(4.0, 2.0, 0.0));
    rigid_body_builder_set_can_sleep(projectile_builder, Bool::FALSE);
    let projectile = world_insert_rigid_body(world, rigid_body_builder_build(projectile_builder));
    ball_collider(world, projectile, 0.05, 1910.0);
    let target_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(target_builder, v(2.0, 1.0, 0.0));
    rigid_body_builder_set_can_sleep(target_builder, Bool::FALSE);
    let target = world_insert_rigid_body(world, rigid_body_builder_build(target_builder));
    ball_collider(world, target, 0.05, 1910.0);

    let mut drop_projectile = 0.0;
    let mut drop_target = 0.0;
    let mut contact = -1.0;
    for step in 1..=1200 {
        world_step(world, 1.0 / 2000.0);
        let p = translation(world, projectile);
        let t = translation(world, target);
        if step == 500 {
            drop_projectile = 2.0 * 0.25 - p.y;
            drop_target = 1.0 - t.y;
        }
        let dx = p.x - t.x;
        let dy = p.y - t.y;
        if contact < 0.0 && dx * dx + dy * dy <= 0.12 * 0.12 {
            contact = step as f64 / 2000.0;
        }
    }
    world_destroy(world);
    (drop_projectile, drop_target, contact)
}

/// A uniform wheel rolling down a 20 degree ramp. The energy balance is the
/// same as a Maxwell wheel: m g h = 1/2 m v^2 + 1/2 I omega^2, with v = R omega
/// for rolling without slip.
fn maxwell_rolling() -> (f64, f64, f64, f64, f64) {
    let angle = 20.0_f64.to_radians();
    let half_thick = 0.025_f64;
    let wheel_radius = 0.2_f64;
    let world = world_create(v(0.0, -G, 0.0));
    let ramp_builder = rigid_body_builder_create(BodyStatus::Fixed as u32);
    rigid_body_builder_set_rotation(ramp_builder, v(0.0, 0.0, -angle));
    let ramp = world_insert_rigid_body(world, rigid_body_builder_build(ramp_builder));
    box_collider_friction(world, ramp, v(3.0, half_thick, 0.3), 0.0, 0.9);

    let start_local = v(0.0, half_thick + wheel_radius, 0.0);
    let start = rotate_z(start_local, -angle);
    let wheel_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(wheel_builder, start);
    rigid_body_builder_set_can_sleep(wheel_builder, Bool::FALSE);
    let wheel = world_insert_rigid_body(world, rigid_body_builder_build(wheel_builder));
    let volume = std::f64::consts::PI * wheel_radius * wheel_radius * 2.0 * half_thick;
    cylinder_collider_rotated(
        world,
        wheel,
        wheel_radius,
        half_thick,
        1.0 / volume,
        0.9,
        v(std::f64::consts::FRAC_PI_2, 0.0, 0.0),
    );
    for _ in 0..2400 {
        world_step(world, 1.0 / 2000.0);
    }
    let position = translation(world, wheel);
    let velocity = linvel(world, wheel);
    let omega = angvel(world, wheel).z;
    let mass = rigid_body_get_mass(world, wheel);
    let inertia = 0.5 * mass * wheel_radius * wheel_radius;
    let speed = (velocity.x * velocity.x + velocity.y * velocity.y).sqrt();
    let kinetic = 0.5 * mass * speed * speed + 0.5 * inertia * omega * omega;
    let potential_drop = mass * G * (start.y - position.y);
    let rolling_error = (speed - wheel_radius * omega.abs()).abs();
    world_destroy(world);
    (
        speed,
        wheel_radius * omega.abs(),
        kinetic,
        potential_drop,
        rolling_error,
    )
}

fn main() {
    println!("Forced vibration");
    for ratio in [0.5_f64, 0.8, 0.95, 1.0, 1.05, 1.2, 1.5, 2.0] {
        let (measured, theory) = forced_amplitude(ratio);
        println!("  f/f0={ratio:.2}  A={measured:.6} m  theory={theory:.6} m");
    }
    println!("Damping ratio");
    let (zeta, peaks) = damping_ratio();
    println!("  peaks={peaks:.6?}  zeta={zeta:.4}");
    println!("  expected zeta=0.1000");
    println!("Lissajous");
    for (fx, fy, phase) in [
        (2.0_f64, 2.0_f64, std::f64::consts::FRAC_PI_2),
        (2.0, 4.0, 0.0),
        (2.0, 3.0, std::f64::consts::FRAC_PI_2),
    ] {
        let (mx, my, closure, rmin, rmax) = lissajous(fx, fy, phase);
        println!(
            "  {fx:.0}:{fy:.0} phase={phase:.3}  fx={mx:.3} fy={my:.3}  closure={closure:.2e}  radius={rmin:.4}..{rmax:.4}"
        );
    }
    println!("Kater reversible pendulum");
    let (h1, h2) = (0.2_f64, 0.416_833_333_333_333_3_f64);
    let t1 = kater_period(h1);
    let t2 = kater_period(h2);
    let length = h1 + h2;
    let g1 = 4.0 * std::f64::consts::PI.powi(2) * length / (t1 * t1);
    let g2 = 4.0 * std::f64::consts::PI.powi(2) * length / (t2 * t2);
    println!(
        "  h1={h1:.4} h2={h2:.6}  T1={t1:.4} s  T2={t2:.4} s  L={length:.4} m  g1={g1:.4} g2={g2:.4}"
    );
    println!("String standing waves");
    for n in 1..=3 {
        let frequency = string_mode(n);
        let speed = 2.0 * 1.2 * frequency / n as f64;
        println!(
            "  mode={n}  f={frequency:.4} Hz  v=2Lf/n={speed:.4} m/s  expected v={:.4}",
            (4.0_f64 / 0.1).sqrt()
        );
    }
    println!("Ring standing waves");
    for n in 2..=3 {
        let frequency = ring_mode(n);
        let speed = frequency * 1.0 / n as f64;
        println!(
            "  mode={n}  f={frequency:.4} Hz  v=fL/n={speed:.4} m/s  expected v={:.4}",
            (4.0_f64 / 0.1).sqrt()
        );
    }
    println!("Bearing friction");
    let (tau0, viscous) = bearing_friction();
    println!("  fit tau0={tau0:.4} N m  b={viscous:.4} N m s/rad  expected 0.5000 / 0.0200");
    println!("Ball mill");
    ball_mill_model();
    println!("Maxwell / rolling energy");
    let (speed, rim_speed, kinetic, potential_drop, rolling_error) = maxwell_rolling();
    println!(
        "  v={speed:.4} m/s  R*omega={rim_speed:.4} m/s  KE={kinetic:.4} J  m g h={potential_drop:.4} J  slip={rolling_error:.4} m/s"
    );
    println!("Centrifugal tube");
    centrifugal_model();
    println!("Momentum exchange");
    let (va, vb, vl, total) = momentum_exchange();
    println!("  vA={va:.3}  vB={vb:.3}  vLoad={vl:.3}  total P={total:.4} kg m/s (expected 0)");
    println!("Monkey and hunter");
    let (drop_projectile, drop_target, contact) = monkey_hunter();
    println!(
        "  drop at 0.25 s: projectile={drop_projectile:.4} m target={drop_target:.4} m  first contact={contact:.4} s"
    );
}
