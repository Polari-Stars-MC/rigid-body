//! Classic mechanics lab experiments on the MPS core, one headless run.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example classic_lab_dump --features core`
//!
//! The eight sections reproduce the textbook setups documented in the
//! `mps-web` classic-experiment chapters: Galileo's incline, the Atwood
//! machine, the air track, the simple and the coupled pendulum, the moment of
//! inertia, the gyroscope, the friction incline, Young's modulus, the
//! Cavendish torsion balance and the three fluid/gravity formula checks. Every
//! section prints the measured value next to the closed-form value so the
//! tutorial numbers can be regenerated from this binary.

use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider_with_parent,
};
use mps_core::rapier::events::world_set_coulomb_friction_law;
use mps_core::rapier::ffi::{BodyStatus, Bool, CoulombFrictionLaw, Quat, Vec3, WorldHandle};
use mps_core::rapier::joints::{
    joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
    world_insert_impulse_joint, world_joint_set_motor,
};
use mps_core::rapier::rigid_body::{
    rigid_body_add_force, rigid_body_add_torque, rigid_body_builder_build,
    rigid_body_builder_create, rigid_body_builder_set_additional_mass,
    rigid_body_builder_set_additional_mass_properties, rigid_body_builder_set_angvel,
    rigid_body_builder_set_can_sleep, rigid_body_builder_set_enabled_rotations,
    rigid_body_builder_set_gravity_scale, rigid_body_builder_set_linvel,
    rigid_body_builder_set_rotation, rigid_body_builder_set_translation, rigid_body_get_angvel_out,
    rigid_body_get_linvel_out, rigid_body_get_mass, rigid_body_get_rotation_out,
    rigid_body_get_translation_out, rigid_body_set_angvel, world_insert_rigid_body,
};
use mps_core::rapier::world::{
    world_apply_runtime_settings, world_create, world_destroy, world_step,
};

const G: f64 = 9.81;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn body_at(
    world: *mut WorldHandle,
    status: BodyStatus,
    position: Vec3,
    rotation: Option<Vec3>,
    linear_velocity: Option<Vec3>,
    angular_velocity: Option<Vec3>,
    gravity_scale: f64,
) -> u64 {
    let builder = rigid_body_builder_create(status as u32);
    rigid_body_builder_set_translation(builder, position);
    if let Some(rotation) = rotation {
        rigid_body_builder_set_rotation(builder, rotation);
    }
    if let Some(linear_velocity) = linear_velocity {
        rigid_body_builder_set_linvel(builder, linear_velocity);
    }
    if let Some(angular_velocity) = angular_velocity {
        rigid_body_builder_set_angvel(builder, angular_velocity);
    }
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let memory = rigid_body_builder_build(builder);
    assert!(!memory.is_null(), "rigid_body_builder_build failed");
    let handle = world_insert_rigid_body(world, memory);
    assert_ne!(handle, 0, "world_insert_rigid_body failed");
    handle
}

/// Dynamic body with all three rotations locked. The coupled-pendulum spring
/// and the Young's-modulus wire both rely on a body's local X axis staying
/// world-aligned for the whole run.
fn body_at_locked(
    world: *mut WorldHandle,
    status: BodyStatus,
    position: Vec3,
    gravity_scale: f64,
) -> u64 {
    let builder = rigid_body_builder_create(status as u32);
    rigid_body_builder_set_translation(builder, position);
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    rigid_body_builder_set_enabled_rotations(builder, Bool::FALSE, Bool::FALSE, Bool::FALSE);
    let memory = rigid_body_builder_build(builder);
    assert!(!memory.is_null(), "rigid_body_builder_build failed");
    let handle = world_insert_rigid_body(world, memory);
    assert_ne!(handle, 0, "world_insert_rigid_body failed");
    handle
}

fn collider_on(
    world: *mut WorldHandle,
    body: u64,
    shape_type: u32,
    shape_data: Vec3,
    density: f64,
    friction: f64,
    restitution: f64,
) {
    let builder = collider_builder_create(shape_type, shape_data);
    assert!(!builder.is_null(), "collider_builder_create failed");
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, restitution);
    let memory = collider_builder_build(builder);
    assert!(!memory.is_null(), "collider_builder_build failed");
    let handle = world_insert_collider_with_parent(world, memory, body);
    assert_ne!(handle, 0, "world_insert_collider_with_parent failed");
}

fn position(world: *mut WorldHandle, body: u64) -> Vec3 {
    let mut out = Vec3::default();
    rigid_body_get_translation_out(world, body, &mut out);
    out
}

fn velocity(world: *mut WorldHandle, body: u64) -> Vec3 {
    let mut out = Vec3::default();
    rigid_body_get_linvel_out(world, body, &mut out);
    out
}

fn angular_velocity(world: *mut WorldHandle, body: u64) -> Vec3 {
    let mut out = Vec3::default();
    rigid_body_get_angvel_out(world, body, &mut out);
    out
}

fn yaw(world: *mut WorldHandle, body: u64) -> f64 {
    let mut out = Quat {
        i: 0.0,
        j: 0.0,
        k: 0.0,
        w: 1.0,
    };
    rigid_body_get_rotation_out(world, body, &mut out);
    2.0 * out.j.atan2(out.w)
}

/// World direction of a body's local X axis, read from its rotation quaternion.
fn body_x_axis(world: *mut WorldHandle, body: u64) -> (f64, f64, f64) {
    let mut q = Quat {
        i: 0.0,
        j: 0.0,
        k: 0.0,
        w: 1.0,
    };
    rigid_body_get_rotation_out(world, body, &mut q);
    (
        1.0 - 2.0 * (q.j * q.j + q.k * q.k),
        2.0 * (q.w * q.k + q.i * q.j),
        2.0 * (q.i * q.k - q.w * q.j),
    )
}

/// Galileo: a frictionless ball slides down a 10 degree ramp; the distance at
/// one, two and three seconds must follow 1 : 4 : 9.
fn galileo_incline() {
    let world = world_create(v(0.0, -G, 0.0));
    let theta = 10.0_f64.to_radians();
    let ramp = body_at(
        world,
        BodyStatus::Fixed,
        v(0.0, 0.0, 0.0),
        Some(v(0.0, 0.0, -theta)),
        None,
        None,
        1.0,
    );
    collider_on(world, ramp, 1, v(10.0, 0.1, 2.0), 1.0, 0.0, 0.0);

    let normal = v(theta.sin(), theta.cos(), 0.0);
    let radius = 0.25;
    let start = v(normal.x * (0.1 + radius), normal.y * (0.1 + radius), 0.0);
    let ball = body_at(world, BodyStatus::Dynamic, start, None, None, None, 1.0);
    collider_on(world, ball, 0, v(radius, 0.0, 0.0), 1000.0, 0.0, 0.0);

    let tangent = v(theta.cos(), -theta.sin(), 0.0);
    let dt = 1.0 / 1000.0;
    let mut measured = Vec::new();
    for step in 1..=3000 {
        world_step(world, dt);
        if step % 1000 == 0 {
            let p = position(world, ball);
            let s = (p.x - start.x) * tangent.x + (p.y - start.y) * tangent.y;
            let t = step as f64 * dt;
            measured.push((t, s));
            println!(
                "  incline t={t:.1} s  s={s:.3} m  closed form={:.3} m",
                0.5 * G * theta.sin() * t * t
            );
        }
    }
    let ratios = measured
        .iter()
        .map(|(_, s)| s / measured[0].1)
        .collect::<Vec<_>>();
    println!(
        "  incline distance ratios {:.3} : {:.3} : {:.3}",
        ratios[0], ratios[1], ratios[2]
    );
    world_destroy(world);
}

/// Atwood: the reduced two-mass system. The net drive (m1 - m2) g acts on the
/// total mass m1 + m2; MPS has no massless-pulley constraint, so the reduced
/// equation is what the rigid-body world integrates.
fn atwood() {
    let world = world_create(v(0.0, 0.0, 0.0));
    let m1 = 0.6_f64;
    let m2 = 0.4_f64;
    let total = m1 + m2;
    let body = body_at(
        world,
        BodyStatus::Dynamic,
        v(0.0, 0.0, 0.0),
        None,
        None,
        None,
        0.0,
    );
    collider_on(world, body, 1, v(0.25, 0.25, 0.25), 8.0, 0.0, 0.0);
    for _ in 0..1000 {
        // mps-core clears user forces after every step, so the drive is
        // re-applied each step (torques persist; forces do not).
        rigid_body_add_force(world, body, v(0.0, -(m1 - m2) * G, 0.0), Bool::TRUE);
        world_step(world, 1.0 / 1000.0);
    }
    let now = position(world, body);
    let speed = velocity(world, body);
    let mass = rigid_body_get_mass(world, body);
    let acceleration = -speed.y;
    println!(
        "  atwood mass={mass:.3} kg  a={acceleration:.4} m/s^2  closed form={:.4}  s={:.4} m",
        G * (m1 - m2) / total,
        -now.y
    );
    world_destroy(world);
}

/// Air track: two 1 kg gliders, the first at 1 m/s and the second at rest.
/// Elastic contact swaps the velocities and keeps total momentum.
fn air_track() {
    let world = world_create(v(0.0, 0.0, 0.0));
    let _ = world_apply_runtime_settings(world, 16, 0, 0, 0, 0, 0);
    let first = body_at(
        world,
        BodyStatus::Dynamic,
        v(-0.5, 0.0, 0.0),
        None,
        Some(v(1.0, 0.0, 0.0)),
        None,
        0.0,
    );
    let second = body_at(
        world,
        BodyStatus::Dynamic,
        v(0.5, 0.0, 0.0),
        None,
        None,
        None,
        0.0,
    );
    for body in [first, second] {
        collider_on(world, body, 1, v(0.25, 0.25, 0.25), 8.0, 0.0, 1.0);
    }
    for _ in 0..4000 {
        world_step(world, 1.0 / 2000.0);
    }
    let a = velocity(world, first);
    let b = velocity(world, second);
    println!(
        "  air track v1={:.3}, v2={:.3} (closed form 0, 1)  p={:.3}",
        a.x,
        b.x,
        a.x + b.x
    );
    world_destroy(world);
}

/// Newton's cradle: five touching 0.1 m spheres, restitution 1. A sixth sphere
/// arrives at 1 m/s and only the far end should leave at 1 m/s.
fn newtons_cradle() {
    let world = world_create(v(0.0, 0.0, 0.0));
    let _ = world_apply_runtime_settings(world, 16, 0, 0, 0, 0, 0);
    let radius = 0.1_f64;
    let mut balls = Vec::new();
    for i in 0..5 {
        // A 2 mm gap makes each contact sequential; exactly touching spheres
        // present a simultaneous multi-contact the solver cannot resolve into
        // the textbook one-out result.
        let x = 0.202 * i as f64;
        let ball = body_at(
            world,
            BodyStatus::Dynamic,
            v(x, 0.0, 0.0),
            None,
            None,
            None,
            0.0,
        );
        collider_on(world, ball, 0, v(radius, 0.0, 0.0), 1000.0, 0.0, 1.0);
        balls.push(ball);
    }
    let striker = body_at(
        world,
        BodyStatus::Dynamic,
        v(-0.202, 0.0, 0.0),
        None,
        Some(v(1.0, 0.0, 0.0)),
        None,
        0.0,
    );
    collider_on(world, striker, 0, v(radius, 0.0, 0.0), 1000.0, 0.0, 1.0);
    for _ in 0..4000 {
        world_step(world, 1.0 / 2000.0);
    }
    let speeds = balls
        .iter()
        .map(|&ball| velocity(world, ball).x)
        .collect::<Vec<_>>();
    println!(
        "  cradle striker={:.3}  chain={:.3} {:.3} {:.3} {:.3} {:.3}",
        velocity(world, striker).x,
        speeds[0],
        speeds[1],
        speeds[2],
        speeds[3],
        speeds[4]
    );
    world_destroy(world);
}

/// One-dimensional collisions: two equal 4.19 kg spheres meet at 1 m/s. With
/// restitution 1 the velocities swap; with restitution 0 both leave at 0.5 m/s
/// and kinetic energy halves while momentum stays 1 kg m/s.
fn collisions() {
    for restitution in [1.0_f64, 0.0_f64] {
        let world = world_create(v(0.0, 0.0, 0.0));
        let _ = world_apply_runtime_settings(world, 16, 0, 0, 0, 0, 0);
        let first = body_at(
            world,
            BodyStatus::Dynamic,
            v(-0.5, 0.0, 0.0),
            None,
            Some(v(1.0, 0.0, 0.0)),
            None,
            0.0,
        );
        let second = body_at(
            world,
            BodyStatus::Dynamic,
            v(0.5, 0.0, 0.0),
            None,
            None,
            None,
            0.0,
        );
        for body in [first, second] {
            collider_on(world, body, 0, v(0.1, 0.0, 0.0), 1000.0, 0.0, restitution);
        }
        for _ in 0..4000 {
            world_step(world, 1.0 / 2000.0);
        }
        let v1 = velocity(world, first).x;
        let v2 = velocity(world, second).x;
        let mass = rigid_body_get_mass(world, first);
        let before = mass * 1.0;
        let after = mass * (v1 + v2);
        let ke_before = 0.5 * mass * 1.0;
        let ke_after = 0.5 * mass * (v1 * v1 + v2 * v2);
        println!(
            "  collision e={restitution:.0}  v1={v1:.3} v2={v2:.3}  p {before:.3}->{after:.3}  KE {ke_before:.3}->{ke_after:.3}"
        );
        world_destroy(world);
    }
}

/// Simple pendulum: a 1 m rope joint and a 1 kg bob, released at 5 degrees.
/// Two consecutive x-axis zero crossings are half a period apart.
fn simple_pendulum() {
    let world = world_create(v(0.0, -G, 0.0));
    let pivot = body_at(
        world,
        BodyStatus::Fixed,
        v(0.0, 3.0, 0.0),
        None,
        None,
        None,
        1.0,
    );
    let length = 1.0_f64;
    let angle = 5.0_f64.to_radians();
    let bob = body_at(
        world,
        BodyStatus::Dynamic,
        v(length * angle.sin(), 3.0 - length * angle.cos(), 0.0),
        None,
        None,
        None,
        1.0,
    );
    collider_on(world, bob, 0, v(0.05, 0.0, 0.0), 1910.0, 0.0, 0.0);
    let joint = joint_builder_create(3, v(0.0, 0.0, 0.0), length, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    let handle = world_insert_impulse_joint(world, pivot, bob, joint, Bool::TRUE);
    assert_ne!(handle, 0, "pendulum joint");

    let dt = 1.0 / 1000.0;
    let mut previous = length * angle.sin();
    let mut last_crossing: Option<f64> = None;
    let mut period: Option<f64> = None;
    for step in 1..=6000 {
        world_step(world, dt);
        let x = position(world, bob).x;
        let t = step as f64 * dt;
        if (previous > 0.0 && x <= 0.0) || (previous < 0.0 && x >= 0.0) {
            if let Some(t0) = last_crossing {
                period = Some(2.0 * (t - t0));
                break;
            }
            last_crossing = Some(t);
        }
        previous = x;
    }
    let closed = 2.0 * std::f64::consts::PI * (length / G).sqrt();
    println!(
        "  pendulum T={:.4} s  closed form={closed:.4} s",
        period.expect("pendulum did not cross twice")
    );
    world_destroy(world);
}

/// Coupled pendula: two 1 m, 1 kg pendula joined by a 1 N/m spring whose rest
/// length is the 0.5 m equilibrium separation. Energy moves from the first bob
/// to the second and back with the beat period 2 pi / (wd - w0).
fn coupled_pendula() {
    let world = world_create(v(0.0, -G, 0.0));
    let length = 1.0_f64;
    let angle = 5.0_f64.to_radians();
    let pivot_left = body_at(
        world,
        BodyStatus::Fixed,
        v(-0.25, 3.0, 0.0),
        None,
        None,
        None,
        1.0,
    );
    let pivot_right = body_at(
        world,
        BodyStatus::Fixed,
        v(0.25, 3.0, 0.0),
        None,
        None,
        None,
        1.0,
    );
    let left = body_at_locked(
        world,
        BodyStatus::Dynamic,
        v(
            -0.25 + length * angle.sin(),
            3.0 - length * angle.cos(),
            0.0,
        ),
        1.0,
    );
    let right = body_at_locked(world, BodyStatus::Dynamic, v(0.25, 3.0 - length, 0.0), 1.0);
    for (body, pivot) in [(left, pivot_left), (right, pivot_right)] {
        collider_on(world, body, 0, v(0.05, 0.0, 0.0), 1910.0, 0.0, 0.0);
        let rope = joint_builder_create(3, v(0.0, 0.0, 0.0), length, 0.0);
        joint_builder_set_local_anchor1(rope, v(0.0, 0.0, 0.0));
        joint_builder_set_local_anchor2(rope, v(0.0, 0.0, 0.0));
        world_insert_impulse_joint(world, pivot, body, rope, Bool::TRUE);
    }
    let spring = joint_builder_create(4, v(0.5, 0.0, 0.0), 1.0, 0.0);
    joint_builder_set_local_anchor1(spring, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(spring, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, left, right, spring, Bool::TRUE);

    let dt = 1.0 / 500.0;
    let beat = std::f64::consts::TAU / ((G / length + 2.0 / 1.0).sqrt() - (G / length).sqrt());
    println!("  coupled beat period={beat:.2} s");
    for step in 1..=6000 {
        world_step(world, dt);
        let t = step as f64 * dt;
        if (t - 2.5).abs() < dt / 2.0
            || (t - 5.0).abs() < dt / 2.0
            || (t - 7.5).abs() < dt / 2.0
            || (t - 10.0).abs() < dt / 2.0
            || (t - 12.0).abs() < dt / 2.0
        {
            let l = position(world, left).x + 0.25;
            let r = position(world, right).x - 0.25;
            println!("  coupled t={t:.1} s  x1={l:+.4} m  x2={r:+.4} m");
        }
    }
    world_destroy(world);
}

/// Moment of inertia: a 1 kg, 0.1 x 0.2 x 0.04 m block receives a 0.01 N m
/// torque about its vertical axis. I = m (a^2 + c^2) / 12 and alpha = tau / I.
fn moment_of_inertia() {
    let world = world_create(v(0.0, 0.0, 0.0));
    let block = body_at(
        world,
        BodyStatus::Dynamic,
        v(0.0, 0.0, 0.0),
        None,
        None,
        None,
        0.0,
    );
    // 0.1 * 0.2 * 0.04 = 8e-4 m^3; density 1250 gives exactly 1 kg.
    collider_on(world, block, 1, v(0.05, 0.1, 0.02), 1250.0, 0.0, 0.0);
    rigid_body_add_torque(world, block, v(0.0, 0.01, 0.0), Bool::TRUE);
    for _ in 0..1000 {
        world_step(world, 1.0 / 1000.0);
    }
    let omega = angular_velocity(world, block).y;
    let inertia = 0.01 / omega;
    let closed = 1.0 * (0.1_f64 * 0.1 + 0.04 * 0.04) / 12.0;
    println!(
        "  inertia omega={omega:.4} rad/s  I_measured={inertia:.6e} kg m^2  closed form={closed:.6e}"
    );
    world_destroy(world);
}

/// Gyroscope: a 0.5 kg disc with its centre of mass 0.2 m from a spherical
/// support, spinning at 200 rad/s. The steady precession is mgd / (Ix w).
fn gyroscope() {
    let world = world_create(v(0.0, -G, 0.0));
    let pivot = body_at(
        world,
        BodyStatus::Fixed,
        v(0.0, 0.0, 0.0),
        None,
        None,
        None,
        1.0,
    );
    let mass = 0.5_f64;
    let arm = 0.2_f64;
    let spin = 200.0_f64;
    let ix = 0.5 * mass * 0.1 * 0.1;
    let precession = mass * G * arm / (ix * spin);
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(builder, v(0.0, 0.0, 0.0));
    rigid_body_builder_set_additional_mass_properties(
        builder,
        v(arm, 0.0, 0.0),
        mass,
        v(ix, 0.5 * ix, 0.5 * ix),
    );
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    rigid_body_builder_set_gravity_scale(builder, 1.0);
    let gyro = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    assert_ne!(gyro, 0, "gyro insert");
    let joint = joint_builder_create(5, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, pivot, gyro, joint, Bool::TRUE);
    // A collider-less body takes its additional mass properties on the first
    // step, so the spin is set after that step instead of in the builder.
    let dt = 1.0e-5_f64;
    world_step(world, dt);
    rigid_body_set_angvel(world, gyro, v(spin, precession, 0.0), Bool::TRUE);
    let mut azimuth_at_one = 0.0_f64;
    for step in 1..=150000 {
        world_step(world, dt);
        if step == 100000 || step == 150000 {
            let (ax, ay, az) = body_x_axis(world, gyro);
            let azimuth = (-az).atan2(ax);
            if step == 100000 {
                azimuth_at_one = azimuth;
            }
            println!(
                "  gyro t={:.2} s  azimuth={azimuth:.4} rad  tilt={ay:+.4} rad",
                step as f64 * dt,
            );
        }
    }
    let (ax, _, az) = body_x_axis(world, gyro);
    let azimuth = (-az).atan2(ax);
    println!(
        "  gyroscope Omega={:.4} rad/s over 1.0-1.5 s  closed form={precession:.4}  spin={spin:.0}",
        (azimuth - azimuth_at_one) / 0.5
    );
    world_destroy(world);
}

/// Friction incline: static 0.5, dynamic 0.4. At 20 degrees tan(theta) < 0.5
/// holds; at 30 degrees the block slides with a = g (sin - 0.4 cos).
fn friction_incline(angle_degrees: f64) {
    let world = world_create(v(0.0, -G, 0.0));
    let theta = angle_degrees.to_radians();
    let law = CoulombFrictionLaw {
        static_coefficient: 0.5,
        dynamic_coefficient: 0.4,
        velocity_threshold: 0.01,
        enabled: Bool::TRUE,
    };
    assert_ne!(
        world_set_coulomb_friction_law(world, law),
        Bool::FALSE,
        "Coulomb law"
    );
    let _ = world_apply_runtime_settings(world, 8, 0, 0, 0, 0, 0);

    let ramp = body_at(
        world,
        BodyStatus::Fixed,
        v(0.0, 0.0, 0.0),
        Some(v(0.0, 0.0, -theta)),
        None,
        None,
        1.0,
    );
    collider_on(world, ramp, 1, v(5.0, 0.1, 2.0), 1.0, 0.5, 0.0);
    let normal = v(theta.sin(), theta.cos(), 0.0);
    let start = v(normal.x * 0.2, normal.y * 0.2, 0.0);
    let block = body_at(
        world,
        BodyStatus::Dynamic,
        start,
        Some(v(0.0, 0.0, -theta)),
        None,
        None,
        1.0,
    );
    collider_on(world, block, 1, v(0.1, 0.1, 0.1), 125.0, 0.5, 0.0);
    for _ in 0..1000 {
        world_step(world, 1.0 / 1000.0);
    }
    let p = position(world, block);
    let tangent = v(theta.cos(), -theta.sin(), 0.0);
    let distance = (p.x - start.x) * tangent.x + (p.y - start.y) * tangent.y;
    println!(
        "  friction {angle_degrees:.0} deg  s={distance:.4} m  closed form {}",
        if theta.tan() <= 0.5 {
            "0 (holds)".to_string()
        } else {
            format!("{:.4} m", 0.5 * G * (theta.sin() - 0.4 * theta.cos()))
        }
    );
    world_destroy(world);
}

/// Young's modulus: a 10 kg mass hangs from a 2 m wire of area 1e-6 m^2,
/// E = 200 GPa. The spring joint stiffness is E A / L0; the settled extension
/// must be mg L0 / (E A).
fn youngs_modulus() {
    let world = world_create(v(0.0, -G, 0.0));
    let length = 2.0_f64;
    let area = 1.0e-6_f64;
    let modulus = 200.0e9_f64;
    let stiffness = modulus * area / length;
    let mass = 10.0_f64;
    // Local X of both bodies points along world -Y, so the spring joint's LinX
    // axis is the wire direction.
    let rotation = Some(v(0.0, 0.0, -std::f64::consts::FRAC_PI_2));
    let anchor = body_at(
        world,
        BodyStatus::Fixed,
        v(0.0, 0.0, 0.0),
        rotation,
        None,
        None,
        1.0,
    );
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(builder, v(0.0, -length, 0.0));
    rigid_body_builder_set_rotation(builder, v(0.0, 0.0, -std::f64::consts::FRAC_PI_2));
    rigid_body_builder_set_additional_mass(builder, mass);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    rigid_body_builder_set_enabled_rotations(builder, Bool::FALSE, Bool::FALSE, Bool::FALSE);
    let weight = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    assert_ne!(weight, 0, "weight insert");
    let spring = joint_builder_create(4, v(length, 0.0, 0.0), stiffness, 200.0);
    joint_builder_set_local_anchor1(spring, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(spring, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, anchor, weight, spring, Bool::TRUE);
    for _ in 0..2000 {
        world_step(world, 1.0 / 2000.0);
    }
    let y = position(world, weight).y;
    let extension = -y - length;
    let recovered = (mass * G / area) / (extension / length);
    println!(
        "  young extension={extension:.6e} m  closed form={:.6e}  E_measured={recovered:.4e} Pa",
        mass * G * length / (modulus * area)
    );
    world_destroy(world);
}

/// Cavendish: the bar is held by a revolute joint whose 1e-5 N m/rad position
/// motor plays the torsion fibre. Two 158 kg spheres at 0.23 m from a 0.73 kg
/// pair on a 0.2 m bar apply 2 G M m L / d^2; the equilibrium twist recovers G.
fn cavendish() {
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot = body_at(
        world,
        BodyStatus::Fixed,
        v(0.0, 0.0, 0.0),
        None,
        None,
        None,
        1.0,
    );
    // 0.2 x 0.005 x 0.005 m, density 1000: m = 5 g, Iy = 1.6677e-5 kg m^2.
    let bar = body_at(
        world,
        BodyStatus::Dynamic,
        v(0.0, 0.0, 0.0),
        None,
        None,
        None,
        0.0,
    );
    collider_on(world, bar, 1, v(0.1, 0.0025, 0.0025), 1000.0, 0.0, 0.0);
    let joint = joint_builder_create(1, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    let handle = world_insert_impulse_joint(world, pivot, bar, joint, Bool::TRUE);
    let kappa = 1.0e-5_f64;
    let damping = 2.0e-5_f64;
    assert_ne!(
        world_joint_set_motor(world, handle, 3, 0.0, kappa, damping, 1.0),
        Bool::FALSE,
        "torsion motor"
    );
    let big = 158.0_f64;
    let small = 0.73_f64;
    let distance = 0.23_f64;
    let arm = 0.1_f64;
    let torque = 2.0 * mps_formula::constants::G * big * small * arm / (distance * distance);
    rigid_body_add_torque(world, bar, v(0.0, torque, 0.0), Bool::TRUE);
    for _ in 0..30000 {
        world_step(world, 1.0 / 1000.0);
    }
    let theta = yaw(world, bar);
    let recovered = kappa * theta * distance * distance / (2.0 * big * small * arm);
    println!(
        "  cavendish torque={torque:.4e} N m  theta={theta:.5e} rad  G_measured={recovered:.5e} (true {:.5e})",
        mps_formula::constants::G
    );
    world_destroy(world);
}

/// Kepler's third law and the fluid/material formula layer.
fn formulas() {
    let gm = mps_formula::celestial_data::EARTH_GM;
    for radius in [7.0e6_f64, 1.4e7_f64, 2.8e7_f64] {
        let t = mps_formula::spaceflight::kepler_period(gm, radius).expect("kepler");
        println!(
            "  kepler a={radius:.0e} m  T={:.1} s  T^2/a^3={:.6e}",
            t,
            t * t / (radius * radius * radius)
        );
    }
    // Torricelli barometer: h = p / (rho g).
    let h = 101_325.0 / (13_546.0 * 9.806_65);
    println!(
        "  torricelli mercury column {:.4} m = {:.1} mmHg",
        h,
        h * 1000.0
    );
    // Venturi: 4:1 area contraction, 2 m/s inlet, water at 1000 kg/m^3.
    let (rho, a1, a2, v1) = (1000.0_f64, 4.0_f64, 1.0_f64, 2.0_f64);
    let v2 = v1 * a1 / a2;
    let dp = 0.5 * rho * (v2 * v2 - v1 * v1);
    println!("  venturi v2={v2:.1} m/s  dp={dp:.0} Pa  (continuity and Bernoulli)");
    // Reynolds: water, 50 mm pipe, 1 m/s.
    let re = mps_formula::scientists::osborne_reynolds::formulas::reynolds_number_pipe(
        1000.0, 1.0, 0.05, 1.0e-3,
    )
    .expect("reynolds");
    let regime = mps_formula::fluid::flow_regime(re);
    let critical = mps_formula::scientists::osborne_reynolds::formulas::critical_velocity(
        2300.0, 1.0e-3, 1000.0, 0.05,
    )
    .expect("critical");
    println!("  reynolds Re={re:.0} regime={regime}  critical velocity={critical:.4} m/s");
    // Young's modulus from stress and strain.
    let stress = 10.0 * G / 1.0e-6;
    let strain = 4.905e-4 / 2.0;
    let e = mps_formula::material_mechanics::stress_from_strain(200.0e9, strain).unwrap_or(0.0)
        / strain;
    println!("  material stress={stress:.4e} Pa  strain={strain:.6e}  E={e:.4e} Pa");
    // Melde string: v = sqrt(T / mu), f_n = n v / (2 L).
    let (tension, mu, length) = (10.0_f64, 0.02_f64, 1.2_f64);
    let speed = (tension / mu).sqrt();
    println!(
        "  melde v={speed:.2} m/s  f1={:.3} Hz  lambda1={:.2} m",
        speed / (2.0 * length),
        2.0 * length
    );
}

fn main() {
    println!("Galileo incline");
    galileo_incline();
    println!("Atwood machine");
    atwood();
    println!("Air track");
    air_track();
    println!("Newton's cradle");
    newtons_cradle();
    println!("Elastic and inelastic collisions");
    collisions();
    println!("Simple pendulum");
    simple_pendulum();
    println!("Coupled pendula");
    coupled_pendula();
    println!("Moment of inertia");
    moment_of_inertia();
    println!("Gyroscope");
    gyroscope();
    println!("Friction incline");
    friction_incline(20.0);
    friction_incline(30.0);
    println!("Young's modulus");
    youngs_modulus();
    println!("Cavendish");
    cavendish();
    println!("Formula checks");
    formulas();
}
