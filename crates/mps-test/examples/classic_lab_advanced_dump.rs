//! Advanced classic experiments: the trifilar pendulum, gyroscope precession
//! and nutation, the intermediate-axis theorem, pipe losses, jets, tension and
//! torsion. Companion to `classic_lab_dump.rs`.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example classic_lab_advanced_dump --features core`

use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider_with_parent,
};
use mps_core::rapier::ffi::{BodyStatus, Bool, Quat, Vec3};
use mps_core::rapier::joints::{
    joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
    world_insert_impulse_joint, world_joint_set_motor,
};
use mps_core::rapier::rigid_body::{
    rigid_body_add_torque, rigid_body_builder_build, rigid_body_builder_create,
    rigid_body_builder_set_additional_mass_properties, rigid_body_builder_set_angvel,
    rigid_body_builder_set_can_sleep, rigid_body_builder_set_gravity_scale,
    rigid_body_builder_set_rotation, rigid_body_builder_set_translation, rigid_body_get_angvel_out,
    rigid_body_get_mass, rigid_body_get_rotation_out, rigid_body_set_angvel,
    world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const G: f64 = 9.81;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn collider_on(
    world: *mut mps_core::rapier::ffi::WorldHandle,
    body: u64,
    shape_type: u32,
    shape_data: Vec3,
    density: f64,
) {
    let builder = collider_builder_create(shape_type, shape_data);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    let memory = collider_builder_build(builder);
    world_insert_collider_with_parent(world, memory, body);
}

fn yaw(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> f64 {
    let mut q = Quat {
        i: 0.0,
        j: 0.0,
        k: 0.0,
        w: 1.0,
    };
    rigid_body_get_rotation_out(world, body, &mut q);
    2.0 * q.j.atan2(q.w)
}

fn axis_azimuth(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> f64 {
    let mut q = Quat {
        i: 0.0,
        j: 0.0,
        k: 0.0,
        w: 1.0,
    };
    rigid_body_get_rotation_out(world, body, &mut q);
    let ax = 1.0 - 2.0 * (q.j * q.j + q.k * q.k);
    let az = 2.0 * (q.i * q.k - q.w * q.j);
    (-az).atan2(ax)
}

fn axis_dot(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64, axis: usize) -> f64 {
    let mut q = Quat {
        i: 0.0,
        j: 0.0,
        k: 0.0,
        w: 1.0,
    };
    rigid_body_get_rotation_out(world, body, &mut q);
    match axis {
        0 => 1.0 - 2.0 * (q.j * q.j + q.k * q.k),
        1 => 1.0 - 2.0 * (q.i * q.i + q.k * q.k),
        _ => 1.0 - 2.0 * (q.i * q.i + q.j * q.j),
    }
}

/// Trifilar pendulum: a 0.4 x 0.02 x 0.4 m plate, three 1 m wires on a
/// 0.15 m radius, plus a 0.5 kg point mass at `offset` from the axis. The
/// measured period gives I = m g R^2 T^2 / (4 pi^2 L).
fn trifilar(offset: f64) -> (f64, f64) {
    let theta0 = 5.0_f64.to_radians();
    let total_mass = 2.1_f64;
    let radius = 0.15_f64;
    let wire_length = 1.0_f64;
    let kappa = total_mass * G * radius * radius / wire_length;
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(builder, v(0.0, 0.0, 0.0));
    rigid_body_builder_set_rotation(builder, v(0.0, theta0, 0.0));
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    rigid_body_builder_set_additional_mass_properties(
        builder,
        v(offset, 0.0, 0.0),
        0.5,
        v(0.0, 0.0, 0.0),
    );
    let plate = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    collider_on(world, plate, 1, v(0.2, 0.01, 0.2), 500.0);
    let joint = joint_builder_create(1, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    let handle = world_insert_impulse_joint(world, pivot, plate, joint, Bool::TRUE);
    world_joint_set_motor(world, handle, 3, 0.0, kappa, 0.0, 1.0);
    let dt = 1.0 / 2000.0;
    world_step(world, dt);
    println!(
        "  trifilar offset={offset:.2} m  mass={:.3} kg  kappa={kappa:.4} N m/rad",
        rigid_body_get_mass(world, plate)
    );
    let mut previous = yaw(world, plate);
    let mut first = -1.0_f64;
    let mut period = -1.0_f64;
    for step in 1..=12000 {
        world_step(world, dt);
        let current = yaw(world, plate);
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
    let inertia = kappa * period * period / (4.0 * std::f64::consts::PI * std::f64::consts::PI);
    world_destroy(world);
    (period, inertia)
}

/// Gyroscope: a 0.5 kg disc with its COM 0.2 m from a spherical support,
/// Ix = 2.5e-3 kg m^2. The steady precession is mgd / (Ix w).
fn gyro_run(spin: f64, initial_precession: f64) -> (f64, f64) {
    let world = world_create(v(0.0, -G, 0.0));
    let pivot = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let (mass, arm) = (0.5_f64, 0.2_f64);
    let ix = 0.5 * mass * 0.1 * 0.1;
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_additional_mass_properties(
        builder,
        v(arm, 0.0, 0.0),
        mass,
        v(ix, 0.5 * ix, 0.5 * ix),
    );
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    rigid_body_builder_set_gravity_scale(builder, 1.0);
    let gyro = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let joint = joint_builder_create(5, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, pivot, gyro, joint, Bool::TRUE);

    let dt = 1.0e-5_f64;
    world_step(world, dt);
    rigid_body_set_angvel(world, gyro, v(spin, initial_precession, 0.0), Bool::TRUE);
    let mut azimuth_at_half = 0.0;
    let mut tilt_max = 0.0;
    for step in 1..=150000 {
        world_step(world, dt);
        let mut q = Quat {
            i: 0.0,
            j: 0.0,
            k: 0.0,
            w: 1.0,
        };
        rigid_body_get_rotation_out(world, gyro, &mut q);
        let tilt = 2.0 * (q.i * q.j + q.w * q.k).abs();
        if step > 50000 && tilt > tilt_max {
            tilt_max = tilt;
        }
        if step == 50000 {
            azimuth_at_half = axis_azimuth(world, gyro);
        }
    }
    let mut delta = axis_azimuth(world, gyro) - azimuth_at_half;
    if delta < -std::f64::consts::PI {
        delta += std::f64::consts::TAU;
    } else if delta > std::f64::consts::PI {
        delta -= std::f64::consts::TAU;
    }
    let rate = delta;
    world_destroy(world);
    (rate, tilt_max)
}

/// Intermediate-axis theorem: a 0.3 x 0.2 x 0.1 m box spins at 5 rad/s about
/// one principal axis, with a 1e-3 rad/s perturbation about the other two.
fn intermediate(axis: usize) -> (f64, f64) {
    let world = world_create(v(0.0, 0.0, 0.0));
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    let spin = 5.0_f64;
    let kick = 1.0e-3_f64;
    let velocity = match axis {
        0 => v(spin, kick, kick),
        1 => v(kick, spin, kick),
        _ => v(kick, kick, spin),
    };
    rigid_body_builder_set_angvel(builder, velocity);
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    collider_on(world, body, 1, v(0.15, 0.1, 0.05), 1000.0 / 6.0);
    let mut min_dot = 1.0_f64;
    let dt = 1.0 / 2000.0;
    for step in 1..=20000 {
        world_step(world, dt);
        let dot = axis_dot(world, body, axis);
        if dot < min_dot {
            min_dot = dot;
        }
        if step == 20000 {
            let mut speed = Vec3::default();
            rigid_body_get_angvel_out(world, body, &mut speed);
            println!(
                "  intermediate axis={axis}  final dot={dot:.4}  min dot={min_dot:.4}  w=({:.3}, {:.3}, {:.3})",
                speed.x, speed.y, speed.z
            );
        }
    }
    let final_dot = axis_dot(world, body, axis);
    world_destroy(world);
    (min_dot, final_dot)
}

/// Free nutation: a torque-free symmetric top spun at 200 rad/s about its
/// symmetry axis, with a 20 rad/s transverse component. The x axis precesses
/// about the constant angular momentum at L / I_transverse.
fn free_nutation() -> (f64, f64) {
    let world = world_create(v(0.0, 0.0, 0.0));
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_additional_mass_properties(
        builder,
        v(0.0, 0.0, 0.0),
        0.5,
        v(0.0025, 0.00125, 0.00125),
    );
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let dt = 1.0e-5_f64;
    world_step(world, dt);
    rigid_body_set_angvel(world, body, v(200.0, 20.0, 0.0), Bool::TRUE);

    let mut max_tilt = 0.0_f64;
    let mut previous_z = 0.0_f64;
    let mut first_crossing = -1.0_f64;
    let mut period = -1.0_f64;
    for step in 1..=20000 {
        world_step(world, dt);
        let mut q = Quat {
            i: 0.0,
            j: 0.0,
            k: 0.0,
            w: 1.0,
        };
        rigid_body_get_rotation_out(world, body, &mut q);
        let dot_x = 1.0 - 2.0 * (q.j * q.j + q.k * q.k);
        let tilt = dot_x.clamp(-1.0, 1.0).acos();
        if tilt > max_tilt {
            max_tilt = tilt;
        }
        let z = 2.0 * (q.i * q.k - q.w * q.j);
        if (previous_z > 0.0 && z <= 0.0) || (previous_z < 0.0 && z >= 0.0) {
            let t = step as f64 * dt;
            if first_crossing < 0.0 {
                first_crossing = t;
            } else if period < 0.0 {
                period = 2.0 * (t - first_crossing);
            }
        }
        previous_z = z;
    }
    world_destroy(world);
    (max_tilt, std::f64::consts::TAU / period)
}

fn fluid_lab() {
    let pressure = 101_325.0_f64;
    let mercury = 13_546.0_f64;
    let column = pressure / (mercury * 9.806_65);
    println!("  torricelli h={column:.4} m ({:.1} mmHg)", column * 1000.0);
    let air = 1.225_f64;
    let speed = 30.0_f64;
    println!(
        "  pitot air v={speed:.0} m/s  q={:.2} Pa",
        0.5 * air * speed * speed
    );
    let water = 1000.0_f64;
    let (v1, ratio) = (2.0_f64, 4.0_f64);
    let v2 = v1 * ratio;
    println!(
        "  venturi v2={v2:.1} m/s  dp={:.0} Pa",
        0.5 * water * (v2 * v2 - v1 * v1)
    );
    let viscosity = 1.0e-3_f64;
    let diameter = 0.05_f64;
    let pipe_speed = 1.0_f64;
    let re = mps_formula::scientists::osborne_reynolds::formulas::reynolds_number_pipe(
        water, pipe_speed, diameter, viscosity,
    )
    .expect("positive inputs");
    let friction = mps_formula::fluid::darcy_friction_factor(re, 1.0e-4).expect("positive inputs");
    let head_friction = friction * (10.0 / diameter) * pipe_speed * pipe_speed / (2.0 * G);
    let k_total = 5.4_f64;
    let head_local = k_total * pipe_speed * pipe_speed / (2.0 * G);
    let drop = water * G * (head_friction + head_local);
    println!(
        "  pipe Re={re:.0}  f={friction:.5}  h_f={head_friction:.4} m  h_m={head_local:.4} m  dp={drop:.0} Pa"
    );
    let jet_diameter = 0.01_f64;
    let jet_area = std::f64::consts::PI * jet_diameter * jet_diameter / 4.0;
    let jet_speed = 10.0_f64;
    let flow = water * jet_area * jet_speed;
    println!(
        "  jet m_dot={flow:.4} kg/s  flat={:.3} N  half-turn={:.3} N",
        flow * jet_speed,
        2.0 * flow * jet_speed
    );
    println!(
        "  reynolds regime={}  critical v={:.4} m/s",
        mps_formula::fluid::flow_regime(re),
        mps_formula::scientists::osborne_reynolds::formulas::critical_velocity(
            2300.0, viscosity, water, diameter
        )
        .expect("positive inputs")
    );
}

fn torsion_test() {
    let diameter = 0.02_f64;
    let length = 1.0_f64;
    let young = 200.0e9_f64;
    let poisson = 0.3_f64;
    let torque = 100.0_f64;
    let shear =
        mps_formula::material_mechanics::shear_modulus(young, poisson).expect("valid steel");
    let polar = std::f64::consts::PI * diameter.powi(4) / 32.0;
    let stiffness = shear * polar / length;
    let tau = torque * (diameter / 2.0) / polar;
    println!(
        "  torsion G={shear:.4e} Pa  J={polar:.4e} m^4  K={stiffness:.1} N m/rad  tau={tau:.2e} Pa"
    );
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    collider_on(world, body, 1, v(0.2, 0.2, 0.05), 500.0);
    let joint = joint_builder_create(1, v(1.0, 0.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    let handle = world_insert_impulse_joint(world, pivot, body, joint, Bool::TRUE);
    world_joint_set_motor(world, handle, 3, 0.0, stiffness, 10.0, 1.0e6);
    rigid_body_add_torque(world, body, v(torque, 0.0, 0.0), Bool::TRUE);
    for _ in 0..6000 {
        world_step(world, 1.0 / 2000.0);
    }
    let mut q = Quat {
        i: 0.0,
        j: 0.0,
        k: 0.0,
        w: 1.0,
    };
    rigid_body_get_rotation_out(world, body, &mut q);
    let angle = 2.0 * q.i.atan2(q.w);
    let recovered = (torque / angle) * length / polar;
    println!(
        "  torsion engine angle={angle:.5} rad  closed form={:.5}  G_measured={recovered:.4e}",
        torque / stiffness
    );
    world_destroy(world);
}

fn material_lab() {
    let young = 200.0e9_f64;
    let yield_stress = 250.0e6_f64;
    let ultimate = 400.0e6_f64;
    println!(
        "  steel E={young:.3e} yield={yield_stress:.3e} strain_yield={:.6e} ultimate={ultimate:.3e}",
        mps_formula::material_mechanics::hookes_law_uniaxial(yield_stress, young)
            .expect("positive modulus")
    );
    let cast_iron_young = 170.0e9_f64;
    let cast_iron_tension = 150.0e6_f64;
    let cast_iron_compression = 600.0e6_f64;
    println!(
        "  cast iron E={cast_iron_young:.3e} tensile ultimate={cast_iron_tension:.3e} strain={:.6e} compressive={cast_iron_compression:.3e} strain={:.6e}",
        mps_formula::material_mechanics::hookes_law_uniaxial(cast_iron_tension, cast_iron_young)
            .expect("positive modulus"),
        mps_formula::material_mechanics::hookes_law_uniaxial(
            cast_iron_compression,
            cast_iron_young
        )
        .expect("positive modulus")
    );
    let diameter = 0.04_f64;
    let moment = 200.0_f64;
    let torque = 100.0_f64;
    let inertia = std::f64::consts::PI * diameter.powi(4) / 64.0;
    let polar = 2.0 * inertia;
    let sigma = moment * (diameter / 2.0) / inertia;
    let tau = torque * (diameter / 2.0) / polar;
    let (s1, s2, s3) =
        mps_formula::material_mechanics::principal_stresses(sigma, 0.0, 0.0, tau, 0.0, 0.0)
            .expect("finite stress");
    let vm = mps_formula::material_mechanics::von_mises_stress(sigma, 0.0, 0.0, tau, 0.0, 0.0)
        .expect("finite stress");
    println!(
        "  combined sigma={sigma:.3e} Pa tau={tau:.3e} Pa  principal=({s1:.3e}, {s2:.3e}, {s3:.3e})  von_mises={vm:.3e}"
    );
}

fn main() {
    println!("Trifilar pendulum");
    let (t1, i1) = trifilar(0.05);
    let (t2, i2) = trifilar(0.15);
    println!(
        "  T(d=0.05)={t1:.4} s I={i1:.6e}   T(d=0.15)={t2:.4} s I={i2:.6e}   dI={:.6e}  expected=1.000000e-2",
        i2 - i1
    );
    println!("Gyroscope precession scan");
    for spin in [200.0_f64, 800.0, 1600.0] {
        let steady = 0.5 * G * 0.2 / (0.0025 * spin);
        let (rate, tilt) = gyro_run(spin, steady);
        println!(
            "  spin={spin:.0} rad/s  Omega={rate:.4} rad/s  closed form={steady:.4}  tilt_max={tilt:.4} rad"
        );
    }
    let (tilt, frequency) = free_nutation();
    println!(
        "  free nutation max tilt={tilt:.4} rad  precession frequency={frequency:.1} rad/s (L/I_transverse={:.1})",
        0.500_625 / 0.00125
    );
    println!("Intermediate-axis theorem");
    for axis in 0..3 {
        intermediate(axis);
    }
    println!("Fluid laboratory");
    fluid_lab();
    println!("Advanced materials");
    material_lab();
    torsion_test();
}
