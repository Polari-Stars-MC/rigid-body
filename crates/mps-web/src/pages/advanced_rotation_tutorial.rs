use dioxus::prelude::*;
use dioxus_i18n::t;

const AROT_MAIN_C: &str = r##"/* ⟦三线摆、陀螺进动与自由章动、中间轴定理。|Trifilar pendulum, gyroscope precession and free nutation, intermediate-axis theorem.⟧ */
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1, CUBOID = 1 };
#define PI 3.141592653589793

static double yaw(struct WorldHandle *world, RigidBodyHandleRaw body) {
    struct Quat q;
    rigid_body_get_rotation_out(world, body, &q);
    return 2.0 * atan2(q.j, q.w);
}

static double azimuth(struct WorldHandle *world, RigidBodyHandleRaw body) {
    struct Quat q;
    rigid_body_get_rotation_out(world, body, &q);
    double ax = 1.0 - 2.0 * (q.j * q.j + q.k * q.k);
    double az = 2.0 * (q.i * q.k - q.w * q.j);
    return atan2(-az, ax);
}

static double axis_dot(struct WorldHandle *world, RigidBodyHandleRaw body, int axis) {
    struct Quat q;
    rigid_body_get_rotation_out(world, body, &q);
    if (axis == 0) return 1.0 - 2.0 * (q.j * q.j + q.k * q.k);
    if (axis == 1) return 1.0 - 2.0 * (q.i * q.i + q.k * q.k);
    return 1.0 - 2.0 * (q.i * q.i + q.j * q.j);
}

static void box(struct WorldHandle *world, RigidBodyHandleRaw body, struct Vec3 half, double density) {
    struct ColliderBuilderHandle *builder = collider_builder_create(CUBOID, half);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

/* ⟦三线摆：0.4 x 0.02 x 0.4 m 圆盘，三根 1 m 线挂在半径 0.15 m 处；|Trifilar: a 0.4 x 0.02 x 0.4 m plate on three 1 m wires at radius 0.15 m;⟧ */
/* ⟦另加一个 0.5 kg 点质量，偏移 offset。由周期反推 I。|add a 0.5 kg point mass at offset; recover I from the period.⟧ */
static double trifilar(double offset) {
    double theta = 5.0 * PI / 180.0;
    double kappa = 2.1 * 9.81 * 0.15 * 0.15 / 1.0;
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw pivot = world_insert_rigid_body(world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_rotation(builder, (struct Vec3){ 0.0, theta, 0.0 });
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    rigid_body_builder_set_additional_mass_properties(builder,
            (struct Vec3){ offset, 0.0, 0.0 }, 0.5, (struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw plate = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    box(world, plate, (struct Vec3){ 0.2, 0.01, 0.2 }, 500.0);
    struct JointBuilderHandle *joint_builder =
            joint_builder_create(1, (struct Vec3){ 0.0, 1.0, 0.0 }, 0.0, 0.0);
    joint_builder_set_local_anchor1(joint_builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(joint_builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    ImpulseJointHandleRaw joint =
            world_insert_impulse_joint(world, pivot, plate, joint_builder, Bool_TRUE);
    world_joint_set_motor(world, joint, 3, 0.0, kappa, 0.0, 1.0);
    double dt = 1.0 / 2000.0;
    world_step(world, dt);
    double previous = yaw(world, plate), first = -1.0, period = -1.0;
    for (int step = 1; step <= 12000 && period < 0.0; step++) {
        world_step(world, dt);
        double current = yaw(world, plate);
        if ((previous > 0.0 && current <= 0.0) || (previous < 0.0 && current >= 0.0)) {
            double t = step * dt;
            if (first < 0.0) first = t;
            else period = 2.0 * (t - first);
        }
        previous = current;
    }
    double inertia = kappa * period * period / (4.0 * PI * PI);
    world_destroy(world);
    printf("trifilar offset=%.2f  T=%.4f s  I=%.6e\n", offset, period, inertia);
    return inertia;
}

/* ⟦陀螺进动扫描：稳态进动 mgd/(Ix w)，用自转轴方位角测量；|Gyroscope scan: steady precession mgd/(Ix w), measured from the spin-axis azimuth;⟧ */
/* ⟦每个自转都先跑一步，让无碰撞体刚体取得额外质量属性。|each spin first runs one step so the collider-less body picks up its additional mass properties.⟧ */
static void gyro(double spin) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    RigidBodyHandleRaw pivot = world_insert_rigid_body(world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    double mass = 0.5, arm = 0.2, ix = 0.0025;
    double steady = mass * 9.81 * arm / (ix * spin);
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_additional_mass_properties(builder,
            (struct Vec3){ arm, 0.0, 0.0 }, mass, (struct Vec3){ ix, 0.5 * ix, 0.5 * ix });
    rigid_body_builder_set_gravity_scale(builder, 1.0);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    RigidBodyHandleRaw gyro_body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    struct JointBuilderHandle *joint_builder =
            joint_builder_create(5, (struct Vec3){ 0.0, 1.0, 0.0 }, 0.0, 0.0);
    joint_builder_set_local_anchor1(joint_builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(joint_builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    world_insert_impulse_joint(world, pivot, gyro_body, joint_builder, Bool_TRUE);

    double dt = 1.0e-5;
    world_step(world, dt);
    rigid_body_set_angvel(world, gyro_body, (struct Vec3){ spin, steady, 0.0 }, Bool_TRUE);
    double at_half = 0.0, tilt_max = 0.0;
    for (int step = 1; step <= 150000; step++) {
        world_step(world, dt);
        struct Quat q;
        rigid_body_get_rotation_out(world, gyro_body, &q);
        double tilt = 2.0 * fabs(q.i * q.j + q.w * q.k);
        if (tilt > tilt_max) tilt_max = tilt;
        if (step == 50000) at_half = azimuth(world, gyro_body);
    }
    double delta = azimuth(world, gyro_body) - at_half;
    if (delta < -PI) delta += 2.0 * PI;
    if (delta > PI) delta -= 2.0 * PI;
    printf("gyro spin=%.0f  Omega=%.4f  closed=%.4f  tilt_max=%.4f\n",
           spin, delta, steady, tilt_max);
    world_destroy(world);
}

/* ⟦自由章动：无重力、无关节的对称陀螺；自转 200、横向 20 rad/s。|Free nutation: torque-free symmetric top; spin 200 and transverse 20 rad/s.⟧ */
static void free_nutation(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_additional_mass_properties(builder,
            (struct Vec3){ 0.0, 0.0, 0.0 }, 0.5, (struct Vec3){ 0.0025, 0.00125, 0.00125 });
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    double dt = 1.0e-5;
    world_step(world, dt);
    rigid_body_set_angvel(world, body, (struct Vec3){ 200.0, 20.0, 0.0 }, Bool_TRUE);
    double max_tilt = 0.0, previous_z = 0.0, first = -1.0, period = -1.0;
    for (int step = 1; step <= 20000; step++) {
        world_step(world, dt);
        struct Quat q;
        rigid_body_get_rotation_out(world, body, &q);
        double dot_x = 1.0 - 2.0 * (q.j * q.j + q.k * q.k);
        double tilt = acos(dot_x > 1.0 ? 1.0 : (dot_x < -1.0 ? -1.0 : dot_x));
        if (tilt > max_tilt) max_tilt = tilt;
        double z = 2.0 * (q.i * q.k - q.w * q.j);
        if ((previous_z > 0.0 && z <= 0.0) || (previous_z < 0.0 && z >= 0.0)) {
            double t = step * dt;
            if (first < 0.0) first = t;
            else if (period < 0.0) period = 2.0 * (t - first);
        }
        previous_z = z;
    }
    printf("free nutation max_tilt=%.4f rad  frequency=%.1f rad/s\n",
           max_tilt, 2.0 * PI / period);
    world_destroy(world);
}

/* ⟦抛书：0.3 x 0.2 x 0.1 m 长方体，主轴角速度 5 rad/s，另两轴扰动 1e-3。|Book toss: a 0.3 x 0.2 x 0.1 m box at 5 rad/s about one axis, 1e-3 perturbation on the other two.⟧ */
static void book(int axis) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    struct Vec3 spin = { 0.0, 0.0, 0.0 };
    if (axis == 0) { spin.x = 5.0; spin.y = 1.0e-3; spin.z = 1.0e-3; }
    if (axis == 1) { spin.x = 1.0e-3; spin.y = 5.0; spin.z = 1.0e-3; }
    if (axis == 2) { spin.x = 1.0e-3; spin.y = 1.0e-3; spin.z = 5.0; }
    rigid_body_builder_set_angvel(builder, spin);
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    box(world, body, (struct Vec3){ 0.15, 0.1, 0.05 }, 1000.0 / 6.0);
    double min_dot = 1.0;
    for (int step = 1; step <= 20000; step++) {
        world_step(world, 1.0 / 2000.0);
        double dot = axis_dot(world, body, axis);
        if (dot < min_dot) min_dot = dot;
    }
    printf("book axis=%d  final dot=%.4f  min dot=%.4f\n",
           axis, axis_dot(world, body, axis), min_dot);
    world_destroy(world);
}

int main(void) {
    double i1 = trifilar(0.05);
    double i2 = trifilar(0.15);
    printf("parallel-axis dI=%.6e  expected=1.000000e-2\n", i2 - i1);
    gyro(200.0);
    gyro(800.0);
    gyro(1600.0);
    free_nutation();
    book(0);
    book(1);
    book(2);
    return 0;
}"##;

const AROT_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

public final class AdvancedRotation {
    static final int DYNAMIC = 0, FIXED = 1, CUBOID = 1;
    static final double PI = Math.PI;

    static double yaw(long world, long body) {
        double[] q = rigidBodyGetRotation(world, body);
        return 2.0 * Math.atan2(q[1], q[3]);
    }

    static double azimuth(long world, long body) {
        double[] q = rigidBodyGetRotation(world, body);
        double ax = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
        double az = 2.0 * (q[0] * q[2] - q[3] * q[1]);
        return Math.atan2(-az, ax);
    }

    static double axisDot(long world, long body, int axis) {
        double[] q = rigidBodyGetRotation(world, body);
        if (axis == 0) return 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
        if (axis == 1) return 1.0 - 2.0 * (q[0] * q[0] + q[2] * q[2]);
        return 1.0 - 2.0 * (q[0] * q[0] + q[1] * q[1]);
    }

    static void box(long world, long body, double hx, double hy, double hz, double density) {
        long builder = colliderBuilderCreate(CUBOID, hx, hy, hz);
        colliderBuilderSetDensity(builder, density);
        colliderBuilderSetFriction(builder, 0.0);
        colliderBuilderSetRestitution(builder, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(builder), body);
    }

    static double trifilar(double offset) {
        double theta = Math.toRadians(5.0);
        double kappa = 2.1 * 9.81 * 0.15 * 0.15;
        long world = worldCreate(0.0, 0.0, 0.0);
        long pivot = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetRotation(builder, 0.0, theta, 0.0);
        rigidBodyBuilderSetGravityScale(builder, 0.0);
        rigidBodyBuilderSetCanSleep(builder, 0);
        rigidBodyBuilderSetAdditionalMassProperties(builder, offset, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0);
        long plate = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        box(world, plate, 0.2, 0.01, 0.2, 500.0);
        long jointBuilder = jointBuilderCreate(1, 0.0, 1.0, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor1(jointBuilder, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(jointBuilder, 0.0, 0.0, 0.0);
        long joint = worldInsertImpulseJoint(world, pivot, plate, jointBuilder, 1);
        worldJointSetMotor(world, joint, 3, 0.0, kappa, 0.0, 1.0);
        double dt = 1.0 / 2000.0;
        worldStep(world, dt);
        double previous = yaw(world, plate), first = -1.0, period = -1.0;
        for (int step = 1; step <= 12000 && period < 0.0; step++) {
            worldStep(world, dt);
            double current = yaw(world, plate);
            if ((previous > 0.0 && current <= 0.0) || (previous < 0.0 && current >= 0.0)) {
                double t = step * dt;
                if (first < 0.0) first = t;
                else period = 2.0 * (t - first);
            }
            previous = current;
        }
        double inertia = kappa * period * period / (4.0 * PI * PI);
        System.out.printf("trifilar offset=%.2f  T=%.4f s  I=%.6e%n", offset, period, inertia);
        worldDestroy(world);
        return inertia;
    }

    static void gyro(double spin) {
        long world = worldCreate(0.0, -9.81, 0.0);
        long pivot = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
        double mass = 0.5, arm = 0.2, ix = 0.0025;
        double steady = mass * 9.81 * arm / (ix * spin);
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetAdditionalMassProperties(builder, arm, 0.0, 0.0, mass,
                ix, 0.5 * ix, 0.5 * ix);
        rigidBodyBuilderSetGravityScale(builder, 1.0);
        rigidBodyBuilderSetCanSleep(builder, 0);
        long gyroBody = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        long jointBuilder = jointBuilderCreate(5, 0.0, 1.0, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor1(jointBuilder, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(jointBuilder, 0.0, 0.0, 0.0);
        worldInsertImpulseJoint(world, pivot, gyroBody, jointBuilder, 1);

        double dt = 1.0e-5;
        worldStep(world, dt);
        rigidBodySetAngvel(world, gyroBody, spin, steady, 0.0, 1);
        double atHalf = 0.0, tiltMax = 0.0;
        for (int step = 1; step <= 150000; step++) {
            worldStep(world, dt);
            double[] q = rigidBodyGetRotation(world, gyroBody);
            double tilt = 2.0 * Math.abs(q[0] * q[1] + q[3] * q[2]);
            if (tilt > tiltMax) tiltMax = tilt;
            if (step == 50000) atHalf = azimuth(world, gyroBody);
        }
        double delta = azimuth(world, gyroBody) - atHalf;
        if (delta < -PI) delta += 2.0 * PI;
        if (delta > PI) delta -= 2.0 * PI;
        System.out.printf("gyro spin=%.0f  Omega=%.4f  closed=%.4f  tilt_max=%.4f%n",
                spin, delta, steady, tiltMax);
        worldDestroy(world);
    }

    static void freeNutation() {
        long world = worldCreate(0.0, 0.0, 0.0);
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetAdditionalMassProperties(builder, 0.0, 0.0, 0.0, 0.5,
                0.0025, 0.00125, 0.00125);
        rigidBodyBuilderSetGravityScale(builder, 0.0);
        rigidBodyBuilderSetCanSleep(builder, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        double dt = 1.0e-5;
        worldStep(world, dt);
        rigidBodySetAngvel(world, body, 200.0, 20.0, 0.0, 1);
        double maxTilt = 0.0, previousZ = 0.0, first = -1.0, period = -1.0;
        for (int step = 1; step <= 20000; step++) {
            worldStep(world, dt);
            double[] q = rigidBodyGetRotation(world, body);
            double dotX = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
            double tilt = Math.acos(Math.max(-1.0, Math.min(1.0, dotX)));
            if (tilt > maxTilt) maxTilt = tilt;
            double z = 2.0 * (q[0] * q[2] - q[3] * q[1]);
            if ((previousZ > 0.0 && z <= 0.0) || (previousZ < 0.0 && z >= 0.0)) {
                double t = step * dt;
                if (first < 0.0) first = t;
                else if (period < 0.0) period = 2.0 * (t - first);
            }
            previousZ = z;
        }
        System.out.printf("free nutation max_tilt=%.4f rad  frequency=%.1f rad/s%n",
                maxTilt, 2.0 * PI / period);
        worldDestroy(world);
    }

    static void book(int axis) {
        long world = worldCreate(0.0, 0.0, 0.0);
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        double kick = 1.0e-3;
        double[] spin = { kick, kick, kick };
        spin[axis] = 5.0;
        rigidBodyBuilderSetAngvel(builder, spin[0], spin[1], spin[2]);
        rigidBodyBuilderSetGravityScale(builder, 0.0);
        rigidBodyBuilderSetCanSleep(builder, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        box(world, body, 0.15, 0.1, 0.05, 1000.0 / 6.0);
        double minDot = 1.0;
        for (int step = 1; step <= 20000; step++) {
            worldStep(world, 1.0 / 2000.0);
            double dot = axisDot(world, body, axis);
            if (dot < minDot) minDot = dot;
        }
        System.out.printf("book axis=%d  final dot=%.4f  min dot=%.4f%n",
                axis, axisDot(world, body, axis), minDot);
        worldDestroy(world);
    }

    public static void main(String[] args) {
        double i1 = trifilar(0.05);
        double i2 = trifilar(0.15);
        System.out.printf("parallel-axis dI=%.6e  expected=1.000000e-2%n", i2 - i1);
        gyro(200.0);
        gyro(800.0);
        gyro(1600.0);
        freeNutation();
        book(0);
        book(1);
        book(2);
    }
}"##;

const AROT_MAIN_RUST: &str = r##"// ⟦三线摆、陀螺进动/自由章动、中间轴定理。|Trifilar pendulum, gyroscope precession/free nutation, intermediate-axis theorem.⟧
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
    rigid_body_builder_build, rigid_body_builder_create,
    rigid_body_builder_set_additional_mass_properties, rigid_body_builder_set_angvel,
    rigid_body_builder_set_can_sleep, rigid_body_builder_set_gravity_scale,
    rigid_body_builder_set_rotation, rigid_body_get_rotation_out, rigid_body_set_angvel,
    world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const DYNAMIC: u32 = BodyStatus::Dynamic as u32;
const FIXED: u32 = BodyStatus::Fixed as u32;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn quat(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> Quat {
    let mut q = Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 };
    rigid_body_get_rotation_out(world, body, &mut q);
    q
}

fn yaw(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> f64 {
    let q = quat(world, body);
    2.0 * q.j.atan2(q.w)
}

fn azimuth(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> f64 {
    let q = quat(world, body);
    let ax = 1.0 - 2.0 * (q.j * q.j + q.k * q.k);
    let az = 2.0 * (q.i * q.k - q.w * q.j);
    (-az).atan2(ax)
}

fn axis_dot(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64, axis: usize) -> f64 {
    let q = quat(world, body);
    match axis {
        0 => 1.0 - 2.0 * (q.j * q.j + q.k * q.k),
        1 => 1.0 - 2.0 * (q.i * q.i + q.k * q.k),
        _ => 1.0 - 2.0 * (q.i * q.i + q.j * q.j),
    }
}

fn collider(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64, half: Vec3, density: f64) {
    let builder = collider_builder_create(1, half);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

fn trifilar(offset: f64) -> f64 {
    let theta = 5.0_f64.to_radians();
    let kappa = 2.1 * 9.81 * 0.15 * 0.15;
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot = world_insert_rigid_body(world, rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    let builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_rotation(builder, v(0.0, theta, 0.0));
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    rigid_body_builder_set_additional_mass_properties(builder, v(offset, 0.0, 0.0), 0.5, v(0.0, 0.0, 0.0));
    let plate = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    collider(world, plate, v(0.2, 0.01, 0.2), 500.0);
    let joint = joint_builder_create(1, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    let handle = world_insert_impulse_joint(world, pivot, plate, joint, Bool::TRUE);
    world_joint_set_motor(world, handle, 3, 0.0, kappa, 0.0, 1.0);
    let dt = 1.0 / 2000.0;
    world_step(world, dt);
    let mut previous = yaw(world, plate);
    let mut first = -1.0;
    let mut period = -1.0;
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
    println!("trifilar offset={offset:.2}  T={period:.4} s  I={inertia:.6e}");
    world_destroy(world);
    inertia
}

fn gyro(spin: f64) {
    let world = world_create(v(0.0, -9.81, 0.0));
    let pivot = world_insert_rigid_body(world, rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    let (mass, arm, ix) = (0.5_f64, 0.2_f64, 0.0025_f64);
    let steady = mass * 9.81 * arm / (ix * spin);
    let builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_additional_mass_properties(builder, v(arm, 0.0, 0.0), mass, v(ix, 0.5 * ix, 0.5 * ix));
    rigid_body_builder_set_gravity_scale(builder, 1.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let gyro_body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let joint = joint_builder_create(5, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, pivot, gyro_body, joint, Bool::TRUE);

    let dt = 1.0e-5_f64;
    world_step(world, dt);
    rigid_body_set_angvel(world, gyro_body, v(spin, steady, 0.0), Bool::TRUE);
    let mut at_half = 0.0;
    let mut tilt_max = 0.0;
    for step in 1..=150000 {
        world_step(world, dt);
        let q = quat(world, gyro_body);
        let tilt = 2.0 * (q.i * q.j + q.w * q.k).abs();
        if tilt > tilt_max {
            tilt_max = tilt;
        }
        if step == 50000 {
            at_half = azimuth(world, gyro_body);
        }
    }
    let mut delta = azimuth(world, gyro_body) - at_half;
    if delta < -std::f64::consts::PI {
        delta += std::f64::consts::TAU;
    } else if delta > std::f64::consts::PI {
        delta -= std::f64::consts::TAU;
    }
    println!("gyro spin={spin:.0}  Omega={delta:.4}  closed={steady:.4}  tilt_max={tilt_max:.4}");
    world_destroy(world);
}

fn free_nutation() {
    let world = world_create(v(0.0, 0.0, 0.0));
    let builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_additional_mass_properties(builder, v(0.0, 0.0, 0.0), 0.5, v(0.0025, 0.00125, 0.00125));
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let dt = 1.0e-5_f64;
    world_step(world, dt);
    rigid_body_set_angvel(world, body, v(200.0, 20.0, 0.0), Bool::TRUE);
    let mut max_tilt = 0.0;
    let mut previous_z = 0.0;
    let mut first = -1.0;
    let mut period = -1.0;
    for step in 1..=20000 {
        world_step(world, dt);
        let q = quat(world, body);
        let dot_x = 1.0 - 2.0 * (q.j * q.j + q.k * q.k);
        let tilt = dot_x.clamp(-1.0, 1.0).acos();
        if tilt > max_tilt {
            max_tilt = tilt;
        }
        let z = 2.0 * (q.i * q.k - q.w * q.j);
        if (previous_z > 0.0 && z <= 0.0) || (previous_z < 0.0 && z >= 0.0) {
            let t = step as f64 * dt;
            if first < 0.0 {
                first = t;
            } else if period < 0.0 {
                period = 2.0 * (t - first);
            }
        }
        previous_z = z;
    }
    println!(
        "free nutation max_tilt={max_tilt:.4} rad  frequency={:.1} rad/s",
        2.0 * std::f64::consts::PI / period
    );
    world_destroy(world);
}

fn book(axis: usize) {
    let world = world_create(v(0.0, 0.0, 0.0));
    let builder = rigid_body_builder_create(DYNAMIC);
    let kick = 1.0e-3;
    let mut spin = v(kick, kick, kick);
    match axis {
        0 => spin.x = 5.0,
        1 => spin.y = 5.0,
        _ => spin.z = 5.0,
    }
    rigid_body_builder_set_angvel(builder, spin);
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    collider(world, body, v(0.15, 0.1, 0.05), 1000.0 / 6.0);
    let mut min_dot = 1.0;
    for _ in 0..20000 {
        world_step(world, 1.0 / 2000.0);
        let dot = axis_dot(world, body, axis);
        if dot < min_dot {
            min_dot = dot;
        }
    }
    println!("book axis={axis}  final dot={:.4}  min dot={min_dot:.4}", axis_dot(world, body, axis));
    world_destroy(world);
}

fn main() {
    let i1 = trifilar(0.05);
    let i2 = trifilar(0.15);
    println!("parallel-axis dI={:.6e}  expected=1.000000e-2", i2 - i1);
    gyro(200.0);
    gyro(800.0);
    gyro(1600.0);
    free_nutation();
    book(0);
    book(1);
    book(2);
}"##;

/// Advanced rigid-body rotation chapter.
pub fn AdvancedRotationTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-advanced-rotation", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("arot-tag") } }
                    h1 { class: "page-title", { t!("arot-title") } }
                    p { class: "page-desc", { t!("arot-desc") } }
                }
                div { class: "page-index", "T·67" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("arot-s1-title") } }
                p { class: "p-lead", { t!("arot-s1-p1") } }
                p { class: "p-muted", { t!("arot-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("arot-s2-title") } }
                p { class: "p-lead", { t!("arot-s2-p1") } }
                p { class: "p-muted", { t!("arot-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("arot-s3-title") } }
                p { class: "p-lead", { t!("arot-s3-p1") } }
                p { class: "p-muted", { t!("arot-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("arot-s4-title") } }
                p { class: "p-lead", { t!("arot-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(AROT_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(AROT_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(AROT_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("arot-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("arot-s5-title") } }
                p { class: "p-lead", { t!("arot-s5-p1") } }
            }
        }
    }
}
