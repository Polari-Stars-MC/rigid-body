use dioxus::prelude::*;
use dioxus_i18n::t;

const EVR_MAIN_C: &str = r##"/* ⟦麦克斯韦轮/滚动能量、离心管、动量交换、猴与猎人。|Maxwell wheel/rolling energy, centrifugal tube, momentum exchange, monkey and hunter.⟧ */
#include <math.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1, CUBOID = 1, CYLINDER = 5, BALL = 0 };
#define PI 3.141592653589793
#define G 9.81

static struct Vec3 rotate_z(struct Vec3 value, double angle) {
    return (struct Vec3){ value.x * cos(angle) - value.y * sin(angle),
                          value.x * sin(angle) + value.y * cos(angle), value.z };
}

static void box_collider(struct WorldHandle *world, RigidBodyHandleRaw body,
                         struct Vec3 half, double density, double friction) {
    struct ColliderBuilderHandle *builder = collider_builder_create(CUBOID, half);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

static void cylinder_collider(struct WorldHandle *world, RigidBodyHandleRaw body,
                              double radius, double half_height, double density,
                              double friction, struct Vec3 rotation) {
    struct ColliderBuilderHandle *builder = collider_builder_create(CYLINDER,
            (struct Vec3){ half_height, radius, 0.0 });
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, 0.0);
    collider_builder_set_rotation(builder, rotation);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

static void ball_collider(struct WorldHandle *world, RigidBodyHandleRaw body,
                          double radius, double density) {
    struct ColliderBuilderHandle *builder = collider_builder_create(BALL,
            (struct Vec3){ radius, 0.0, 0.0 });
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

static void maxwell_rolling(void) {
    double angle = 20.0 * PI / 180.0;
    double half_thickness = 0.025, wheel_radius = 0.2;
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -G, 0.0 });
    struct RigidBodyBuilderHandle *ramp_builder = rigid_body_builder_create(FIXED);
    rigid_body_builder_set_rotation(ramp_builder, (struct Vec3){ 0.0, 0.0, -angle });
    RigidBodyHandleRaw ramp = world_insert_rigid_body(world, rigid_body_builder_build(ramp_builder));
    box_collider(world, ramp, (struct Vec3){ 3.0, half_thickness, 0.3 }, 0.0, 0.9);
    struct Vec3 start = rotate_z((struct Vec3){ 0.0, half_thickness + wheel_radius, 0.0 }, -angle);
    struct RigidBodyBuilderHandle *wheel_builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_translation(wheel_builder, start);
    rigid_body_builder_set_can_sleep(wheel_builder, Bool_FALSE);
    RigidBodyHandleRaw wheel = world_insert_rigid_body(world, rigid_body_builder_build(wheel_builder));
    double volume = PI * wheel_radius * wheel_radius * 2.0 * half_thickness;
    cylinder_collider(world, wheel, wheel_radius, half_thickness, 1.0 / volume, 0.9,
                      (struct Vec3){ PI / 2.0, 0.0, 0.0 });
    for (int step = 0; step < 2400; step++) world_step(world, 1.0 / 2000.0);
    struct Vec3 position, velocity, omega;
    rigid_body_get_translation_out(world, wheel, &position);
    rigid_body_get_linvel_out(world, wheel, &velocity);
    rigid_body_get_angvel_out(world, wheel, &omega);
    double mass = rigid_body_get_mass(world, wheel);
    double inertia = 0.5 * mass * wheel_radius * wheel_radius;
    double speed = sqrt(velocity.x * velocity.x + velocity.y * velocity.y);
    double kinetic = 0.5 * mass * speed * speed + 0.5 * inertia * omega.z * omega.z;
    double potential = mass * G * (start.y - position.y);
    printf("maxwell v=%.4f R*omega=%.4f KE=%.4f mgh=%.4f\n",
           speed, wheel_radius * fabs(omega.z), kinetic, potential);
    world_destroy(world);
}

static void centrifugal(void) {
    double radius = 0.3;
    double critical = sqrt(G / radius);
    printf("centrifugal critical=%.4f rad/s (%.3f rev/s)\n", critical, critical / (2.0 * PI));
    double omegas[4] = { 4.5, 5.5, 6.5, 7.5 };
    for (int i = 0; i < 4; i++) {
        double normal = radius * omegas[i] * omegas[i] - G;
        printf("omega=%.1f top N/m=%.3f %s\n", omegas[i], normal,
               normal >= 0.0 ? "held" : "leaves the tube");
    }
}

static RigidBodyHandleRaw make_cart(struct WorldHandle *world, RigidBodyHandleRaw pivot,
                                    double x, double density, double velocity) {
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_translation(builder, (struct Vec3){ x, 0.0, 0.0 });
    rigid_body_builder_set_linvel(builder, (struct Vec3){ velocity, 0.0, 0.0 });
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    box_collider(world, body, (struct Vec3){ 0.2, 0.2, 0.2 }, density, 0.0);
    struct JointBuilderHandle *joint = joint_builder_create(2, (struct Vec3){ 1.0, 0.0, 0.0 }, 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(joint, (struct Vec3){ 0.0, 0.0, 0.0 });
    world_insert_impulse_joint(world, pivot, body, joint, Bool_TRUE);
    return body;
}

static void momentum_exchange(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw pivot_a = world_insert_rigid_body(world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    struct RigidBodyBuilderHandle *pivot_b_builder = rigid_body_builder_create(FIXED);
    rigid_body_builder_set_translation(pivot_b_builder, (struct Vec3){ 2.0, 0.0, 0.0 });
    RigidBodyHandleRaw pivot_b = world_insert_rigid_body(world, rigid_body_builder_build(pivot_b_builder));
    RigidBodyHandleRaw cart_a = make_cart(world, pivot_a, 0.0, 50.0 / 0.064, -0.4);
    RigidBodyHandleRaw cart_b = make_cart(world, pivot_b, 2.0, 60.0 / 0.064, 0.0);
    struct RigidBodyBuilderHandle *load_builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_translation(load_builder, (struct Vec3){ 0.5, 0.0, 0.0 });
    rigid_body_builder_set_linvel(load_builder, (struct Vec3){ 4.0, 0.0, 0.0 });
    rigid_body_builder_set_gravity_scale(load_builder, 0.0);
    rigid_body_builder_set_can_sleep(load_builder, Bool_FALSE);
    RigidBodyHandleRaw load = world_insert_rigid_body(world, rigid_body_builder_build(load_builder));
    box_collider(world, load, (struct Vec3){ 0.08, 0.08, 0.08 }, 5.0 / 0.004096, 0.0);
    for (int step = 0; step < 1000; step++) world_step(world, 1.0 / 2000.0);
    struct Vec3 va, vb, vl;
    rigid_body_get_linvel_out(world, cart_a, &va);
    rigid_body_get_linvel_out(world, cart_b, &vb);
    rigid_body_get_linvel_out(world, load, &vl);
    double total = rigid_body_get_mass(world, cart_a) * va.x
                 + rigid_body_get_mass(world, cart_b) * vb.x
                 + rigid_body_get_mass(world, load) * vl.x;
    printf("momentum vA=%.3f vB=%.3f vLoad=%.3f total=%.4f\n", va.x, vb.x, vl.x, total);
    world_destroy(world);
}

static void monkey_hunter(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -G, 0.0 });
    struct RigidBodyBuilderHandle *projectile_builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_linvel(projectile_builder, (struct Vec3){ 4.0, 2.0, 0.0 });
    rigid_body_builder_set_can_sleep(projectile_builder, Bool_FALSE);
    RigidBodyHandleRaw projectile = world_insert_rigid_body(world,
            rigid_body_builder_build(projectile_builder));
    ball_collider(world, projectile, 0.05, 1910.0);
    struct RigidBodyBuilderHandle *target_builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_translation(target_builder, (struct Vec3){ 2.0, 1.0, 0.0 });
    rigid_body_builder_set_can_sleep(target_builder, Bool_FALSE);
    RigidBodyHandleRaw target = world_insert_rigid_body(world, rigid_body_builder_build(target_builder));
    ball_collider(world, target, 0.05, 1910.0);
    double drop_projectile = 0.0, drop_target = 0.0, contact = -1.0;
    for (int step = 1; step <= 1200; step++) {
        world_step(world, 1.0 / 2000.0);
        struct Vec3 p, t;
        rigid_body_get_translation_out(world, projectile, &p);
        rigid_body_get_translation_out(world, target, &t);
        if (step == 500) {
            drop_projectile = 0.5 - p.y;
            drop_target = 1.0 - t.y;
        }
        double dx = p.x - t.x, dy = p.y - t.y;
        if (contact < 0.0 && dx * dx + dy * dy <= 0.12 * 0.12) contact = step / 2000.0;
    }
    printf("monkey drop projectile=%.4f target=%.4f contact=%.4f s\n",
           drop_projectile, drop_target, contact);
    world_destroy(world);
}

int main(void) {
    maxwell_rolling();
    centrifugal();
    momentum_exchange();
    monkey_hunter();
    return 0;
}"##;

const EVR_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

public final class EverydayMechanics {
    static final int DYNAMIC = 0, FIXED = 1, CUBOID = 1, CYLINDER = 5, BALL = 0;

    static void boxCollider(long world, long body, double hx, double hy, double hz,
                            double density, double friction) {
        long builder = colliderBuilderCreate(CUBOID, hx, hy, hz);
        colliderBuilderSetDensity(builder, density);
        colliderBuilderSetFriction(builder, friction);
        colliderBuilderSetRestitution(builder, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(builder), body);
    }

    static void cylinderCollider(long world, long body, double radius, double halfHeight,
                                 double density, double friction, double qi, double qj,
                                 double qk, double qw) {
        long builder = colliderBuilderCreate(CYLINDER, halfHeight, radius, 0.0);
        colliderBuilderSetDensity(builder, density);
        colliderBuilderSetFriction(builder, friction);
        colliderBuilderSetRestitution(builder, 0.0);
        colliderBuilderSetRotation(builder, qi, qj, qk, qw);
        worldInsertColliderWithParent(world, colliderBuilderBuild(builder), body);
    }

    static void ballCollider(long world, long body, double radius, double density) {
        long builder = colliderBuilderCreate(BALL, radius, 0.0, 0.0);
        colliderBuilderSetDensity(builder, density);
        colliderBuilderSetFriction(builder, 0.0);
        colliderBuilderSetRestitution(builder, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(builder), body);
    }

    static void maxwellRolling() {
        double angle = Math.toRadians(20.0);
        double half = 0.025, radius = 0.2;
        long world = worldCreate(0.0, -9.81, 0.0);
        long rampBuilder = rigidBodyBuilderCreate(FIXED);
        rigidBodyBuilderSetRotation(rampBuilder, 0.0, 0.0, -angle);
        long ramp = worldInsertRigidBody(world, rigidBodyBuilderBuild(rampBuilder));
        boxCollider(world, ramp, 3.0, half, 0.3, 0.0, 0.9);
        double sy = (half + radius) * Math.cos(-angle);
        double sx = -(half + radius) * Math.sin(-angle);
        long wheelBuilder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(wheelBuilder, sx, sy, 0.0);
        rigidBodyBuilderSetCanSleep(wheelBuilder, 0);
        long wheel = worldInsertRigidBody(world, rigidBodyBuilderBuild(wheelBuilder));
        double volume = Math.PI * radius * radius * 2.0 * half;
        cylinderCollider(world, wheel, radius, half, 1.0 / volume, 0.9,
                Math.sqrt(0.5), 0.0, 0.0, Math.sqrt(0.5));
        for (int step = 0; step < 2400; step++) worldStep(world, 1.0 / 2000.0);
        double[] p = rigidBodyGetTranslation(world, wheel);
        double[] v = rigidBodyGetLinvel(world, wheel);
        double[] w = rigidBodyGetAngvel(world, wheel);
        double mass = rigidBodyGetMass(world, wheel);
        double inertia = 0.5 * mass * radius * radius;
        double speed = Math.sqrt(v[0] * v[0] + v[1] * v[1]);
        double kinetic = 0.5 * mass * speed * speed + 0.5 * inertia * w[2] * w[2];
        double potential = mass * 9.81 * (sy - p[1]);
        System.out.printf("maxwell v=%.4f R*omega=%.4f KE=%.4f mgh=%.4f%n",
                speed, radius * Math.abs(w[2]), kinetic, potential);
        worldDestroy(world);
    }

    static void centrifugal() {
        double radius = 0.3;
        double critical = Math.sqrt(9.81 / radius);
        System.out.printf("centrifugal critical=%.4f rad/s (%.3f rev/s)%n",
                critical, critical / (2.0 * Math.PI));
        double[] omegas = { 4.5, 5.5, 6.5, 7.5 };
        for (double omega : omegas) {
            double normal = radius * omega * omega - 9.81;
            System.out.printf("omega=%.1f top N/m=%.3f %s%n", omega, normal,
                    normal >= 0.0 ? "held" : "leaves the tube");
        }
    }

    static long makeCart(long world, long pivot, double x, double density, double velocity) {
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, x, 0.0, 0.0);
        rigidBodyBuilderSetLinvel(builder, velocity, 0.0, 0.0);
        rigidBodyBuilderSetGravityScale(builder, 0.0);
        rigidBodyBuilderSetCanSleep(builder, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        boxCollider(world, body, 0.2, 0.2, 0.2, density, 0.0);
        long joint = jointBuilderCreate(2, 1.0, 0.0, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor1(joint, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(joint, 0.0, 0.0, 0.0);
        worldInsertImpulseJoint(world, pivot, body, joint, 1);
        return body;
    }

    static void momentumExchange() {
        long world = worldCreate(0.0, 0.0, 0.0);
        long pivotA = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
        long pivotBBuilder = rigidBodyBuilderCreate(FIXED);
        rigidBodyBuilderSetTranslation(pivotBBuilder, 2.0, 0.0, 0.0);
        long pivotB = worldInsertRigidBody(world, rigidBodyBuilderBuild(pivotBBuilder));
        long cartA = makeCart(world, pivotA, 0.0, 50.0 / 0.064, -0.4);
        long cartB = makeCart(world, pivotB, 2.0, 60.0 / 0.064, 0.0);
        long loadBuilder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(loadBuilder, 0.5, 0.0, 0.0);
        rigidBodyBuilderSetLinvel(loadBuilder, 4.0, 0.0, 0.0);
        rigidBodyBuilderSetGravityScale(loadBuilder, 0.0);
        rigidBodyBuilderSetCanSleep(loadBuilder, 0);
        long load = worldInsertRigidBody(world, rigidBodyBuilderBuild(loadBuilder));
        boxCollider(world, load, 0.08, 0.08, 0.08, 5.0 / 0.004096, 0.0);
        for (int step = 0; step < 1000; step++) worldStep(world, 1.0 / 2000.0);
        double[] va = rigidBodyGetLinvel(world, cartA);
        double[] vb = rigidBodyGetLinvel(world, cartB);
        double[] vl = rigidBodyGetLinvel(world, load);
        double total = rigidBodyGetMass(world, cartA) * va[0]
                + rigidBodyGetMass(world, cartB) * vb[0]
                + rigidBodyGetMass(world, load) * vl[0];
        System.out.printf("momentum vA=%.3f vB=%.3f vLoad=%.3f total=%.4f%n",
                va[0], vb[0], vl[0], total);
        worldDestroy(world);
    }

    static void monkeyHunter() {
        long world = worldCreate(0.0, -9.81, 0.0);
        long projectileBuilder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetLinvel(projectileBuilder, 4.0, 2.0, 0.0);
        rigidBodyBuilderSetCanSleep(projectileBuilder, 0);
        long projectile = worldInsertRigidBody(world, rigidBodyBuilderBuild(projectileBuilder));
        ballCollider(world, projectile, 0.05, 1910.0);
        long targetBuilder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(targetBuilder, 2.0, 1.0, 0.0);
        rigidBodyBuilderSetCanSleep(targetBuilder, 0);
        long target = worldInsertRigidBody(world, rigidBodyBuilderBuild(targetBuilder));
        ballCollider(world, target, 0.05, 1910.0);
        double dropProjectile = 0.0, dropTarget = 0.0, contact = -1.0;
        for (int step = 1; step <= 1200; step++) {
            worldStep(world, 1.0 / 2000.0);
            double[] p = rigidBodyGetTranslation(world, projectile);
            double[] t = rigidBodyGetTranslation(world, target);
            if (step == 500) {
                dropProjectile = 0.5 - p[1];
                dropTarget = 1.0 - t[1];
            }
            double dx = p[0] - t[0], dy = p[1] - t[1];
            if (contact < 0.0 && dx * dx + dy * dy <= 0.12 * 0.12) contact = step / 2000.0;
        }
        System.out.printf("monkey drop projectile=%.4f target=%.4f contact=%.4f s%n",
                dropProjectile, dropTarget, contact);
        worldDestroy(world);
    }

    public static void main(String[] args) {
        maxwellRolling();
        centrifugal();
        momentumExchange();
        monkeyHunter();
    }
}"##;

const EVR_MAIN_RUST: &str = r##"// ⟦麦克斯韦轮/滚动能量、离心管、动量交换、猴与猎人。|Maxwell wheel/rolling energy, centrifugal tube, momentum exchange, monkey and hunter.⟧
use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution,
    collider_builder_set_rotation, world_insert_collider_with_parent,
};
use mps_core::rapier::ffi::{BodyStatus, Bool, Vec3};
use mps_core::rapier::joints::{
    joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
    world_insert_impulse_joint,
};
use mps_core::rapier::rigid_body::{
    rigid_body_builder_build, rigid_body_builder_create, rigid_body_builder_set_can_sleep,
    rigid_body_builder_set_gravity_scale, rigid_body_builder_set_linvel,
    rigid_body_builder_set_rotation, rigid_body_builder_set_translation,
    rigid_body_get_angvel_out, rigid_body_get_linvel_out, rigid_body_get_mass,
    rigid_body_get_translation_out, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const G: f64 = 9.81;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn rotate_z(value: Vec3, angle: f64) -> Vec3 {
    v(
        value.x * angle.cos() - value.y * angle.sin(),
        value.x * angle.sin() + value.y * angle.cos(),
        value.z,
    )
}

fn box_collider(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64, half: Vec3, density: f64, friction: f64) {
    let builder = collider_builder_create(1, half);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

fn cylinder_collider(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64, radius: f64, half_height: f64, density: f64, friction: f64, rotation: Vec3) {
    let builder = collider_builder_create(5, v(half_height, radius, 0.0));
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, 0.0);
    collider_builder_set_rotation(builder, rotation);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

fn ball_collider(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64, radius: f64, density: f64) {
    let builder = collider_builder_create(0, v(radius, 0.0, 0.0));
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

fn maxwell_rolling() {
    let angle = 20.0_f64.to_radians();
    let half_thickness = 0.025_f64;
    let wheel_radius = 0.2_f64;
    let world = world_create(v(0.0, -G, 0.0));
    let ramp_builder = rigid_body_builder_create(BodyStatus::Fixed as u32);
    rigid_body_builder_set_rotation(ramp_builder, v(0.0, 0.0, -angle));
    let ramp = world_insert_rigid_body(world, rigid_body_builder_build(ramp_builder));
    box_collider(world, ramp, v(3.0, half_thickness, 0.3), 0.0, 0.9);
    let start = rotate_z(v(0.0, half_thickness + wheel_radius, 0.0), -angle);
    let wheel_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(wheel_builder, start);
    rigid_body_builder_set_can_sleep(wheel_builder, Bool::FALSE);
    let wheel = world_insert_rigid_body(world, rigid_body_builder_build(wheel_builder));
    let volume = std::f64::consts::PI * wheel_radius * wheel_radius * 2.0 * half_thickness;
    cylinder_collider(world, wheel, wheel_radius, half_thickness, 1.0 / volume, 0.9, v(std::f64::consts::FRAC_PI_2, 0.0, 0.0));
    for _ in 0..2400 {
        world_step(world, 1.0 / 2000.0);
    }
    let mut position = Vec3::default();
    let mut velocity = Vec3::default();
    let mut omega = Vec3::default();
    rigid_body_get_translation_out(world, wheel, &mut position);
    rigid_body_get_linvel_out(world, wheel, &mut velocity);
    rigid_body_get_angvel_out(world, wheel, &mut omega);
    let mass = rigid_body_get_mass(world, wheel);
    let inertia = 0.5 * mass * wheel_radius * wheel_radius;
    let speed = (velocity.x * velocity.x + velocity.y * velocity.y).sqrt();
    let kinetic = 0.5 * mass * speed * speed + 0.5 * inertia * omega.z * omega.z;
    let potential = mass * G * (start.y - position.y);
    println!("maxwell v={speed:.4} R*omega={:.4} KE={kinetic:.4} mgh={potential:.4}", wheel_radius * omega.z.abs());
    world_destroy(world);
}

fn centrifugal() {
    let radius = 0.3_f64;
    let critical = (G / radius).sqrt();
    println!("centrifugal critical={critical:.4} rad/s ({:.3} rev/s)", critical / std::f64::consts::TAU);
    for omega in [4.5_f64, 5.5, 6.5, 7.5] {
        let normal = radius * omega * omega - G;
        println!("omega={omega:.1} top N/m={normal:.3} {}", if normal >= 0.0 { "held" } else { "leaves the tube" });
    }
}

fn make_cart(world: *mut mps_core::rapier::ffi::WorldHandle, pivot: u64, x: f64, density: f64, velocity: f64) -> u64 {
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(builder, v(x, 0.0, 0.0));
    rigid_body_builder_set_linvel(builder, v(velocity, 0.0, 0.0));
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    box_collider(world, body, v(0.2, 0.2, 0.2), density, 0.0);
    let joint = joint_builder_create(2, v(1.0, 0.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, pivot, body, joint, Bool::TRUE);
    body
}

fn momentum_exchange() {
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot_a = world_insert_rigid_body(world, rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)));
    let pivot_b_builder = rigid_body_builder_create(BodyStatus::Fixed as u32);
    rigid_body_builder_set_translation(pivot_b_builder, v(2.0, 0.0, 0.0));
    let pivot_b = world_insert_rigid_body(world, rigid_body_builder_build(pivot_b_builder));
    let cart_a = make_cart(world, pivot_a, 0.0, 50.0 / 0.064, -0.4);
    let cart_b = make_cart(world, pivot_b, 2.0, 60.0 / 0.064, 0.0);
    let load_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(load_builder, v(0.5, 0.0, 0.0));
    rigid_body_builder_set_linvel(load_builder, v(4.0, 0.0, 0.0));
    rigid_body_builder_set_gravity_scale(load_builder, 0.0);
    rigid_body_builder_set_can_sleep(load_builder, Bool::FALSE);
    let load = world_insert_rigid_body(world, rigid_body_builder_build(load_builder));
    box_collider(world, load, v(0.08, 0.08, 0.08), 5.0 / 0.004096, 0.0);
    for _ in 0..1000 {
        world_step(world, 1.0 / 2000.0);
    }
    let mut va = Vec3::default();
    let mut vb = Vec3::default();
    let mut vl = Vec3::default();
    rigid_body_get_linvel_out(world, cart_a, &mut va);
    rigid_body_get_linvel_out(world, cart_b, &mut vb);
    rigid_body_get_linvel_out(world, load, &mut vl);
    let total = rigid_body_get_mass(world, cart_a) * va.x
        + rigid_body_get_mass(world, cart_b) * vb.x
        + rigid_body_get_mass(world, load) * vl.x;
    println!("momentum vA={:.3} vB={:.3} vLoad={:.3} total={total:.4}", va.x, vb.x, vl.x);
    world_destroy(world);
}

fn monkey_hunter() {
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
    let (mut drop_projectile, mut drop_target, mut contact) = (0.0_f64, 0.0_f64, -1.0_f64);
    for step in 1..=1200 {
        world_step(world, 1.0 / 2000.0);
        let mut p = Vec3::default();
        let mut t = Vec3::default();
        rigid_body_get_translation_out(world, projectile, &mut p);
        rigid_body_get_translation_out(world, target, &mut t);
        if step == 500 {
            drop_projectile = 0.5 - p.y;
            drop_target = 1.0 - t.y;
        }
        let (dx, dy) = (p.x - t.x, p.y - t.y);
        if contact < 0.0 && dx * dx + dy * dy <= 0.12 * 0.12 {
            contact = step as f64 / 2000.0;
        }
    }
    println!("monkey drop projectile={drop_projectile:.4} target={drop_target:.4} contact={contact:.4} s");
    world_destroy(world);
}

fn main() {
    maxwell_rolling();
    centrifugal();
    momentum_exchange();
    monkey_hunter();
}"##;

/// Everyday mechanics chapter.
pub fn EverydayMechanicsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-everyday-mechanics", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("evr-tag") } }
                    h1 { class: "page-title", { t!("evr-title") } }
                    p { class: "page-desc", { t!("evr-desc") } }
                }
                div { class: "page-index", "T·72" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("evr-s1-title") } }
                p { class: "p-lead", { t!("evr-s1-p1") } }
                p { class: "p-muted", { t!("evr-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("evr-s2-title") } }
                p { class: "p-lead", { t!("evr-s2-p1") } }
                p { class: "p-muted", { t!("evr-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("evr-s3-title") } }
                p { class: "p-lead", { t!("evr-s3-p1") } }
                p { class: "p-muted", { t!("evr-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("evr-s4-title") } }
                p { class: "p-lead", { t!("evr-s4-p1") } }
                p { class: "p-muted", { t!("evr-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("evr-s5-title") } }
                p { class: "p-lead", { t!("evr-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(EVR_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(EVR_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(EVR_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("evr-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("evr-s6-title") } }
                p { class: "p-lead", { t!("evr-s6-p1") } }
            }
        }
    }
}
