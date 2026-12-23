use dioxus::prelude::*;
use dioxus_i18n::t;

const VIB_MAIN_C: &str = r##"/* ⟦受迫振动、李萨如图形、凯特摆、弦/环驻波。|Forced vibration, Lissajous, Kater pendulum, string/ring standing waves.⟧ */
#include <math.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1, CUBOID = 1 };
#define PI 3.141592653589793

struct Osc {
    struct WorldHandle *world;
    RigidBodyHandleRaw body;
};

static struct Osc oscillator(double k, double c) {
    struct Osc osc;
    osc.world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw pivot = world_insert_rigid_body(osc.world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    osc.body = world_insert_rigid_body(osc.world, rigid_body_builder_build(builder));
    struct ColliderBuilderHandle *collider = collider_builder_create(CUBOID, (struct Vec3){ 0.05, 0.05, 0.05 });
    collider_builder_set_density(collider, 1000.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(osc.world, collider_builder_build(collider), osc.body);
    struct JointBuilderHandle *joint = joint_builder_create(2, (struct Vec3){ 1.0, 0.0, 0.0 }, 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(joint, (struct Vec3){ 0.0, 0.0, 0.0 });
    ImpulseJointHandleRaw handle = world_insert_impulse_joint(osc.world, pivot, osc.body, joint, Bool_TRUE);
    world_joint_set_motor(osc.world, handle, 0, 0.0, k, c, 1.0e6);
    return osc;
}

static void forced(double ratio) {
    double omega0 = 2.0 * PI;
    double k = omega0 * omega0;
    double c = 2.0 * 0.1 * omega0;
    double force = 0.1;
    double omega = ratio * omega0;
    struct Osc osc = oscillator(k, c);
    double dt = 1.0 / 2000.0;
    double measured = 0.0;
    for (int step = 0; step < 30000; step++) {
        double t = step * dt;
        struct Vec3 f = { force * sin(omega * t), 0.0, 0.0 };
        rigid_body_reset_force(osc.world, osc.body, Bool_TRUE);
        rigid_body_add_force(osc.world, osc.body, f, Bool_TRUE);
        world_step(osc.world, dt);
        struct Vec3 position;
        rigid_body_get_translation_out(osc.world, osc.body, &position);
        if (t >= 11.0 && fabs(position.x) > measured) measured = fabs(position.x);
    }
    double theory = force / sqrt(pow(k - omega * omega, 2.0) + pow(c * omega, 2.0));
    printf("f/f0=%.2f  A=%.6f m  theory=%.6f m\n", ratio, measured, theory);
    world_destroy(osc.world);
}

static double kater_period(double h) {
    double angle = 2.0 * PI / 180.0;
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    RigidBodyHandleRaw pivot = world_insert_rigid_body(world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_translation(builder, (struct Vec3){ h * sin(angle), -h * cos(angle), 0.0 });
    rigid_body_builder_set_rotation(builder, (struct Vec3){ 0.0, 0.0, angle });
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    RigidBodyHandleRaw bar = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    struct ColliderBuilderHandle *collider = collider_builder_create(CUBOID, (struct Vec3){ 0.01, 0.5, 0.01 });
    collider_builder_set_density(collider, 2500.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), bar);
    struct JointBuilderHandle *joint = joint_builder_create(1, (struct Vec3){ 0.0, 0.0, 1.0 }, 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(joint, (struct Vec3){ 0.0, h, 0.0 });
    world_insert_impulse_joint(world, pivot, bar, joint, Bool_TRUE);
    struct Quat q;
    rigid_body_get_rotation_out(world, bar, &q);
    double previous = 2.0 * atan2(q.k, q.w);
    double first = -1.0, period = -1.0;
    for (int step = 1; step <= 20000 && period < 0.0; step++) {
        world_step(world, 1.0 / 2000.0);
        rigid_body_get_rotation_out(world, bar, &q);
        double current = 2.0 * atan2(q.k, q.w);
        if ((previous > 0.0 && current <= 0.0) || (previous < 0.0 && current >= 0.0)) {
            double t = step / 2000.0;
            if (first < 0.0) first = t;
            else period = 2.0 * (t - first);
        }
        previous = current;
    }
    world_destroy(world);
    return period;
}

static void formulas(void) {
    double amplitude = 0.01;
    double fx = 2.0, fy = 2.0, phase = PI / 2.0;
    double closure = 0.0, radius_min = 1.0e9, radius_max = 0.0;
    for (int step = 0; step <= 2000; step++) {
        double t = step / 2000.0;
        double x = amplitude * cos(2.0 * PI * fx * t);
        double y = amplitude * cos(2.0 * PI * fy * t + phase);
        double radius = sqrt(x * x + y * y);
        if (radius < radius_min) radius_min = radius;
        if (radius > radius_max) radius_max = radius;
        if (step == 2000) {
            closure = sqrt((x - amplitude) * (x - amplitude) + (y - amplitude * cos(phase)) * (y - amplitude * cos(phase)));
        }
    }
    printf("lissajous 2:2 phase=90deg  closure=%.2e  radius=%.4f..%.4f\n", closure, radius_min, radius_max);
    double density = 0.1, tension = 4.0, length = 1.2, circumference = 1.0;
    double speed = sqrt(tension / density);
    printf("string v=%.4f m/s  f1=%.4f f2=%.4f f3=%.4f Hz\n", speed,
           speed / (2.0 * length), 2.0 * speed / (2.0 * length), 3.0 * speed / (2.0 * length));
    printf("ring   v=%.4f m/s  f2=%.4f f3=%.4f Hz\n", speed,
           2.0 * speed / circumference, 3.0 * speed / circumference);
}

int main(void) {
    printf("Forced vibration\n");
    forced(0.5);
    forced(1.0);
    forced(2.0);
    printf("Kater reversible pendulum\n");
    double h1 = 0.2, h2 = 0.4168333333333333;
    double t1 = kater_period(h1), t2 = kater_period(h2);
    double length = h1 + h2;
    printf("T1=%.4f s  T2=%.4f s  L=%.4f m  g=%.4f m/s^2\n", t1, t2, length,
           4.0 * PI * PI * length / (t1 * t1));
    printf("Formula checks\n");
    formulas();
    return 0;
}"##;

const VIB_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

public final class VibrationWave {
    static final int DYNAMIC = 0, FIXED = 1, CUBOID = 1;

    static long[] oscillator(double k, double c) {
        long world = worldCreate(0.0, 0.0, 0.0);
        long pivot = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetGravityScale(builder, 0.0);
        rigidBodyBuilderSetCanSleep(builder, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        long collider = colliderBuilderCreate(CUBOID, 0.05, 0.05, 0.05);
        colliderBuilderSetDensity(collider, 1000.0);
        colliderBuilderSetFriction(collider, 0.0);
        colliderBuilderSetRestitution(collider, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(collider), body);
        long joint = jointBuilderCreate(2, 1.0, 0.0, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor1(joint, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(joint, 0.0, 0.0, 0.0);
        long handle = worldInsertImpulseJoint(world, pivot, body, joint, 1);
        worldJointSetMotor(world, handle, 0, 0.0, k, c, 1.0e6);
        return new long[] { world, body };
    }

    static void forced(double ratio) {
        double omega0 = 2.0 * Math.PI;
        double k = omega0 * omega0;
        double c = 2.0 * 0.1 * omega0;
        double force = 0.1, omega = ratio * omega0;
        long[] osc = oscillator(k, c);
        double measured = 0.0;
        for (int step = 0; step < 30000; step++) {
            double t = step / 2000.0;
            rigidBodyResetForce(osc[0], osc[1], 1);
            rigidBodyAddForce(osc[0], osc[1], force * Math.sin(omega * t), 0.0, 0.0, 1);
            worldStep(osc[0], 1.0 / 2000.0);
            double[] p = rigidBodyGetTranslation(osc[0], osc[1]);
            if (t >= 11.0) measured = Math.max(measured, Math.abs(p[0]));
        }
        double theory = force / Math.sqrt(Math.pow(k - omega * omega, 2.0) + Math.pow(c * omega, 2.0));
        System.out.printf("f/f0=%.2f  A=%.6f m  theory=%.6f m%n", ratio, measured, theory);
        worldDestroy(osc[0]);
    }

    static double katerPeriod(double h) {
        double angle = Math.toRadians(2.0);
        long world = worldCreate(0.0, -9.81, 0.0);
        long pivot = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, h * Math.sin(angle), -h * Math.cos(angle), 0.0);
        rigidBodyBuilderSetRotation(builder, 0.0, 0.0, angle);
        rigidBodyBuilderSetCanSleep(builder, 0);
        long bar = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        long collider = colliderBuilderCreate(CUBOID, 0.01, 0.5, 0.01);
        colliderBuilderSetDensity(collider, 2500.0);
        colliderBuilderSetFriction(collider, 0.0);
        colliderBuilderSetRestitution(collider, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(collider), bar);
        long joint = jointBuilderCreate(1, 0.0, 0.0, 1.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor1(joint, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(joint, 0.0, h, 0.0);
        worldInsertImpulseJoint(world, pivot, bar, joint, 1);
        double[] q = rigidBodyGetRotation(world, bar);
        double previous = 2.0 * Math.atan2(q[2], q[3]);
        double first = -1.0, period = -1.0;
        for (int step = 1; step <= 20000 && period < 0.0; step++) {
            worldStep(world, 1.0 / 2000.0);
            q = rigidBodyGetRotation(world, bar);
            double current = 2.0 * Math.atan2(q[2], q[3]);
            if ((previous > 0.0 && current <= 0.0) || (previous < 0.0 && current >= 0.0)) {
                double t = step / 2000.0;
                if (first < 0.0) first = t;
                else period = 2.0 * (t - first);
            }
            previous = current;
        }
        worldDestroy(world);
        return period;
    }

    static void formulas() {
        double amplitude = 0.01;
        double fx = 2.0, fy = 2.0, phase = Math.PI / 2.0;
        double closure = 0.0, radiusMin = 1.0e9, radiusMax = 0.0;
        for (int step = 0; step <= 2000; step++) {
            double t = step / 2000.0;
            double x = amplitude * Math.cos(2.0 * Math.PI * fx * t);
            double y = amplitude * Math.cos(2.0 * Math.PI * fy * t + phase);
            double radius = Math.sqrt(x * x + y * y);
            radiusMin = Math.min(radiusMin, radius);
            radiusMax = Math.max(radiusMax, radius);
            if (step == 2000) {
                closure = Math.sqrt(Math.pow(x - amplitude, 2.0)
                        + Math.pow(y - amplitude * Math.cos(phase), 2.0));
            }
        }
        System.out.printf("lissajous 2:2 phase=90deg  closure=%.2e  radius=%.4f..%.4f%n",
                closure, radiusMin, radiusMax);
        double density = 0.1, tension = 4.0, length = 1.2, circumference = 1.0;
        double speed = Math.sqrt(tension / density);
        System.out.printf("string v=%.4f m/s  f1=%.4f f2=%.4f f3=%.4f Hz%n", speed,
                speed / (2.0 * length), 2.0 * speed / (2.0 * length),
                3.0 * speed / (2.0 * length));
        System.out.printf("ring   v=%.4f m/s  f2=%.4f f3=%.4f Hz%n", speed,
                2.0 * speed / circumference, 3.0 * speed / circumference);
    }

    public static void main(String[] args) {
        System.out.println("Forced vibration");
        forced(0.5);
        forced(1.0);
        forced(2.0);
        System.out.println("Kater reversible pendulum");
        double h1 = 0.2, h2 = 0.4168333333333333;
        double t1 = katerPeriod(h1), t2 = katerPeriod(h2);
        double length = h1 + h2;
        System.out.printf("T1=%.4f s  T2=%.4f s  L=%.4f m  g=%.4f m/s^2%n",
                t1, t2, length, 4.0 * Math.PI * Math.PI * length / (t1 * t1));
        System.out.println("Formula checks");
        formulas();
    }
}"##;

const VIB_MAIN_RUST: &str = r##"// ⟦受迫振动、李萨如图形、凯特摆、弦/环驻波。|Forced vibration, Lissajous, Kater pendulum, string/ring standing waves.⟧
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
    rigid_body_add_force, rigid_body_builder_build, rigid_body_builder_create,
    rigid_body_builder_set_can_sleep, rigid_body_builder_set_gravity_scale,
    rigid_body_builder_set_rotation, rigid_body_builder_set_translation,
    rigid_body_get_rotation_out, rigid_body_get_translation_out, rigid_body_reset_force,
    world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const G: f64 = 9.81;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn oscillator(k: f64, c: f64) -> (*mut mps_core::rapier::ffi::WorldHandle, u64) {
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let collider = collider_builder_create(1, v(0.05, 0.05, 0.05));
    collider_builder_set_density(collider, 1000.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), body);
    let joint = joint_builder_create(2, v(1.0, 0.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    let handle = world_insert_impulse_joint(world, pivot, body, joint, Bool::TRUE);
    world_joint_set_motor(world, handle, 0, 0.0, k, c, 1.0e6);
    (world, body)
}

fn forced(ratio: f64) {
    let omega0 = std::f64::consts::TAU;
    let k = omega0 * omega0;
    let c = 2.0 * 0.1 * omega0;
    let force = 0.1_f64;
    let omega = ratio * omega0;
    let (world, body) = oscillator(k, c);
    let dt = 1.0 / 2000.0;
    let mut measured = 0.0_f64;
    for step in 0..30000 {
        let t = step as f64 * dt;
        rigid_body_reset_force(world, body, Bool::TRUE);
        rigid_body_add_force(world, body, v(force * (omega * t).sin(), 0.0, 0.0), Bool::TRUE);
        world_step(world, dt);
        if t >= 11.0 {
            let mut p = Vec3::default();
            rigid_body_get_translation_out(world, body, &mut p);
            measured = measured.max(p.x.abs());
        }
    }
    let theory = force / ((k - omega * omega).powi(2) + (c * omega).powi(2)).sqrt();
    println!("f/f0={ratio:.2}  A={measured:.6} m  theory={theory:.6} m");
    world_destroy(world);
}

fn kater_period(h: f64) -> f64 {
    let angle = 2.0_f64.to_radians();
    let world = world_create(v(0.0, -G, 0.0));
    let pivot = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(builder, v(h * angle.sin(), -h * angle.cos(), 0.0));
    rigid_body_builder_set_rotation(builder, v(0.0, 0.0, angle));
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let bar = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let collider = collider_builder_create(1, v(0.01, 0.5, 0.01));
    collider_builder_set_density(collider, 2500.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), bar);
    let joint = joint_builder_create(1, v(0.0, 0.0, 1.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, h, 0.0));
    world_insert_impulse_joint(world, pivot, bar, joint, Bool::TRUE);
    let mut q = Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 };
    rigid_body_get_rotation_out(world, bar, &mut q);
    let mut previous = 2.0 * q.k.atan2(q.w);
    let mut first = -1.0;
    let mut period = -1.0;
    for step in 1..=20000 {
        world_step(world, 1.0 / 2000.0);
        rigid_body_get_rotation_out(world, bar, &mut q);
        let current = 2.0 * q.k.atan2(q.w);
        if (previous > 0.0 && current <= 0.0) || (previous < 0.0 && current >= 0.0) {
            let t = step as f64 / 2000.0;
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

fn formulas() {
    let amplitude = 0.01_f64;
    let (fx, fy, phase) = (2.0_f64, 2.0_f64, std::f64::consts::FRAC_PI_2);
    let mut closure = 0.0;
    let mut radius_min = f64::MAX;
    let mut radius_max = 0.0_f64;
    for step in 0..=2000 {
        let t = step as f64 / 2000.0;
        let x = amplitude * (std::f64::consts::TAU * fx * t).cos();
        let y = amplitude * (std::f64::consts::TAU * fy * t + phase).cos();
        let radius = (x * x + y * y).sqrt();
        radius_min = radius_min.min(radius);
        radius_max = radius_max.max(radius);
        if step == 2000 {
            closure = ((x - amplitude).powi(2) + (y - amplitude * phase.cos()).powi(2)).sqrt();
        }
    }
    println!("lissajous 2:2 phase=90deg  closure={closure:.2e}  radius={radius_min:.4}..{radius_max:.4}");
    let (density, tension, length, circumference) = (0.1_f64, 4.0_f64, 1.2_f64, 1.0_f64);
    let speed = (tension / density).sqrt();
    println!(
        "string v={speed:.4} m/s  f1={:.4} f2={:.4} f3={:.4} Hz",
        speed / (2.0 * length),
        2.0 * speed / (2.0 * length),
        3.0 * speed / (2.0 * length)
    );
    println!(
        "ring   v={speed:.4} m/s  f2={:.4} f3={:.4} Hz",
        2.0 * speed / circumference,
        3.0 * speed / circumference
    );
}

fn main() {
    println!("Forced vibration");
    forced(0.5);
    forced(1.0);
    forced(2.0);
    println!("Kater reversible pendulum");
    let (h1, h2) = (0.2_f64, 0.416_833_333_333_333_3_f64);
    let t1 = kater_period(h1);
    let t2 = kater_period(h2);
    let length = h1 + h2;
    println!(
        "T1={t1:.4} s  T2={t2:.4} s  L={length:.4} m  g={:.4} m/s^2",
        4.0 * std::f64::consts::PI.powi(2) * length / (t1 * t1)
    );
    println!("Formula checks");
    formulas();
}"##;

/// Vibration, waves and acoustics chapter.
pub fn VibrationWaveTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-vibration-wave", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("vib-tag") } }
                    h1 { class: "page-title", { t!("vib-title") } }
                    p { class: "page-desc", { t!("vib-desc") } }
                }
                div { class: "page-index", "T·70" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("vib-s1-title") } }
                p { class: "p-lead", { t!("vib-s1-p1") } }
                p { class: "p-muted", { t!("vib-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("vib-s2-title") } }
                p { class: "p-lead", { t!("vib-s2-p1") } }
                p { class: "p-muted", { t!("vib-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("vib-s3-title") } }
                p { class: "p-lead", { t!("vib-s3-p1") } }
                p { class: "p-muted", { t!("vib-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("vib-s4-title") } }
                p { class: "p-lead", { t!("vib-s4-p1") } }
                p { class: "p-muted", { t!("vib-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("vib-s5-title") } }
                p { class: "p-lead", { t!("vib-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(VIB_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(VIB_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(VIB_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("vib-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("vib-s6-title") } }
                p { class: "p-lead", { t!("vib-s6-p1") } }
            }
        }
    }
}
