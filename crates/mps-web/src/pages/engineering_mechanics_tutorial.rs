use dioxus::prelude::*;
use dioxus_i18n::t;

const ENG_MAIN_C: &str = r##"/* ⟦轴承摩擦、球磨机临界转速、阻尼比。|Bearing friction, ball-mill critical speed and damping ratio.⟧ */
#include <math.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1, CUBOID = 1, CYLINDER = 5 };
#define PI 3.141592653589793
#define TAU 6.283185307179586

struct Osc {
    struct WorldHandle *world;
    RigidBodyHandleRaw body;
};

static struct Osc oscillator(double k, double c, double x0) {
    struct Osc osc;
    osc.world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw pivot = world_insert_rigid_body(osc.world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_translation(builder, (struct Vec3){ x0, 0.0, 0.0 });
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

static void damping_ratio(void) {
    double k = TAU * TAU;
    double c = 2.0 * 0.1 * TAU;
    struct Osc osc = oscillator(k, c, 0.01);
    double peaks[16];
    int count = 0;
    peaks[count++] = 0.01;
    struct Vec3 velocity;
    rigid_body_get_linvel_out(osc.world, osc.body, &velocity);
    double previous = velocity.x;
    for (int step = 1; step <= 20000 && count < 16; step++) {
        world_step(osc.world, 1.0 / 2000.0);
        rigid_body_get_linvel_out(osc.world, osc.body, &velocity);
        if (previous > 0.0 && velocity.x <= 0.0) {
            struct Vec3 position;
            rigid_body_get_translation_out(osc.world, osc.body, &position);
            if (position.x > 0.0) peaks[count++] = position.x;
        }
        previous = velocity.x;
    }
    int n = count - 1 < 5 ? count - 1 : 5;
    double decrement = log(peaks[0] / peaks[n]) / n;
    double zeta = decrement / sqrt(4.0 * PI * PI + decrement * decrement);
    printf("damping peaks:");
    for (int i = 0; i < count && i <= n; i++) printf(" %.6f", peaks[i]);
    printf("  zeta=%.4f\n", zeta);
    world_destroy(osc.world);
}

static void bearing_friction(void) {
    double radius = 0.2;
    double density = 5.0 / (PI * radius * radius * 0.08);
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw pivot = world_insert_rigid_body(world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_angvel(builder, (struct Vec3){ 0.0, 20.0, 0.0 });
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    RigidBodyHandleRaw wheel = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    struct ColliderBuilderHandle *collider = collider_builder_create(CYLINDER, (struct Vec3){ 0.04, radius, 0.0 });
    collider_builder_set_density(collider, density);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), wheel);
    struct JointBuilderHandle *joint = joint_builder_create(1, (struct Vec3){ 0.0, 1.0, 0.0 }, 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(joint, (struct Vec3){ 0.0, 0.0, 0.0 });
    world_insert_impulse_joint(world, pivot, wheel, joint, Bool_TRUE);
    double inertia = 0.5 * rigid_body_get_mass(world, wheel) * radius * radius;
    double samples[11];
    samples[0] = 20.0;
    for (int step = 1; step <= 5000; step++) {
        struct Vec3 w;
        rigid_body_get_angvel_out(world, wheel, &w);
        double sign = w.y >= 0.0 ? 1.0 : -1.0;
        rigid_body_reset_torque(world, wheel, Bool_TRUE);
        rigid_body_add_torque(world, wheel, (struct Vec3){ 0.0, -(0.5 * sign + 0.02 * w.y), 0.0 }, Bool_TRUE);
        world_step(world, 1.0 / 2000.0);
        if (step % 500 == 0) {
            rigid_body_get_angvel_out(world, wheel, &w);
            samples[step / 500] = w.y;
        }
    }
    double sum_x = 0.0, sum_y = 0.0, sum_xx = 0.0, sum_xy = 0.0, n = 0.0;
    for (int i = 0; i < 10; i++) {
        double average = 0.5 * (samples[i] + samples[i + 1]);
        if (average < 1.0) continue;
        double torque = inertia * (samples[i] - samples[i + 1]) / 0.25;
        sum_x += average; sum_y += torque; sum_xx += average * average;
        sum_xy += average * torque; n += 1.0;
    }
    double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x);
    double intercept = (sum_y - slope * sum_x) / n;
    printf("bearing fit tau0=%.4f N m  b=%.4f N m s/rad\n", intercept, slope);
    world_destroy(world);
}

static void ball_mill(void) {
    double radius = 0.23;
    double critical = sqrt(9.81 / radius);
    printf("ball mill critical=%.4f rad/s (%.3f rev/s)\n", critical, critical / TAU);
    double omegas[4] = { 3.0, 4.5, 6.0, 6.5 };
    for (int i = 0; i < 4; i++) {
        double omega = omegas[i];
        double ratio = radius * omega * omega / 9.81;
        if (ratio >= 1.0) {
            printf("omega=%.1f held at top\n", omega);
        } else {
            double from_top = acos(ratio) * 180.0 / PI;
            printf("omega=%.1f detachment from top=%.2f deg from bottom=%.2f deg\n",
                   omega, from_top, 180.0 - from_top);
        }
    }
}

int main(void) {
    damping_ratio();
    bearing_friction();
    ball_mill();
    return 0;
}"##;

const ENG_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

public final class EngineeringMechanics {
    static final int DYNAMIC = 0, FIXED = 1, CUBOID = 1, CYLINDER = 5;

    static long[] oscillator(double k, double c, double x0) {
        long world = worldCreate(0.0, 0.0, 0.0);
        long pivot = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, x0, 0.0, 0.0);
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

    static void dampingRatio() {
        double k = 4.0 * Math.PI * Math.PI;
        double c = 2.0 * 0.1 * 2.0 * Math.PI;
        long[] osc = oscillator(k, c, 0.01);
        double[] peaks = new double[16];
        int count = 0;
        peaks[count++] = 0.01;
        double[] velocity = rigidBodyGetLinvel(osc[0], osc[1]);
        double previous = velocity[0];
        for (int step = 1; step <= 20000 && count < 16; step++) {
            worldStep(osc[0], 1.0 / 2000.0);
            velocity = rigidBodyGetLinvel(osc[0], osc[1]);
            if (previous > 0.0 && velocity[0] <= 0.0) {
                double[] position = rigidBodyGetTranslation(osc[0], osc[1]);
                if (position[0] > 0.0) peaks[count++] = position[0];
            }
            previous = velocity[0];
        }
        int n = Math.min(count - 1, 5);
        double decrement = Math.log(peaks[0] / peaks[n]) / n;
        double zeta = decrement / Math.sqrt(4.0 * Math.PI * Math.PI + decrement * decrement);
        System.out.printf("damping zeta=%.4f%n", zeta);
        worldDestroy(osc[0]);
    }

    static void bearingFriction() {
        double radius = 0.2;
        double density = 5.0 / (Math.PI * radius * radius * 0.08);
        long world = worldCreate(0.0, 0.0, 0.0);
        long pivot = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetAngvel(builder, 0.0, 20.0, 0.0);
        rigidBodyBuilderSetGravityScale(builder, 0.0);
        rigidBodyBuilderSetCanSleep(builder, 0);
        long wheel = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        long collider = colliderBuilderCreate(CYLINDER, 0.04, radius, 0.0);
        colliderBuilderSetDensity(collider, density);
        colliderBuilderSetFriction(collider, 0.0);
        colliderBuilderSetRestitution(collider, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(collider), wheel);
        long joint = jointBuilderCreate(1, 0.0, 1.0, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor1(joint, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(joint, 0.0, 0.0, 0.0);
        worldInsertImpulseJoint(world, pivot, wheel, joint, 1);
        double inertia = 0.5 * rigidBodyGetMass(world, wheel) * radius * radius;
        double[] samples = new double[11];
        samples[0] = 20.0;
        for (int step = 1; step <= 5000; step++) {
            double w = rigidBodyGetAngvel(world, wheel)[1];
            double sign = w >= 0.0 ? 1.0 : -1.0;
            rigidBodyResetTorque(world, wheel, 1);
            rigidBodyAddTorque(world, wheel, 0.0, -(0.5 * sign + 0.02 * w), 0.0, 1);
            worldStep(world, 1.0 / 2000.0);
            if (step % 500 == 0) samples[step / 500] = rigidBodyGetAngvel(world, wheel)[1];
        }
        double sumX = 0.0, sumY = 0.0, sumXX = 0.0, sumXY = 0.0, n = 0.0;
        for (int i = 0; i < 10; i++) {
            double average = 0.5 * (samples[i] + samples[i + 1]);
            if (average < 1.0) continue;
            double torque = inertia * (samples[i] - samples[i + 1]) / 0.25;
            sumX += average; sumY += torque; sumXX += average * average;
            sumXY += average * torque; n += 1.0;
        }
        double slope = (n * sumXY - sumX * sumY) / (n * sumXX - sumX * sumX);
        double intercept = (sumY - slope * sumX) / n;
        System.out.printf("bearing fit tau0=%.4f N m  b=%.4f N m s/rad%n", intercept, slope);
        worldDestroy(world);
    }

    static void ballMill() {
        double radius = 0.23;
        double critical = Math.sqrt(9.81 / radius);
        System.out.printf("ball mill critical=%.4f rad/s (%.3f rev/s)%n",
                critical, critical / (2.0 * Math.PI));
        double[] omegas = { 3.0, 4.5, 6.0, 6.5 };
        for (double omega : omegas) {
            double ratio = radius * omega * omega / 9.81;
            if (ratio >= 1.0) {
                System.out.printf("omega=%.1f held at top%n", omega);
            } else {
                double fromTop = Math.toDegrees(Math.acos(ratio));
                System.out.printf("omega=%.1f detachment from top=%.2f deg from bottom=%.2f deg%n",
                        omega, fromTop, 180.0 - fromTop);
            }
        }
    }

    public static void main(String[] args) {
        dampingRatio();
        bearingFriction();
        ballMill();
    }
}"##;

const ENG_MAIN_RUST: &str = r##"// ⟦轴承摩擦、球磨机临界转速、阻尼比。|Bearing friction, ball-mill critical speed and damping ratio.⟧
use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider_with_parent,
};
use mps_core::rapier::ffi::{BodyStatus, Bool, Vec3};
use mps_core::rapier::joints::{
    joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
    world_insert_impulse_joint, world_joint_set_motor,
};
use mps_core::rapier::rigid_body::{
    rigid_body_add_torque, rigid_body_builder_build, rigid_body_builder_create,
    rigid_body_builder_set_angvel, rigid_body_builder_set_can_sleep,
    rigid_body_builder_set_gravity_scale, rigid_body_builder_set_translation,
    rigid_body_get_angvel_out, rigid_body_get_linvel_out, rigid_body_get_mass,
    rigid_body_get_translation_out, rigid_body_reset_torque, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const G: f64 = 9.81;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn oscillator(k: f64, c: f64, x0: f64) -> (*mut mps_core::rapier::ffi::WorldHandle, u64) {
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

fn damping_ratio() {
    let k = std::f64::consts::TAU * std::f64::consts::TAU;
    let c = 2.0 * 0.1 * std::f64::consts::TAU;
    let (world, body) = oscillator(k, c, 0.01);
    let mut peaks = vec![0.01_f64];
    let mut previous = 0.0_f64;
    for _ in 0..20000 {
        world_step(world, 1.0 / 2000.0);
        let mut velocity = Vec3::default();
        rigid_body_get_linvel_out(world, body, &mut velocity);
        if previous > 0.0 && velocity.x <= 0.0 {
            let mut position = Vec3::default();
            rigid_body_get_translation_out(world, body, &mut position);
            if position.x > 0.0 {
                peaks.push(position.x);
            }
        }
        previous = velocity.x;
    }
    world_destroy(world);
    let n = (peaks.len() - 1).min(5) as f64;
    let decrement = (peaks[0] / peaks[n as usize]).ln() / n;
    let zeta = decrement / (4.0 * std::f64::consts::PI.powi(2) + decrement * decrement).sqrt();
    println!("damping zeta={zeta:.4}");
}

fn bearing_friction() {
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
    let collider = collider_builder_create(5, v(0.04, radius, 0.0));
    collider_builder_set_density(collider, density);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), wheel);
    let joint = joint_builder_create(1, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, pivot, wheel, joint, Bool::TRUE);
    let inertia = 0.5 * rigid_body_get_mass(world, wheel) * radius * radius;
    let mut samples = vec![20.0_f64];
    for step in 1..=5000 {
        let mut w = Vec3::default();
        rigid_body_get_angvel_out(world, wheel, &mut w);
        let sign = if w.y >= 0.0 { 1.0 } else { -1.0 };
        rigid_body_reset_torque(world, wheel, Bool::TRUE);
        rigid_body_add_torque(world, wheel, v(0.0, -(0.5 * sign + 0.02 * w.y), 0.0), Bool::TRUE);
        world_step(world, 1.0 / 2000.0);
        if step % 500 == 0 {
            rigid_body_get_angvel_out(world, wheel, &mut w);
            samples.push(w.y);
        }
    }
    let (mut sx, mut sy, mut sxx, mut sxy, mut n) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for pair in samples.windows(2) {
        let average = 0.5 * (pair[0] + pair[1]);
        if average < 1.0 {
            continue;
        }
        let torque = inertia * (pair[0] - pair[1]) / 0.25;
        sx += average;
        sy += torque;
        sxx += average * average;
        sxy += average * torque;
        n += 1.0;
    }
    let slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    let intercept = (sy - slope * sx) / n;
    println!("bearing fit tau0={intercept:.4} N m  b={slope:.4} N m s/rad");
    world_destroy(world);
}

fn ball_mill() {
    let radius = 0.23_f64;
    let critical = (G / radius).sqrt();
    println!(
        "ball mill critical={critical:.4} rad/s ({:.3} rev/s)",
        critical / std::f64::consts::TAU
    );
    for omega in [3.0_f64, 4.5, 6.0, 6.5] {
        let ratio = radius * omega * omega / G;
        if ratio >= 1.0 {
            println!("omega={omega:.1} held at top");
        } else {
            let from_top = ratio.acos().to_degrees();
            println!(
                "omega={omega:.1} detachment from top={from_top:.2} deg from bottom={:.2} deg",
                180.0 - from_top
            );
        }
    }
}

fn main() {
    damping_ratio();
    bearing_friction();
    ball_mill();
}"##;

/// Engineering mechanics chapter.
pub fn EngineeringMechanicsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-engineering-mechanics", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("eng-tag") } }
                    h1 { class: "page-title", { t!("eng-title") } }
                    p { class: "page-desc", { t!("eng-desc") } }
                }
                div { class: "page-index", "T·71" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("eng-s1-title") } }
                p { class: "p-lead", { t!("eng-s1-p1") } }
                p { class: "p-muted", { t!("eng-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("eng-s2-title") } }
                p { class: "p-lead", { t!("eng-s2-p1") } }
                p { class: "p-muted", { t!("eng-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("eng-s3-title") } }
                p { class: "p-lead", { t!("eng-s3-p1") } }
                p { class: "p-muted", { t!("eng-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("eng-s4-title") } }
                p { class: "p-lead", { t!("eng-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(ENG_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(ENG_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(ENG_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("eng-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("eng-s5-title") } }
                p { class: "p-lead", { t!("eng-s5-p1") } }
            }
        }
    }
}
