use dioxus::prelude::*;
use dioxus_i18n::t;

const OSC_MAIN_C: &str = r##"/* ⟦单摆、耦合摆与梅尔德弦的共振条件。|Simple pendulum, coupled pendula and the Melde resonance condition.⟧ */
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1 };

static RigidBodyHandleRaw body(struct WorldHandle *world, uint32_t status, struct Vec3 at,
        double gravity_scale, int lock_rotations) {
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(status);
    rigid_body_builder_set_translation(builder, at);
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    if (lock_rotations)
        rigid_body_builder_set_enabled_rotations(builder, Bool_FALSE, Bool_FALSE, Bool_FALSE);
    return world_insert_rigid_body(world, rigid_body_builder_build(builder));
}

static void sphere(struct WorldHandle *world, RigidBodyHandleRaw body, double radius, double density) {
    struct ColliderBuilderHandle *builder =
            collider_builder_create(0, (struct Vec3){ radius, 0.0, 0.0 });
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

static ImpulseJointHandleRaw tie(struct WorldHandle *world, RigidBodyHandleRaw a,
        RigidBodyHandleRaw b, uint32_t type, double primary, double stiffness, double damping) {
    struct JointBuilderHandle *builder =
            joint_builder_create(type, (struct Vec3){ primary, 0.0, 0.0 }, stiffness, damping);
    joint_builder_set_local_anchor1(builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    return world_insert_impulse_joint(world, a, b, builder, Bool_TRUE);
}

int main(void) {
    double pi = 3.141592653589793;
    /* ⟦单摆：1 m 绳关节、1 kg 球、5° 释放；两次 x 过零相差半个周期。|Simple pendulum: 1 m rope joint, 1 kg bob, 5 degree release; two x crossings are half a period apart.⟧ */
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    RigidBodyHandleRaw pivot = body(world, FIXED, (struct Vec3){ 0.0, 3.0, 0.0 }, 1.0, 0);
    double length = 1.0, angle = 5.0 * pi / 180.0;
    RigidBodyHandleRaw bob = body(world, DYNAMIC,
            (struct Vec3){ length * sin(angle), 3.0 - length * cos(angle), 0.0 }, 1.0, 0);
    sphere(world, bob, 0.05, 1910.0);
    tie(world, pivot, bob, 3, length, 0.0, 0.0);

    double previous = length * sin(angle), first_crossing = -1.0, period = -1.0;
    for (int step = 1; step <= 6000 && period < 0.0; step++) {
        world_step(world, 1.0 / 1000.0);
        struct Vec3 p;
        rigid_body_get_translation_out(world, bob, &p);
        if ((previous > 0.0 && p.x <= 0.0) || (previous < 0.0 && p.x >= 0.0)) {
            double t = step / 1000.0;
            if (first_crossing < 0.0) first_crossing = t;
            else period = 2.0 * (t - first_crossing);
        }
        previous = p.x;
    }
    printf("pendulum T=%.4f s (closed form %.4f s)\n", period,
           2.0 * pi * sqrt(length / 9.81));
    world_destroy(world);

    /* ⟦耦合摆：两根 1 m 摆由 1 N/m 弹簧连接，静止距离 0.5 m。|Coupled pendula: two 1 m pendula joined by a 1 N/m spring at a 0.5 m rest length.⟧ */
    world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    RigidBodyHandleRaw left_pivot = body(world, FIXED, (struct Vec3){ -0.25, 3.0, 0.0 }, 1.0, 0);
    RigidBodyHandleRaw right_pivot = body(world, FIXED, (struct Vec3){ 0.25, 3.0, 0.0 }, 1.0, 0);
    RigidBodyHandleRaw left = body(world, DYNAMIC,
            (struct Vec3){ -0.25 + length * sin(angle), 3.0 - length * cos(angle), 0.0 }, 1.0, 1);
    RigidBodyHandleRaw right = body(world, DYNAMIC,
            (struct Vec3){ 0.25, 3.0 - length, 0.0 }, 1.0, 1);
    sphere(world, left, 0.05, 1910.0);
    sphere(world, right, 0.05, 1910.0);
    tie(world, left_pivot, left, 3, length, 0.0, 0.0);
    tie(world, right_pivot, right, 3, length, 0.0, 0.0);
    tie(world, left, right, 4, 0.5, 1.0, 0.0);

    for (int step = 1; step <= 6000; step++) {
        world_step(world, 1.0 / 500.0);
        double t = step / 500.0;
        if (fabs(t - 2.5) < 0.001 || fabs(t - 5.0) < 0.001 || fabs(t - 7.5) < 0.001 ||
            fabs(t - 10.0) < 0.001 || fabs(t - 12.0) < 0.001) {
            struct Vec3 a, b;
            rigid_body_get_translation_out(world, left, &a);
            rigid_body_get_translation_out(world, right, &b);
            printf("coupled t=%.1f s  x1=%+.4f m  x2=%+.4f m\n", t,
                   a.x + 0.25, b.x - 0.25);
        }
    }
    world_destroy(world);

    /* ⟦梅尔德：v = sqrt(T/mu)，f_n = n v/(2L)。|Melde: v = sqrt(T/mu), f_n = n v/(2L).⟧ */
    double tension = 10.0, mu = 0.02, span = 1.2;
    double speed = sqrt(tension / mu);
    printf("melde v=%.2f m/s  f1=%.3f Hz  lambda1=%.2f m\n",
           speed, speed / (2.0 * span), 2.0 * span);
    return 0;
}"##;

const OSC_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

public final class Oscillation {
    static final int DYNAMIC = 0, FIXED = 1;

    static long body(long world, int status, double x, double y, double z,
                     double gravityScale, int lockRotations) {
        long builder = rigidBodyBuilderCreate(status);
        rigidBodyBuilderSetTranslation(builder, x, y, z);
        rigidBodyBuilderSetGravityScale(builder, gravityScale);
        rigidBodyBuilderSetCanSleep(builder, 0);
        if (lockRotations != 0) rigidBodyBuilderSetEnabledRotations(builder, 0, 0, 0);
        return worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    }

    static void sphere(long world, long body, double radius, double density) {
        long builder = colliderBuilderCreate(0, radius, 0.0, 0.0);
        colliderBuilderSetDensity(builder, density);
        colliderBuilderSetFriction(builder, 0.0);
        colliderBuilderSetRestitution(builder, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(builder), body);
    }

    static long tie(long world, long a, long b, int type, double primary,
                    double stiffness, double damping) {
        long builder = jointBuilderCreate(type, primary, 0.0, 0.0, stiffness, damping);
        jointBuilderSetLocalAnchor1(builder, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(builder, 0.0, 0.0, 0.0);
        return worldInsertImpulseJoint(world, a, b, builder, 1);
    }

    public static void main(String[] args) {
        double pi = Math.PI;
        // ⟦单摆：绳关节长度 1 m，取连续两次 x 过零。|Simple pendulum: a 1 m rope joint; take two consecutive x crossings.⟧
        long world = worldCreate(0.0, -9.81, 0.0);
        long pivot = body(world, FIXED, 0.0, 3.0, 0.0, 1.0, 0);
        double length = 1.0, angle = Math.toRadians(5.0);
        long bob = body(world, DYNAMIC, length * Math.sin(angle), 3.0 - length * Math.cos(angle), 0.0, 1.0, 0);
        sphere(world, bob, 0.05, 1910.0);
        tie(world, pivot, bob, 3, length, 0.0, 0.0);
        double previous = length * Math.sin(angle), firstCrossing = -1.0, period = -1.0;
        for (int step = 1; step <= 6000 && period < 0.0; step++) {
            worldStep(world, 1.0 / 1000.0);
            double[] p = rigidBodyGetTranslation(world, bob);
            if ((previous > 0.0 && p[0] <= 0.0) || (previous < 0.0 && p[0] >= 0.0)) {
                double t = step / 1000.0;
                if (firstCrossing < 0.0) firstCrossing = t;
                else period = 2.0 * (t - firstCrossing);
            }
            previous = p[0];
        }
        System.out.printf("pendulum T=%.4f s (closed form %.4f s)%n", period,
                2.0 * pi * Math.sqrt(length / 9.81));
        worldDestroy(world);

        // ⟦耦合摆：弹簧静止长度 0.5 m，刚度 1 N/m。|Coupled pendula: spring rest length 0.5 m, stiffness 1 N/m.⟧
        world = worldCreate(0.0, -9.81, 0.0);
        long leftPivot = body(world, FIXED, -0.25, 3.0, 0.0, 1.0, 0);
        long rightPivot = body(world, FIXED, 0.25, 3.0, 0.0, 1.0, 0);
        long left = body(world, DYNAMIC, -0.25 + length * Math.sin(angle), 3.0 - length * Math.cos(angle), 0.0, 1.0, 1);
        long right = body(world, DYNAMIC, 0.25, 3.0 - length, 0.0, 1.0, 1);
        sphere(world, left, 0.05, 1910.0);
        sphere(world, right, 0.05, 1910.0);
        tie(world, leftPivot, left, 3, length, 0.0, 0.0);
        tie(world, rightPivot, right, 3, length, 0.0, 0.0);
        tie(world, left, right, 4, 0.5, 1.0, 0.0);
        for (int step = 1; step <= 6000; step++) {
            worldStep(world, 1.0 / 500.0);
            double t = step / 500.0;
            if (Math.abs(t - 2.5) < 0.001 || Math.abs(t - 5.0) < 0.001 || Math.abs(t - 7.5) < 0.001
                    || Math.abs(t - 10.0) < 0.001 || Math.abs(t - 12.0) < 0.001) {
                double[] a = rigidBodyGetTranslation(world, left);
                double[] b = rigidBodyGetTranslation(world, right);
                System.out.printf("coupled t=%.1f s  x1=%+.4f m  x2=%+.4f m%n", t, a[0] + 0.25, b[0] - 0.25);
            }
        }
        worldDestroy(world);

        // ⟦梅尔德弦的共振条件。|Melde resonance condition.⟧
        double tension = 10.0, mu = 0.02, span = 1.2;
        double speed = Math.sqrt(tension / mu);
        System.out.printf("melde v=%.2f m/s  f1=%.3f Hz  lambda1=%.2f m%n",
                speed, speed / (2.0 * span), 2.0 * span);
    }
}"##;

const OSC_MAIN_RUST: &str = r##"// ⟦单摆、耦合摆与梅尔德弦的共振条件。|Simple pendulum, coupled pendula and the Melde resonance condition.⟧
use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider_with_parent,
};
use mps_core::rapier::ffi::{BodyStatus, Bool, Vec3};
use mps_core::rapier::joints::{
    joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
    world_insert_impulse_joint,
};
use mps_core::rapier::rigid_body::{
    rigid_body_builder_build, rigid_body_builder_create, rigid_body_builder_set_can_sleep,
    rigid_body_builder_set_enabled_rotations, rigid_body_builder_set_gravity_scale,
    rigid_body_builder_set_translation, rigid_body_get_translation_out, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const DYNAMIC: u32 = BodyStatus::Dynamic as u32;
const FIXED: u32 = BodyStatus::Fixed as u32;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn body(world: *mut mps_core::rapier::ffi::WorldHandle, status: u32, at: Vec3,
        gravity_scale: f64, lock_rotations: bool) -> u64 {
    let builder = rigid_body_builder_create(status);
    rigid_body_builder_set_translation(builder, at);
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    if lock_rotations {
        rigid_body_builder_set_enabled_rotations(builder, Bool::FALSE, Bool::FALSE, Bool::FALSE);
    }
    world_insert_rigid_body(world, rigid_body_builder_build(builder))
}

fn sphere(world: *mut mps_core::rapier::ffi::WorldHandle, parent: u64, radius: f64, density: f64) {
    let builder = collider_builder_create(0, v(radius, 0.0, 0.0));
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, 0.0);
    collider_builder_set_restitution(builder, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(builder), parent);
}

fn tie(world: *mut mps_core::rapier::ffi::WorldHandle, a: u64, b: u64, kind: u32,
       primary: f64, stiffness: f64, damping: f64) -> u64 {
    let builder = joint_builder_create(kind, v(primary, 0.0, 0.0), stiffness, damping);
    joint_builder_set_local_anchor1(builder, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(builder, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, a, b, builder, Bool::TRUE)
}

fn main() {
    // ⟦单摆：绳关节长 1 m，5° 释放。|Simple pendulum: a 1 m rope joint, released at 5 degrees.⟧
    let world = world_create(v(0.0, -9.81, 0.0));
    let pivot = body(world, FIXED, v(0.0, 3.0, 0.0), 1.0, false);
    let length = 1.0_f64;
    let angle = 5.0_f64.to_radians();
    let bob = body(
        world,
        DYNAMIC,
        v(length * angle.sin(), 3.0 - length * angle.cos(), 0.0),
        1.0,
        false,
    );
    sphere(world, bob, 0.05, 1910.0);
    tie(world, pivot, bob, 3, length, 0.0, 0.0);
    let mut previous = length * angle.sin();
    let mut first_crossing = -1.0_f64;
    let mut period = -1.0_f64;
    for step in 1..=6000 {
        world_step(world, 1.0 / 1000.0);
        let mut p = Vec3::default();
        rigid_body_get_translation_out(world, bob, &mut p);
        if (previous > 0.0 && p.x <= 0.0) || (previous < 0.0 && p.x >= 0.0) {
            let t = step as f64 / 1000.0;
            if first_crossing < 0.0 {
                first_crossing = t;
            } else {
                period = 2.0 * (t - first_crossing);
                break;
            }
        }
        previous = p.x;
    }
    println!(
        "pendulum T={period:.4} s (closed form {:.4} s)",
        2.0 * std::f64::consts::PI * (length / 9.81).sqrt()
    );
    world_destroy(world);

    // ⟦耦合摆：弹簧静止 0.5 m、刚度 1 N/m；两块摆都锁住转动。|Coupled pendula: spring rest length 0.5 m and stiffness 1 N/m; both bobs lock rotation.⟧
    let world = world_create(v(0.0, -9.81, 0.0));
    let left_pivot = body(world, FIXED, v(-0.25, 3.0, 0.0), 1.0, false);
    let right_pivot = body(world, FIXED, v(0.25, 3.0, 0.0), 1.0, false);
    let left = body(
        world,
        DYNAMIC,
        v(-0.25 + length * angle.sin(), 3.0 - length * angle.cos(), 0.0),
        1.0,
        true,
    );
    let right = body(world, DYNAMIC, v(0.25, 3.0 - length, 0.0), 1.0, true);
    sphere(world, left, 0.05, 1910.0);
    sphere(world, right, 0.05, 1910.0);
    tie(world, left_pivot, left, 3, length, 0.0, 0.0);
    tie(world, right_pivot, right, 3, length, 0.0, 0.0);
    tie(world, left, right, 4, 0.5, 1.0, 0.0);
    for step in 1..=6000 {
        world_step(world, 1.0 / 500.0);
        let t = step as f64 / 500.0;
        if (t - 2.5).abs() < 0.001
            || (t - 5.0).abs() < 0.001
            || (t - 7.5).abs() < 0.001
            || (t - 10.0).abs() < 0.001
            || (t - 12.0).abs() < 0.001
        {
            let mut a = Vec3::default();
            let mut b = Vec3::default();
            rigid_body_get_translation_out(world, left, &mut a);
            rigid_body_get_translation_out(world, right, &mut b);
            println!("coupled t={t:.1} s  x1={:+.4} m  x2={:+.4} m", a.x + 0.25, b.x - 0.25);
        }
    }
    world_destroy(world);

    // ⟦梅尔德：v = sqrt(T/mu)，f_n = n v/(2L)。|Melde: v = sqrt(T/mu), f_n = n v/(2L).⟧
    let (tension, mu, span) = (10.0_f64, 0.02_f64, 1.2_f64);
    let speed = (tension / mu).sqrt();
    println!(
        "melde v={speed:.2} m/s  f1={:.3} Hz  lambda1={:.2} m",
        speed / (2.0 * span),
        2.0 * span
    );
}"##;

const OSC_ROPE_C: &str = r##"/* ⟦梅尔德的弦：用 soft_rope_create 建 48 段 XPBD 粒子链，|Melde's string: soft_rope_create builds a 48-segment XPBD particle chain,⟧ */
   ⟦固定起点，终点留给驱动；引脚模式 1 = Start。|pin the start and leave the end for the driver; pin mode 1 = Start.⟧ */
struct RopeDesc rope = {
    .segments = 48,
    .start = { 0.0, 0.0, 0.0 },
    .end = { 1.2, 0.0, 0.0 },
    .particle_mass = 0.01,
    .stretch_compliance = 1.0e-4,
    .slack = 0.0,
    .iterations = 20,
    .unilateral = Bool_TRUE,
    .pin_mode = 1,
};
uint32_t string = soft_rope_create(world, rope);
/* ⟦应变读回比张力更直接：strain = (当前长度 - 静止长度) / 静止长度。|The strain read-back is more direct than tension: (current - rest) / rest.⟧ */
uint32_t count = soft_body_read_stress(world, string, NULL, 0);
/* ⟦驱动末端粒子，再在稳定后比较驻波波长与 2L/n。|Drive the end particle, then compare the standing-wave wavelength with 2L/n.⟧ */"##;

/// Oscillation and waves chapter.
pub fn OscillationTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-oscillation", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("osc-tag") } }
                    h1 { class: "page-title", { t!("osc-title") } }
                    p { class: "page-desc", { t!("osc-desc") } }
                }
                div { class: "page-index", "T·62" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("osc-s1-title") } }
                p { class: "p-lead", { t!("osc-s1-p1") } }
                p { class: "p-muted", { t!("osc-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("osc-s2-title") } }
                p { class: "p-lead", { t!("osc-s2-p1") } }
                p { class: "p-muted", { t!("osc-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("osc-s3-title") } }
                p { class: "p-lead", { t!("osc-s3-p1") } }
                pre { "data-lang": "c", code { { crate::code_loc::loc(OSC_ROPE_C) } } }
                p { class: "p-muted", { t!("osc-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("osc-s4-title") } }
                p { class: "p-lead", { t!("osc-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(OSC_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(OSC_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(OSC_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("osc-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("osc-s5-title") } }
                p { class: "p-lead", { t!("osc-s5-p1") } }
            }
        }
    }
}
