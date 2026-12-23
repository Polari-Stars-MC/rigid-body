use dioxus::prelude::*;
use dioxus_i18n::t;

const KIN_MAIN_C: &str = r##"/* ⟦经典力学：斜面、阿特伍德机、气垫导轨。|Classic mechanics: incline, Atwood machine, air track.⟧ */
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1 };
enum { BALL = 0, CUBOID = 1 };

static RigidBodyHandleRaw body(struct WorldHandle *world, uint32_t status,
        struct Vec3 at, struct Vec3 rotation, struct Vec3 velocity,
        double gravity_scale) {
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(status);
    rigid_body_builder_set_translation(builder, at);
    if (rotation.x != 0.0 || rotation.y != 0.0 || rotation.z != 0.0)
        rigid_body_builder_set_rotation(builder, rotation);
    rigid_body_builder_set_linvel(builder, velocity);
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    return world_insert_rigid_body(world, rigid_body_builder_build(builder));
}

static void collider(struct WorldHandle *world, RigidBodyHandleRaw body, uint32_t shape,
        struct Vec3 data, double density, double friction, double restitution) {
    struct ColliderBuilderHandle *builder = collider_builder_create(shape, data);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, restitution);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

int main(void) {
    /* ⟦伽利略斜面：无摩擦球位于 10° 斜面上，位移比应为 1:4:9。|Galileo incline: a frictionless ball on a 10 degree ramp; the distance ratio is 1:4:9.⟧ */
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    double theta = 10.0 * 3.141592653589793 / 180.0;
    RigidBodyHandleRaw ramp = body(world, FIXED, (struct Vec3){ 0.0, 0.0, 0.0 },
            (struct Vec3){ 0.0, 0.0, -theta }, (struct Vec3){ 0.0, 0.0, 0.0 }, 1.0);
    collider(world, ramp, CUBOID, (struct Vec3){ 10.0, 0.1, 2.0 }, 1.0, 0.0, 0.0);
    struct Vec3 normal = { sin(theta), cos(theta), 0.0 };
    double radius = 0.25;
    struct Vec3 start = { normal.x * (0.1 + radius), normal.y * (0.1 + radius), 0.0 };
    RigidBodyHandleRaw ball = body(world, DYNAMIC, start, (struct Vec3){ 0.0, 0.0, 0.0 },
            (struct Vec3){ 0.0, 0.0, 0.0 }, 1.0);
    collider(world, ball, BALL, (struct Vec3){ radius, 0.0, 0.0 }, 1000.0, 0.0, 0.0);
    for (int step = 1; step <= 3000; step++) {
        world_step(world, 1.0 / 1000.0);
        if (step % 1000 == 0) {
            struct Vec3 p;
            rigid_body_get_translation_out(world, ball, &p);
            double s = (p.x - start.x) * cos(theta) - (p.y - start.y) * sin(theta);
            printf("incline t=%.0f s  s=%.3f m\n", step / 1000.0, s);
        }
    }
    world_destroy(world);

    /* ⟦阿特伍德机：总质量 1 kg，净驱动力 (m1-m2)g；线性力每一步都要重新施加。|Atwood: total mass 1 kg, net drive (m1-m2)g; linear forces must be re-applied every step.⟧ */
    world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw cart = body(world, DYNAMIC, (struct Vec3){ 0.0, 0.0, 0.0 },
            (struct Vec3){ 0.0, 0.0, 0.0 }, (struct Vec3){ 0.0, 0.0, 0.0 }, 0.0);
    collider(world, cart, CUBOID, (struct Vec3){ 0.25, 0.25, 0.25 }, 8.0, 0.0, 0.0);
    struct Vec3 drive = { 0.0, -(0.6 - 0.4) * 9.81, 0.0 };
    for (int step = 0; step < 1000; step++) {
        rigid_body_add_force(world, cart, drive, Bool_TRUE);
        world_step(world, 1.0 / 1000.0);
    }
    struct Vec3 speed;
    rigid_body_get_linvel_out(world, cart, &speed);
    printf("atwood a=%.4f m/s^2\n", -speed.y);
    world_destroy(world);

    /* ⟦气垫导轨：两个 1 kg 滑块弹性交换速度，总动量保持 1 kg m/s。|Air track: two 1 kg gliders exchange velocities elastically; momentum stays 1 kg m/s.⟧ */
    world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    world_apply_runtime_settings(world, 16, 0, 0, 0, 0, 0);
    RigidBodyHandleRaw left = body(world, DYNAMIC, (struct Vec3){ -0.5, 0.0, 0.0 },
            (struct Vec3){ 0.0, 0.0, 0.0 }, (struct Vec3){ 1.0, 0.0, 0.0 }, 0.0);
    RigidBodyHandleRaw right = body(world, DYNAMIC, (struct Vec3){ 0.5, 0.0, 0.0 },
            (struct Vec3){ 0.0, 0.0, 0.0 }, (struct Vec3){ 0.0, 0.0, 0.0 }, 0.0);
    collider(world, left, CUBOID, (struct Vec3){ 0.25, 0.25, 0.25 }, 8.0, 0.0, 1.0);
    collider(world, right, CUBOID, (struct Vec3){ 0.25, 0.25, 0.25 }, 8.0, 0.0, 1.0);
    for (int step = 0; step < 4000; step++)
        world_step(world, 1.0 / 2000.0);
    struct Vec3 a, b;
    rigid_body_get_linvel_out(world, left, &a);
    rigid_body_get_linvel_out(world, right, &b);
    printf("air track v1=%.3f v2=%.3f p=%.3f\n", a.x, b.x, a.x + b.x);
    world_destroy(world);
    return 0;
}"##;

const KIN_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

// ⟦生成的 MPSNative 已声明下面用到的所有入口。|The generated MPSNative declares every entry used below.⟧
public final class ClassicMechanics {
    static final int DYNAMIC = 0, FIXED = 1, BALL = 0, CUBOID = 1;

    static long body(long world, int status, double x, double y, double z,
                     double rx, double ry, double rz, double vx, double vy, double vz,
                     double gravityScale) {
        long builder = rigidBodyBuilderCreate(status);
        rigidBodyBuilderSetTranslation(builder, x, y, z);
        if (rx != 0.0 || ry != 0.0 || rz != 0.0) rigidBodyBuilderSetRotation(builder, rx, ry, rz);
        rigidBodyBuilderSetLinvel(builder, vx, vy, vz);
        rigidBodyBuilderSetGravityScale(builder, gravityScale);
        rigidBodyBuilderSetCanSleep(builder, 0);
        return worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    }

    static void collider(long world, long body, int shape, double a, double b, double c,
                         double density, double friction, double restitution) {
        long builder = colliderBuilderCreate(shape, a, b, c);
        colliderBuilderSetDensity(builder, density);
        colliderBuilderSetFriction(builder, friction);
        colliderBuilderSetRestitution(builder, restitution);
        worldInsertColliderWithParent(world, colliderBuilderBuild(builder), body);
    }

    public static void main(String[] args) {
        // ⟦伽利略斜面：无摩擦球位于 10° 斜面上。|Galileo incline: a frictionless ball on a 10 degree ramp.⟧
        long world = worldCreate(0.0, -9.81, 0.0);
        double theta = Math.toRadians(10.0);
        long ramp = body(world, FIXED, 0, 0, 0, 0, 0, -theta, 0, 0, 0, 1.0);
        collider(world, ramp, CUBOID, 10.0, 0.1, 2.0, 1.0, 0.0, 0.0);
        double radius = 0.25;
        double nx = Math.sin(theta), ny = Math.cos(theta);
        double sx = nx * (0.1 + radius), sy = ny * (0.1 + radius);
        long ball = body(world, DYNAMIC, sx, sy, 0, 0, 0, 0, 0, 0, 0, 1.0);
        collider(world, ball, BALL, radius, 0.0, 0.0, 1000.0, 0.0, 0.0);
        for (int step = 1; step <= 3000; step++) {
            worldStep(world, 1.0 / 1000.0);
            if (step % 1000 == 0) {
                double[] p = rigidBodyGetTranslation(world, ball);
                double s = (p[0] - sx) * Math.cos(theta) - (p[1] - sy) * Math.sin(theta);
                System.out.printf("incline t=%.0f s  s=%.3f m%n", step / 1000.0, s);
            }
        }
        worldDestroy(world);

        // ⟦阿特伍德机：每一步都重新施加净驱动力。|Atwood: re-apply the net drive every step.⟧
        world = worldCreate(0.0, 0.0, 0.0);
        long cart = body(world, DYNAMIC, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.0);
        collider(world, cart, CUBOID, 0.25, 0.25, 0.25, 8.0, 0.0, 0.0);
        for (int step = 0; step < 1000; step++) {
            rigidBodyAddForce(world, cart, 0.0, -(0.6 - 0.4) * 9.81, 0.0, 1);
            worldStep(world, 1.0 / 1000.0);
        }
        double[] v = rigidBodyGetLinvel(world, cart);
        System.out.printf("atwood a=%.4f m/s^2%n", -v[1]);
        worldDestroy(world);

        // ⟦气垫导轨：两个 1 kg 滑块弹性碰撞。|Air track: two 1 kg gliders collide elastically.⟧
        world = worldCreate(0.0, 0.0, 0.0);
        worldApplyRuntimeSettings(world, 16, 0, 0, 0, 0, 0);
        long left = body(world, DYNAMIC, -0.5, 0, 0, 0, 0, 0, 1, 0, 0, 0.0);
        long right = body(world, DYNAMIC, 0.5, 0, 0, 0, 0, 0, 0, 0, 0, 0.0);
        collider(world, left, CUBOID, 0.25, 0.25, 0.25, 8.0, 0.0, 1.0);
        collider(world, right, CUBOID, 0.25, 0.25, 0.25, 8.0, 0.0, 1.0);
        for (int step = 0; step < 4000; step++) worldStep(world, 1.0 / 2000.0);
        double[] a = rigidBodyGetLinvel(world, left);
        double[] b = rigidBodyGetLinvel(world, right);
        System.out.printf("air track v1=%.3f v2=%.3f p=%.3f%n", a[0], b[0], a[0] + b[0]);
        worldDestroy(world);
    }
}"##;

const KIN_MAIN_RUST: &str = r##"// ⟦经典力学：斜面、阿特伍德机、气垫导轨。|Classic mechanics: incline, Atwood machine, air track.⟧
use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider_with_parent,
};
use mps_core::rapier::ffi::{BodyStatus, Bool, Vec3};
use mps_core::rapier::rigid_body::{
    rigid_body_add_force, rigid_body_builder_build, rigid_body_builder_create,
    rigid_body_builder_set_can_sleep, rigid_body_builder_set_gravity_scale,
    rigid_body_builder_set_linvel, rigid_body_builder_set_rotation,
    rigid_body_builder_set_translation, rigid_body_get_linvel_out,
    rigid_body_get_translation_out, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_apply_runtime_settings, world_create, world_destroy, world_step};

const DYNAMIC: u32 = BodyStatus::Dynamic as u32;
const FIXED: u32 = BodyStatus::Fixed as u32;
const BALL: u32 = 0;
const CUBOID: u32 = 1;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn body(world: *mut mps_core::rapier::ffi::WorldHandle, status: u32, at: Vec3,
        rotation: Vec3, velocity: Vec3, gravity_scale: f64) -> u64 {
    let builder = rigid_body_builder_create(status);
    rigid_body_builder_set_translation(builder, at);
    if rotation.x != 0.0 || rotation.y != 0.0 || rotation.z != 0.0 {
        rigid_body_builder_set_rotation(builder, rotation);
    }
    rigid_body_builder_set_linvel(builder, velocity);
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    world_insert_rigid_body(world, rigid_body_builder_build(builder))
}

fn collider(world: *mut mps_core::rapier::ffi::WorldHandle, parent: u64, shape: u32,
            data: Vec3, density: f64, friction: f64, restitution: f64) {
    let builder = collider_builder_create(shape, data);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, restitution);
    world_insert_collider_with_parent(world, collider_builder_build(builder), parent);
}

fn main() {
    // ⟦伽利略斜面：无摩擦球，1/2/3 s 的位移比 1:4:9。|Galileo incline: a frictionless ball; the 1/2/3 s distance ratio is 1:4:9.⟧
    let world = world_create(v(0.0, -9.81, 0.0));
    let theta = 10.0_f64.to_radians();
    let ramp = body(world, FIXED, v(0.0, 0.0, 0.0), v(0.0, 0.0, -theta), v(0.0, 0.0, 0.0), 1.0);
    collider(world, ramp, CUBOID, v(10.0, 0.1, 2.0), 1.0, 0.0, 0.0);
    let normal = v(theta.sin(), theta.cos(), 0.0);
    let radius = 0.25;
    let start = v(normal.x * (0.1 + radius), normal.y * (0.1 + radius), 0.0);
    let ball = body(world, DYNAMIC, start, v(0.0, 0.0, 0.0), v(0.0, 0.0, 0.0), 1.0);
    collider(world, ball, BALL, v(radius, 0.0, 0.0), 1000.0, 0.0, 0.0);
    for step in 1..=3000 {
        world_step(world, 1.0 / 1000.0);
        if step % 1000 == 0 {
            let mut p = Vec3::default();
            rigid_body_get_translation_out(world, ball, &mut p);
            let s = (p.x - start.x) * theta.cos() - (p.y - start.y) * theta.sin();
            println!("incline t={} s  s={s:.3} m", step / 1000);
        }
    }
    world_destroy(world);

    // ⟦阿特伍德机：总质量 1 kg，净驱动力 (m1-m2)g；线性力每步重加。|Atwood: total mass 1 kg, net drive (m1-m2)g; re-add the linear force every step.⟧
    let world = world_create(v(0.0, 0.0, 0.0));
    let cart = body(world, DYNAMIC, v(0.0, 0.0, 0.0), v(0.0, 0.0, 0.0), v(0.0, 0.0, 0.0), 0.0);
    collider(world, cart, CUBOID, v(0.25, 0.25, 0.25), 8.0, 0.0, 0.0);
    for _ in 0..1000 {
        rigid_body_add_force(world, cart, v(0.0, -(0.6 - 0.4) * 9.81, 0.0), Bool::TRUE);
        world_step(world, 1.0 / 1000.0);
    }
    let mut speed = Vec3::default();
    rigid_body_get_linvel_out(world, cart, &mut speed);
    println!("atwood a={:.4} m/s^2", -speed.y);
    world_destroy(world);

    // ⟦气垫导轨：两个 1 kg 滑块弹性碰撞。|Air track: two 1 kg gliders collide elastically.⟧
    let world = world_create(v(0.0, 0.0, 0.0));
    world_apply_runtime_settings(world, 16, 0, 0, 0, 0, 0);
    let left = body(world, DYNAMIC, v(-0.5, 0.0, 0.0), v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), 0.0);
    let right = body(world, DYNAMIC, v(0.5, 0.0, 0.0), v(0.0, 0.0, 0.0), v(0.0, 0.0, 0.0), 0.0);
    collider(world, left, CUBOID, v(0.25, 0.25, 0.25), 8.0, 0.0, 1.0);
    collider(world, right, CUBOID, v(0.25, 0.25, 0.25), 8.0, 0.0, 1.0);
    for _ in 0..4000 {
        world_step(world, 1.0 / 2000.0);
    }
    let mut a = Vec3::default();
    let mut b = Vec3::default();
    rigid_body_get_linvel_out(world, left, &mut a);
    rigid_body_get_linvel_out(world, right, &mut b);
    println!("air track v1={:.3} v2={:.3} p={:.3}", a.x, b.x, a.x + b.x);
    world_destroy(world);
}"##;

/// The kinematics and dynamics basics chapter.
pub fn KinematicsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-kinematics", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("kin-tag") } }
                    h1 { class: "page-title", { t!("kin-title") } }
                    p { class: "page-desc", { t!("kin-desc") } }
                }
                div { class: "page-index", "T·60" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("kin-s1-title") } }
                p { class: "p-lead", { t!("kin-s1-p1") } }
                p { class: "p-muted", { t!("kin-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("kin-s2-title") } }
                p { class: "p-lead", { t!("kin-s2-p1") } }
                p { class: "p-muted", { t!("kin-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("kin-s3-title") } }
                p { class: "p-lead", { t!("kin-s3-p1") } }
                p { class: "p-muted", { t!("kin-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("kin-s4-title") } }
                p { class: "p-lead", { t!("kin-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(KIN_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(KIN_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(KIN_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("kin-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("kin-s5-title") } }
                p { class: "p-lead", { t!("kin-s5-p1") } }
            }
        }
    }
}
