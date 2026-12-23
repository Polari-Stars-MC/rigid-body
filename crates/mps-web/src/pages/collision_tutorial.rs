use dioxus::prelude::*;
use dioxus_i18n::t;

const COLL_MAIN_C: &str = r##"/* ⟦牛顿摆与一维弹性/非弹性碰撞。|Newton's cradle and one-dimensional elastic/inelastic collisions.⟧ */
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0 };

static RigidBodyHandleRaw sphere(struct WorldHandle *world, double x, double vx, double restitution) {
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_translation(builder, (struct Vec3){ x, 0.0, 0.0 });
    rigid_body_builder_set_linvel(builder, (struct Vec3){ vx, 0.0, 0.0 });
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    struct ColliderBuilderHandle *collider =
            collider_builder_create(0, (struct Vec3){ 0.1, 0.0, 0.0 });
    collider_builder_set_density(collider, 1000.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, restitution);
    world_insert_collider_with_parent(world, collider_builder_build(collider), body);
    return body;
}

int main(void) {
    /* ⟦牛顿摆：5 个接触球加一个入射球；2 mm 间隙让接触逐个传递。|Newton's cradle: five touching spheres plus a striker; a 2 mm gap makes the contacts sequential.⟧ */
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    world_apply_runtime_settings(world, 16, 0, 0, 0, 0, 0);
    RigidBodyHandleRaw chain[5];
    for (int i = 0; i < 5; i++)
        chain[i] = sphere(world, 0.202 * i, 0.0, 1.0);
    RigidBodyHandleRaw striker = sphere(world, -0.202, 1.0, 1.0);
    for (int step = 0; step < 4000; step++)
        world_step(world, 1.0 / 2000.0);
    struct Vec3 v;
    rigid_body_get_linvel_out(world, striker, &v);
    printf("cradle striker=%+.3f  chain=", v.x);
    for (int i = 0; i < 5; i++) {
        rigid_body_get_linvel_out(world, chain[i], &v);
        printf("%+.3f ", v.x);
    }
    printf("\n");
    world_destroy(world);

    /* ⟦一维碰撞：两个 4.19 kg 球，恢复系数 1 与 0。|One-dimensional collision: two 4.19 kg spheres at restitution 1 and 0.⟧ */
    for (int elastic = 1; elastic >= 0; elastic--) {
        world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
        world_apply_runtime_settings(world, 16, 0, 0, 0, 0, 0);
        double e = (double)elastic;
        RigidBodyHandleRaw first = sphere(world, -0.5, 1.0, e);
        RigidBodyHandleRaw second = sphere(world, 0.5, 0.0, e);
        for (int step = 0; step < 4000; step++)
            world_step(world, 1.0 / 2000.0);
        struct Vec3 a, b;
        rigid_body_get_linvel_out(world, first, &a);
        rigid_body_get_linvel_out(world, second, &b);
        double mass = rigid_body_get_mass(world, first);
        double ke_before = 0.5 * mass;
        double ke_after = 0.5 * mass * (a.x * a.x + b.x * b.x);
        printf("collision e=%.0f  v1=%+.3f v2=%+.3f  p=%.3f  KE %.3f -> %.3f\n",
               e, a.x, b.x, mass * (a.x + b.x), ke_before, ke_after);
        world_destroy(world);
    }
    return 0;
}"##;

const COLL_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

public final class Collision {
    static final int DYNAMIC = 0;

    static long sphere(long world, double x, double vx, double restitution) {
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, x, 0.0, 0.0);
        rigidBodyBuilderSetLinvel(builder, vx, 0.0, 0.0);
        rigidBodyBuilderSetGravityScale(builder, 0.0);
        rigidBodyBuilderSetCanSleep(builder, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        long collider = colliderBuilderCreate(0, 0.1, 0.0, 0.0);
        colliderBuilderSetDensity(collider, 1000.0);
        colliderBuilderSetFriction(collider, 0.0);
        colliderBuilderSetRestitution(collider, restitution);
        worldInsertColliderWithParent(world, colliderBuilderBuild(collider), body);
        return body;
    }

    public static void main(String[] args) {
        // ⟦牛顿摆：2 mm 间隙。|Newton's cradle: 2 mm gaps.⟧
        long world = worldCreate(0.0, 0.0, 0.0);
        worldApplyRuntimeSettings(world, 16, 0, 0, 0, 0, 0);
        long[] chain = new long[5];
        for (int i = 0; i < 5; i++) chain[i] = sphere(world, 0.202 * i, 0.0, 1.0);
        long striker = sphere(world, -0.202, 1.0, 1.0);
        for (int step = 0; step < 4000; step++) worldStep(world, 1.0 / 2000.0);
        System.out.printf("cradle striker=%+.3f  chain=", rigidBodyGetLinvel(world, striker)[0]);
        for (long ball : chain) System.out.printf("%+.3f ", rigidBodyGetLinvel(world, ball)[0]);
        System.out.println();
        worldDestroy(world);

        // ⟦弹性与非弹性各一次。|One elastic and one inelastic run.⟧
        for (int elastic = 1; elastic >= 0; elastic--) {
            world = worldCreate(0.0, 0.0, 0.0);
            worldApplyRuntimeSettings(world, 16, 0, 0, 0, 0, 0);
            double e = elastic;
            long first = sphere(world, -0.5, 1.0, e);
            long second = sphere(world, 0.5, 0.0, e);
            for (int step = 0; step < 4000; step++) worldStep(world, 1.0 / 2000.0);
            double[] a = rigidBodyGetLinvel(world, first);
            double[] b = rigidBodyGetLinvel(world, second);
            double mass = rigidBodyGetMass(world, first);
            double keBefore = 0.5 * mass;
            double keAfter = 0.5 * mass * (a[0] * a[0] + b[0] * b[0]);
            System.out.printf("collision e=%.0f  v1=%+.3f v2=%+.3f  p=%.3f  KE %.3f -> %.3f%n",
                    e, a[0], b[0], mass * (a[0] + b[0]), keBefore, keAfter);
            worldDestroy(world);
        }
    }
}"##;

const COLL_MAIN_RUST: &str = r##"// ⟦牛顿摆与一维弹性/非弹性碰撞。|Newton's cradle and one-dimensional elastic/inelastic collisions.⟧
use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider_with_parent,
};
use mps_core::rapier::ffi::{BodyStatus, Bool, Vec3};
use mps_core::rapier::rigid_body::{
    rigid_body_builder_build, rigid_body_builder_create, rigid_body_builder_set_can_sleep,
    rigid_body_builder_set_gravity_scale, rigid_body_builder_set_linvel,
    rigid_body_builder_set_translation, rigid_body_get_linvel_out, rigid_body_get_mass,
    world_insert_rigid_body,
};
use mps_core::rapier::world::{world_apply_runtime_settings, world_create, world_destroy, world_step};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn sphere(world: *mut mps_core::rapier::ffi::WorldHandle, x: f64, vx: f64, restitution: f64) -> u64 {
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_translation(builder, v(x, 0.0, 0.0));
    rigid_body_builder_set_linvel(builder, v(vx, 0.0, 0.0));
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let collider = collider_builder_create(0, v(0.1, 0.0, 0.0));
    collider_builder_set_density(collider, 1000.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, restitution);
    world_insert_collider_with_parent(world, collider_builder_build(collider), body);
    body
}

fn main() {
    // ⟦牛顿摆：5 个球，2 mm 间隙，入射球 1 m/s。|Newton's cradle: five spheres, 2 mm gaps, striker at 1 m/s.⟧
    let world = world_create(v(0.0, 0.0, 0.0));
    world_apply_runtime_settings(world, 16, 0, 0, 0, 0, 0);
    let chain: Vec<u64> = (0..5).map(|i| sphere(world, 0.202 * i as f64, 0.0, 1.0)).collect();
    let striker = sphere(world, -0.202, 1.0, 1.0);
    for _ in 0..4000 {
        world_step(world, 1.0 / 2000.0);
    }
    let mut speed = Vec3::default();
    rigid_body_get_linvel_out(world, striker, &mut speed);
    print!("cradle striker={:+.3}  chain=", speed.x);
    for &ball in &chain {
        rigid_body_get_linvel_out(world, ball, &mut speed);
        print!("{:+.3} ", speed.x);
    }
    println!();
    world_destroy(world);

    // ⟦弹性与非弹性各一次。|One elastic and one inelastic run.⟧
    for elastic in [1.0_f64, 0.0] {
        let world = world_create(v(0.0, 0.0, 0.0));
        world_apply_runtime_settings(world, 16, 0, 0, 0, 0, 0);
        let first = sphere(world, -0.5, 1.0, elastic);
        let second = sphere(world, 0.5, 0.0, elastic);
        for _ in 0..4000 {
            world_step(world, 1.0 / 2000.0);
        }
        let mut a = Vec3::default();
        let mut b = Vec3::default();
        rigid_body_get_linvel_out(world, first, &mut a);
        rigid_body_get_linvel_out(world, second, &mut b);
        let mass = rigid_body_get_mass(world, first);
        let ke_before = 0.5 * mass;
        let ke_after = 0.5 * mass * (a.x * a.x + b.x * b.x);
        println!(
            "collision e={elastic:.0}  v1={:+.3} v2={:+.3}  p={:.3}  KE {ke_before:.3} -> {ke_after:.3}",
            a.x,
            b.x,
            mass * (a.x + b.x)
        );
        world_destroy(world);
    }
}"##;

/// Collisions and momentum chapter.
pub fn CollisionTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-collision", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("coll-tag") } }
                    h1 { class: "page-title", { t!("coll-title") } }
                    p { class: "page-desc", { t!("coll-desc") } }
                }
                div { class: "page-index", "T·64" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("coll-s1-title") } }
                p { class: "p-lead", { t!("coll-s1-p1") } }
                p { class: "p-muted", { t!("coll-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("coll-s2-title") } }
                p { class: "p-lead", { t!("coll-s2-p1") } }
                p { class: "p-muted", { t!("coll-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("coll-s3-title") } }
                p { class: "p-lead", { t!("coll-s3-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(COLL_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(COLL_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(COLL_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("coll-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("coll-s4-title") } }
                p { class: "p-lead", { t!("coll-s4-p1") } }
            }
        }
    }
}
