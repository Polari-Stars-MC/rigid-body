use dioxus::prelude::*;
use dioxus_i18n::t;

const MAT_MAIN_C: &str = r##"/* ⟦斜面摩擦与杨氏模量。|Friction on an incline and Young's modulus.⟧ */
#include <math.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1, CUBOID = 1 };

static RigidBodyHandleRaw body(struct WorldHandle *world, uint32_t status, struct Vec3 at,
        struct Vec3 rotation, double gravity_scale, int lock_rotations) {
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(status);
    rigid_body_builder_set_translation(builder, at);
    if (rotation.x != 0.0 || rotation.y != 0.0 || rotation.z != 0.0)
        rigid_body_builder_set_rotation(builder, rotation);
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    if (lock_rotations)
        rigid_body_builder_set_enabled_rotations(builder, Bool_FALSE, Bool_FALSE, Bool_FALSE);
    return world_insert_rigid_body(world, rigid_body_builder_build(builder));
}

static void box(struct WorldHandle *world, RigidBodyHandleRaw body, struct Vec3 half,
        double density, double friction, double restitution) {
    struct ColliderBuilderHandle *builder = collider_builder_create(CUBOID, half);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, restitution);
    world_insert_collider_with_parent(world, collider_builder_build(builder), body);
}

int main(void) {
    double pi = 3.141592653589793;
    /* ⟦斜面摩擦：静摩擦 0.5、动摩擦 0.4；20° 应静止，30° 应滑动。|Friction incline: static 0.5, dynamic 0.4; 20 degrees holds, 30 degrees slides.⟧ */
    double angles[] = { 20.0, 30.0 };
    for (int i = 0; i < 2; i++) {
        struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
        struct CoulombFrictionLaw law = { 0.5, 0.4, 0.01, Bool_TRUE };
        world_set_coulomb_friction_law(world, law);
        world_apply_runtime_settings(world, 8, 0, 0, 0, 0, 0);
        double theta = angles[i] * pi / 180.0;
        RigidBodyHandleRaw ramp = body(world, FIXED, (struct Vec3){ 0.0, 0.0, 0.0 },
                (struct Vec3){ 0.0, 0.0, -theta }, 1.0, 0);
        box(world, ramp, (struct Vec3){ 5.0, 0.1, 2.0 }, 1.0, 0.5, 0.0);
        struct Vec3 normal = { sin(theta), cos(theta), 0.0 };
        struct Vec3 start = { normal.x * 0.2, normal.y * 0.2, 0.0 };
        RigidBodyHandleRaw block = body(world, DYNAMIC, start,
                (struct Vec3){ 0.0, 0.0, -theta }, 1.0, 0);
        box(world, block, (struct Vec3){ 0.1, 0.1, 0.1 }, 125.0, 0.5, 0.0);
        for (int step = 0; step < 1000; step++)
            world_step(world, 1.0 / 1000.0);
        struct Vec3 p;
        rigid_body_get_translation_out(world, block, &p);
        double s = (p.x - start.x) * cos(theta) - (p.y - start.y) * sin(theta);
        printf("friction %.0f deg  s=%.4f m\n", angles[i], s);
        world_destroy(world);
    }

    /* ⟦杨氏模量：2 m、1e-6 m^2 的钢丝，E = 200 GPa，挂 10 kg。|Young's modulus: a 2 m, 1e-6 m^2 steel wire, E = 200 GPa, with a 10 kg load.⟧ */
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    double length = 2.0, area = 1.0e-6, modulus = 200.0e9, mass = 10.0;
    double stiffness = modulus * area / length;
    RigidBodyHandleRaw anchor = body(world, FIXED, (struct Vec3){ 0.0, 0.0, 0.0 },
            (struct Vec3){ 0.0, 0.0, -pi / 2.0 }, 1.0, 0);
    struct RigidBodyBuilderHandle *weight_builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_translation(weight_builder, (struct Vec3){ 0.0, -length, 0.0 });
    rigid_body_builder_set_rotation(weight_builder, (struct Vec3){ 0.0, 0.0, -pi / 2.0 });
    rigid_body_builder_set_additional_mass(weight_builder, mass);
    rigid_body_builder_set_gravity_scale(weight_builder, 1.0);
    rigid_body_builder_set_can_sleep(weight_builder, Bool_FALSE);
    rigid_body_builder_set_enabled_rotations(weight_builder, Bool_FALSE, Bool_FALSE, Bool_FALSE);
    RigidBodyHandleRaw weight = world_insert_rigid_body(world, rigid_body_builder_build(weight_builder));
    struct JointBuilderHandle *spring =
            joint_builder_create(4, (struct Vec3){ length, 0.0, 0.0 }, stiffness, 200.0);
    joint_builder_set_local_anchor1(spring, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(spring, (struct Vec3){ 0.0, 0.0, 0.0 });
    world_insert_impulse_joint(world, anchor, weight, spring, Bool_TRUE);
    for (int step = 0; step < 2000; step++)
        world_step(world, 1.0 / 2000.0);
    struct Vec3 p;
    rigid_body_get_translation_out(world, weight, &p);
    double extension = -p.y - length;
    double recovered = (mass * 9.81 / area) / (extension / length);
    printf("young extension=%.6e m  E=%.4e Pa\n", extension, recovered);
    world_destroy(world);
    return 0;
}"##;

const MAT_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

public final class Materials {
    static final int DYNAMIC = 0, FIXED = 1, CUBOID = 1;

    static long body(long world, int status, double x, double y, double z,
                     double rx, double ry, double rz, double gravityScale, int lockRotations) {
        long builder = rigidBodyBuilderCreate(status);
        rigidBodyBuilderSetTranslation(builder, x, y, z);
        if (rx != 0.0 || ry != 0.0 || rz != 0.0) rigidBodyBuilderSetRotation(builder, rx, ry, rz);
        rigidBodyBuilderSetGravityScale(builder, gravityScale);
        rigidBodyBuilderSetCanSleep(builder, 0);
        if (lockRotations != 0) rigidBodyBuilderSetEnabledRotations(builder, 0, 0, 0);
        return worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    }

    static void box(long world, long body, double hx, double hy, double hz,
                    double density, double friction, double restitution) {
        long builder = colliderBuilderCreate(CUBOID, hx, hy, hz);
        colliderBuilderSetDensity(builder, density);
        colliderBuilderSetFriction(builder, friction);
        colliderBuilderSetRestitution(builder, restitution);
        worldInsertColliderWithParent(world, colliderBuilderBuild(builder), body);
    }

    public static void main(String[] args) {
        // ⟦静摩擦 0.5、动摩擦 0.4。|Static friction 0.5, dynamic friction 0.4.⟧
        double[] angles = { 20.0, 30.0 };
        for (double degrees : angles) {
            long world = worldCreate(0.0, -9.81, 0.0);
            worldSetCoulombFrictionLaw(world, 0.5, 0.4, 0.01, 1);
            worldApplyRuntimeSettings(world, 8, 0, 0, 0, 0, 0);
            double theta = Math.toRadians(degrees);
            long ramp = body(world, FIXED, 0, 0, 0, 0, 0, -theta, 1.0, 0);
            box(world, ramp, 5.0, 0.1, 2.0, 1.0, 0.5, 0.0);
            double nx = Math.sin(theta), ny = Math.cos(theta);
            long block = body(world, DYNAMIC, nx * 0.2, ny * 0.2, 0, 0, 0, -theta, 1.0, 0);
            box(world, block, 0.1, 0.1, 0.1, 125.0, 0.5, 0.0);
            for (int step = 0; step < 1000; step++) worldStep(world, 1.0 / 1000.0);
            double[] p = rigidBodyGetTranslation(world, block);
            double s = (p[0] - nx * 0.2) * Math.cos(theta) - (p[1] - ny * 0.2) * Math.sin(theta);
            System.out.printf("friction %.0f deg  s=%.4f m%n", degrees, s);
            worldDestroy(world);
        }

        // ⟦杨氏模量：2 m 钢丝挂 10 kg。|Young's modulus: a 2 m wire with a 10 kg load.⟧
        long world = worldCreate(0.0, -9.81, 0.0);
        double length = 2.0, area = 1.0e-6, modulus = 200.0e9, mass = 10.0;
        double stiffness = modulus * area / length;
        long anchor = body(world, FIXED, 0, 0, 0, 0, 0, -Math.PI / 2.0, 1.0, 0);
        long weightBuilder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(weightBuilder, 0.0, -length, 0.0);
        rigidBodyBuilderSetRotation(weightBuilder, 0.0, 0.0, -Math.PI / 2.0);
        rigidBodyBuilderSetAdditionalMass(weightBuilder, mass);
        rigidBodyBuilderSetGravityScale(weightBuilder, 1.0);
        rigidBodyBuilderSetCanSleep(weightBuilder, 0);
        rigidBodyBuilderSetEnabledRotations(weightBuilder, 0, 0, 0);
        long weight = worldInsertRigidBody(world, rigidBodyBuilderBuild(weightBuilder));
        long spring = jointBuilderCreate(4, length, 0.0, 0.0, stiffness, 200.0);
        jointBuilderSetLocalAnchor1(spring, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(spring, 0.0, 0.0, 0.0);
        worldInsertImpulseJoint(world, anchor, weight, spring, 1);
        for (int step = 0; step < 2000; step++) worldStep(world, 1.0 / 2000.0);
        double[] p = rigidBodyGetTranslation(world, weight);
        double extension = -p[1] - length;
        double recovered = (mass * 9.81 / area) / (extension / length);
        System.out.printf("young extension=%.6e m  E=%.4e Pa%n", extension, recovered);
        worldDestroy(world);
    }
}"##;

const MAT_MAIN_RUST: &str = r##"// ⟦斜面摩擦与杨氏模量。|Friction on an incline and Young's modulus.⟧
use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider_with_parent,
};
use mps_core::rapier::events::world_set_coulomb_friction_law;
use mps_core::rapier::ffi::{BodyStatus, Bool, CoulombFrictionLaw, Vec3};
use mps_core::rapier::joints::{
    joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
    world_insert_impulse_joint,
};
use mps_core::rapier::rigid_body::{
    rigid_body_builder_build, rigid_body_builder_create,
    rigid_body_builder_set_additional_mass, rigid_body_builder_set_can_sleep,
    rigid_body_builder_set_enabled_rotations, rigid_body_builder_set_gravity_scale,
    rigid_body_builder_set_rotation, rigid_body_builder_set_translation,
    rigid_body_get_translation_out, world_insert_rigid_body,
};
use mps_core::rapier::world::{
    world_apply_runtime_settings, world_create, world_destroy, world_step,
};

const DYNAMIC: u32 = BodyStatus::Dynamic as u32;
const FIXED: u32 = BodyStatus::Fixed as u32;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn body(world: *mut mps_core::rapier::ffi::WorldHandle, status: u32, at: Vec3,
        rotation: Vec3, gravity_scale: f64, lock_rotations: bool) -> u64 {
    let builder = rigid_body_builder_create(status);
    rigid_body_builder_set_translation(builder, at);
    if rotation.x != 0.0 || rotation.y != 0.0 || rotation.z != 0.0 {
        rigid_body_builder_set_rotation(builder, rotation);
    }
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    if lock_rotations {
        rigid_body_builder_set_enabled_rotations(builder, Bool::FALSE, Bool::FALSE, Bool::FALSE);
    }
    world_insert_rigid_body(world, rigid_body_builder_build(builder))
}

fn box_collider(world: *mut mps_core::rapier::ffi::WorldHandle, parent: u64, half: Vec3,
                density: f64, friction: f64, restitution: f64) {
    let builder = collider_builder_create(1, half);
    collider_builder_set_density(builder, density);
    collider_builder_set_friction(builder, friction);
    collider_builder_set_restitution(builder, restitution);
    world_insert_collider_with_parent(world, collider_builder_build(builder), parent);
}

fn main() {
    // ⟦斜面摩擦：静摩擦 0.5、动摩擦 0.4。|Friction incline: static 0.5, dynamic 0.4.⟧
    for degrees in [20.0_f64, 30.0] {
        let world = world_create(v(0.0, -9.81, 0.0));
        let law = CoulombFrictionLaw {
            static_coefficient: 0.5,
            dynamic_coefficient: 0.4,
            velocity_threshold: 0.01,
            enabled: Bool::TRUE,
        };
        world_set_coulomb_friction_law(world, law);
        world_apply_runtime_settings(world, 8, 0, 0, 0, 0, 0);
        let theta = degrees.to_radians();
        let ramp = body(world, FIXED, v(0.0, 0.0, 0.0), v(0.0, 0.0, -theta), 1.0, false);
        box_collider(world, ramp, v(5.0, 0.1, 2.0), 1.0, 0.5, 0.0);
        let n = v(theta.sin(), theta.cos(), 0.0);
        let start = v(n.x * 0.2, n.y * 0.2, 0.0);
        let block = body(world, DYNAMIC, start, v(0.0, 0.0, -theta), 1.0, false);
        box_collider(world, block, v(0.1, 0.1, 0.1), 125.0, 0.5, 0.0);
        for _ in 0..1000 {
            world_step(world, 1.0 / 1000.0);
        }
        let mut p = Vec3::default();
        rigid_body_get_translation_out(world, block, &mut p);
        let s = (p.x - start.x) * theta.cos() - (p.y - start.y) * theta.sin();
        println!("friction {degrees:.0} deg  s={s:.4} m");
        world_destroy(world);
    }

    // ⟦杨氏模量：2 m、1e-6 m^2 的钢丝，E = 200 GPa，挂 10 kg。|Young's modulus: a 2 m, 1e-6 m^2 steel wire, E = 200 GPa, with a 10 kg load.⟧
    let world = world_create(v(0.0, -9.81, 0.0));
    let (length, area, modulus, mass) = (2.0_f64, 1.0e-6_f64, 200.0e9_f64, 10.0_f64);
    let stiffness = modulus * area / length;
    let anchor = body(world, FIXED, v(0.0, 0.0, 0.0), v(0.0, 0.0, -std::f64::consts::FRAC_PI_2), 1.0, false);
    let builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_translation(builder, v(0.0, -length, 0.0));
    rigid_body_builder_set_rotation(builder, v(0.0, 0.0, -std::f64::consts::FRAC_PI_2));
    rigid_body_builder_set_additional_mass(builder, mass);
    rigid_body_builder_set_gravity_scale(builder, 1.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    rigid_body_builder_set_enabled_rotations(builder, Bool::FALSE, Bool::FALSE, Bool::FALSE);
    let weight = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let spring = joint_builder_create(4, v(length, 0.0, 0.0), stiffness, 200.0);
    joint_builder_set_local_anchor1(spring, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(spring, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, anchor, weight, spring, Bool::TRUE);
    for _ in 0..2000 {
        world_step(world, 1.0 / 2000.0);
    }
    let mut p = Vec3::default();
    rigid_body_get_translation_out(world, weight, &mut p);
    let extension = -p.y - length;
    let recovered = (mass * 9.81 / area) / (extension / length);
    println!("young extension={extension:.6e} m  E={recovered:.4e} Pa");
    world_destroy(world);
}"##;

/// Friction and materials chapter.
pub fn MaterialsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-materials", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("mat-tag") } }
                    h1 { class: "page-title", { t!("mat-title") } }
                    p { class: "page-desc", { t!("mat-desc") } }
                }
                div { class: "page-index", "T·66" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mat-s1-title") } }
                p { class: "p-lead", { t!("mat-s1-p1") } }
                p { class: "p-muted", { t!("mat-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mat-s2-title") } }
                p { class: "p-lead", { t!("mat-s2-p1") } }
                p { class: "p-muted", { t!("mat-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mat-s3-title") } }
                p { class: "p-lead", { t!("mat-s3-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(MAT_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(MAT_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(MAT_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("mat-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mat-s4-title") } }
                p { class: "p-lead", { t!("mat-s4-p1") } }
            }
        }
    }
}
