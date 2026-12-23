use dioxus::prelude::*;
use dioxus_i18n::t;

const ROT_MAIN_C: &str = r##"/* ⟦转动惯量与陀螺进动。|Moment of inertia and gyroscope precession.⟧ */
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1, CUBOID = 1 };

static RigidBodyHandleRaw body(struct WorldHandle *world, uint32_t status, struct Vec3 at,
        double gravity_scale) {
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(status);
    rigid_body_builder_set_translation(builder, at);
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    return world_insert_rigid_body(world, rigid_body_builder_build(builder));
}

static double axis_azimuth(struct WorldHandle *world, RigidBodyHandleRaw body) {
    struct Quat q;
    rigid_body_get_rotation_out(world, body, &q);
    double ax = 1.0 - 2.0 * (q.j * q.j + q.k * q.k);
    double az = 2.0 * (q.i * q.k - q.w * q.j);
    return atan2(-az, ax);
}

int main(void) {
    double pi = 3.141592653589793;
    /* ⟦转动惯量：1 kg、0.1 x 0.2 x 0.04 m 的方块受 0.01 N m 绕竖直轴的扭矩。|Moment of inertia: a 1 kg, 0.1 x 0.2 x 0.04 m block receives 0.01 N m about its vertical axis.⟧ */
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw block = body(world, DYNAMIC, (struct Vec3){ 0.0, 0.0, 0.0 }, 0.0);
    struct ColliderBuilderHandle *collider = collider_builder_create(CUBOID, (struct Vec3){ 0.05, 0.1, 0.02 });
    collider_builder_set_density(collider, 1250.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), block);
    /* ⟦扭矩跨步保留，一次即可；线性力才会每步清空。|Torque persists, so add it once; only linear forces are cleared each step.⟧ */
    rigid_body_add_torque(world, block, (struct Vec3){ 0.0, 0.01, 0.0 }, Bool_TRUE);
    for (int step = 0; step < 1000; step++)
        world_step(world, 1.0 / 1000.0);
    struct Vec3 omega;
    rigid_body_get_angvel_out(world, block, &omega);
    double inertia = 0.01 / omega.y;
    double closed = 1.0 * (0.1 * 0.1 + 0.04 * 0.04) / 12.0;
    printf("inertia omega=%.4f rad/s  I=%.6e kg m^2  closed form=%.6e\n",
           omega.y, inertia, closed);
    world_destroy(world);

    /* ⟦陀螺：0.5 kg 圆盘质心距支点 0.2 m，自转 200 rad/s。|Gyroscope: a 0.5 kg disc with its COM 0.2 m from the support, spinning at 200 rad/s.⟧ */
    world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    RigidBodyHandleRaw pivot = body(world, FIXED, (struct Vec3){ 0.0, 0.0, 0.0 }, 1.0);
    double mass = 0.5, arm = 0.2, spin = 200.0;
    double ix = 0.5 * mass * 0.1 * 0.1;
    double precession = mass * 9.81 * arm / (ix * spin);
    struct RigidBodyBuilderHandle *gyro_builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_additional_mass_properties(gyro_builder,
            (struct Vec3){ arm, 0.0, 0.0 }, mass, (struct Vec3){ ix, 0.5 * ix, 0.5 * ix });
    rigid_body_builder_set_can_sleep(gyro_builder, Bool_FALSE);
    rigid_body_builder_set_gravity_scale(gyro_builder, 1.0);
    RigidBodyHandleRaw gyro = world_insert_rigid_body(world, rigid_body_builder_build(gyro_builder));
    struct JointBuilderHandle *joint = joint_builder_create(5, (struct Vec3){ 0.0, 1.0, 0.0 }, 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(joint, (struct Vec3){ 0.0, 0.0, 0.0 });
    world_insert_impulse_joint(world, pivot, gyro, joint, Bool_TRUE);

    double dt = 1.0e-5;
    /* ⟦无碰撞体的动态刚体在第一步才取得额外质量属性；自转要在此之后设置。|A collider-less dynamic body gets its additional mass properties on the first step; set the spin after that.⟧ */
    world_step(world, dt);
    rigid_body_set_angvel(world, gyro, (struct Vec3){ spin, precession, 0.0 }, Bool_TRUE);
    double azimuth_at_one = 0.0;
    for (int step = 1; step <= 150000; step++) {
        world_step(world, dt);
        if (step == 100000) azimuth_at_one = axis_azimuth(world, gyro);
        if (step == 150000) {
            double azimuth = axis_azimuth(world, gyro);
            printf("gyroscope Omega=%.4f rad/s over 1.0-1.5 s  closed form=%.4f\n",
                   (azimuth - azimuth_at_one) / 0.5, precession);
        }
    }
    world_destroy(world);
    return 0;
}"##;

const ROT_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

public final class Rotation {
    static final int DYNAMIC = 0, FIXED = 1, CUBOID = 1;

    static long body(long world, int status, double x, double y, double z, double gravityScale) {
        long builder = rigidBodyBuilderCreate(status);
        rigidBodyBuilderSetTranslation(builder, x, y, z);
        rigidBodyBuilderSetGravityScale(builder, gravityScale);
        rigidBodyBuilderSetCanSleep(builder, 0);
        return worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    }

    static double axisAzimuth(long world, long body) {
        double[] q = rigidBodyGetRotation(world, body);
        double ax = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
        double az = 2.0 * (q[0] * q[2] - q[3] * q[1]);
        return Math.atan2(-az, ax);
    }

    public static void main(String[] args) {
        // ⟦转动惯量：0.01 N m 绕竖直轴。|Moment of inertia: 0.01 N m about the vertical axis.⟧
        long world = worldCreate(0.0, 0.0, 0.0);
        long block = body(world, DYNAMIC, 0, 0, 0, 0.0);
        long collider = colliderBuilderCreate(CUBOID, 0.05, 0.1, 0.02);
        colliderBuilderSetDensity(collider, 1250.0);
        colliderBuilderSetFriction(collider, 0.0);
        colliderBuilderSetRestitution(collider, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(collider), block);
        rigidBodyAddTorque(world, block, 0.0, 0.01, 0.0, 1);
        for (int step = 0; step < 1000; step++) worldStep(world, 1.0 / 1000.0);
        double[] omega = rigidBodyGetAngvel(world, block);
        double inertia = 0.01 / omega[1];
        double closed = 1.0 * (0.1 * 0.1 + 0.04 * 0.04) / 12.0;
        System.out.printf("inertia omega=%.4f rad/s  I=%.6e kg m^2  closed form=%.6e%n",
                omega[1], inertia, closed);
        worldDestroy(world);

        // ⟦陀螺：圆盘质心偏置 0.2 m，自转 200 rad/s。|Gyroscope: a disc with a 0.2 m COM offset and 200 rad/s spin.⟧
        world = worldCreate(0.0, -9.81, 0.0);
        long pivot = body(world, FIXED, 0, 0, 0, 1.0);
        double mass = 0.5, arm = 0.2, spin = 200.0;
        double ix = 0.5 * mass * 0.1 * 0.1;
        double precession = mass * 9.81 * arm / (ix * spin);
        long gyroBuilder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetAdditionalMassProperties(gyroBuilder, arm, 0.0, 0.0, mass,
                ix, 0.5 * ix, 0.5 * ix);
        rigidBodyBuilderSetCanSleep(gyroBuilder, 0);
        rigidBodyBuilderSetGravityScale(gyroBuilder, 1.0);
        long gyro = worldInsertRigidBody(world, rigidBodyBuilderBuild(gyroBuilder));
        long joint = jointBuilderCreate(5, 0.0, 1.0, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor1(joint, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(joint, 0.0, 0.0, 0.0);
        worldInsertImpulseJoint(world, pivot, gyro, joint, 1);

        double dt = 1.0e-5;
        // ⟦第一步之后额外质量属性才生效。|The additional mass properties take effect after the first step.⟧
        worldStep(world, dt);
        rigidBodySetAngvel(world, gyro, spin, precession, 0.0, 1);
        double azimuthAtOne = 0.0;
        for (int step = 1; step <= 150000; step++) {
            worldStep(world, dt);
            if (step == 100000) azimuthAtOne = axisAzimuth(world, gyro);
            if (step == 150000) {
                double azimuth = axisAzimuth(world, gyro);
                System.out.printf("gyroscope Omega=%.4f rad/s over 1.0-1.5 s  closed form=%.4f%n",
                        (azimuth - azimuthAtOne) / 0.5, precession);
            }
        }
        worldDestroy(world);
    }
}"##;

const ROT_MAIN_RUST: &str = r##"// ⟦转动惯量与陀螺进动。|Moment of inertia and gyroscope precession.⟧
use mps_core::rapier::collider::{
    collider_builder_build, collider_builder_create, collider_builder_set_density,
    collider_builder_set_friction, collider_builder_set_restitution,
    world_insert_collider_with_parent,
};
use mps_core::rapier::ffi::{BodyStatus, Bool, Quat, Vec3};
use mps_core::rapier::joints::{
    joint_builder_create, joint_builder_set_local_anchor1, joint_builder_set_local_anchor2,
    world_insert_impulse_joint,
};
use mps_core::rapier::rigid_body::{
    rigid_body_add_torque, rigid_body_builder_build, rigid_body_builder_create,
    rigid_body_builder_set_additional_mass_properties, rigid_body_builder_set_can_sleep,
    rigid_body_builder_set_gravity_scale, rigid_body_builder_set_translation,
    rigid_body_get_angvel_out, rigid_body_get_rotation_out, rigid_body_set_angvel,
    world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

const DYNAMIC: u32 = BodyStatus::Dynamic as u32;
const FIXED: u32 = BodyStatus::Fixed as u32;

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn body(world: *mut mps_core::rapier::ffi::WorldHandle, status: u32, at: Vec3,
        gravity_scale: f64) -> u64 {
    let builder = rigid_body_builder_create(status);
    rigid_body_builder_set_translation(builder, at);
    rigid_body_builder_set_gravity_scale(builder, gravity_scale);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    world_insert_rigid_body(world, rigid_body_builder_build(builder))
}

fn axis_azimuth(world: *mut mps_core::rapier::ffi::WorldHandle, body: u64) -> f64 {
    let mut q = Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 };
    rigid_body_get_rotation_out(world, body, &mut q);
    let ax = 1.0 - 2.0 * (q.j * q.j + q.k * q.k);
    let az = 2.0 * (q.i * q.k - q.w * q.j);
    (-az).atan2(ax)
}

fn main() {
    // ⟦转动惯量：0.01 N m 绕竖直轴，读回角速度。|Moment of inertia: 0.01 N m about the vertical axis; read omega back.⟧
    let world = world_create(v(0.0, 0.0, 0.0));
    let block = body(world, DYNAMIC, v(0.0, 0.0, 0.0), 0.0);
    let collider = collider_builder_create(1, v(0.05, 0.1, 0.02));
    collider_builder_set_density(collider, 1250.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), block);
    rigid_body_add_torque(world, block, v(0.0, 0.01, 0.0), Bool::TRUE);
    for _ in 0..1000 {
        world_step(world, 1.0 / 1000.0);
    }
    let mut omega = Vec3::default();
    rigid_body_get_angvel_out(world, block, &mut omega);
    let inertia = 0.01 / omega.y;
    let closed = 1.0 * (0.1_f64 * 0.1 + 0.04 * 0.04) / 12.0;
    println!(
        "inertia omega={:.4} rad/s  I={inertia:.6e} kg m^2  closed form={closed:.6e}",
        omega.y
    );
    world_destroy(world);

    // ⟦陀螺：质心偏置 0.2 m，自转 200 rad/s；进动由 mgd/(Ix w) 给出。|Gyroscope: 0.2 m COM offset, 200 rad/s spin; precession mgd/(Ix w).⟧
    let world = world_create(v(0.0, -9.81, 0.0));
    let pivot = body(world, FIXED, v(0.0, 0.0, 0.0), 1.0);
    let (mass, arm, spin) = (0.5_f64, 0.2_f64, 200.0_f64);
    let ix = 0.5 * mass * 0.1 * 0.1;
    let precession = mass * 9.81 * arm / (ix * spin);
    let builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_additional_mass_properties(builder, v(arm, 0.0, 0.0), mass,
        v(ix, 0.5 * ix, 0.5 * ix));
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    rigid_body_builder_set_gravity_scale(builder, 1.0);
    let gyro = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let joint = joint_builder_create(5, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    world_insert_impulse_joint(world, pivot, gyro, joint, Bool::TRUE);

    let dt = 1.0e-5;
    // ⟦无碰撞体的刚体第一步才取得额外质量属性，自转随后设置。|A collider-less body gets its additional mass properties on the first step; set the spin afterwards.⟧
    world_step(world, dt);
    rigid_body_set_angvel(world, gyro, v(spin, precession, 0.0), Bool::TRUE);
    let mut azimuth_at_one = 0.0;
    for step in 1..=150000 {
        world_step(world, dt);
        if step == 100000 {
            azimuth_at_one = axis_azimuth(world, gyro);
        }
        if step == 150000 {
            let azimuth = axis_azimuth(world, gyro);
            println!(
                "gyroscope Omega={:.4} rad/s over 1.0-1.5 s  closed form={precession:.4}",
                (azimuth - azimuth_at_one) / 0.5
            );
        }
    }
    world_destroy(world);
}"##;

/// Rigid-body rotation chapter.
pub fn RotationTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-rotation", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("rot-tag") } }
                    h1 { class: "page-title", { t!("rot-title") } }
                    p { class: "page-desc", { t!("rot-desc") } }
                }
                div { class: "page-index", "T·63" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("rot-s1-title") } }
                p { class: "p-lead", { t!("rot-s1-p1") } }
                p { class: "p-muted", { t!("rot-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("rot-s2-title") } }
                p { class: "p-lead", { t!("rot-s2-p1") } }
                p { class: "p-muted", { t!("rot-s2-p2") } }
                p { class: "p-muted", { t!("rot-s2-p3") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("rot-s3-title") } }
                p { class: "p-lead", { t!("rot-s3-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(ROT_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(ROT_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(ROT_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("rot-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("rot-s4-title") } }
                p { class: "p-lead", { t!("rot-s4-p1") } }
            }
        }
    }
}
