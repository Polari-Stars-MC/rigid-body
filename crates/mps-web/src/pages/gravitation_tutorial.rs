use dioxus::prelude::*;
use dioxus_i18n::t;

const GRAV_MAIN_C: &str = r##"/* ⟦卡文迪许扭秤与开普勒第三定律。|Cavendish torsion balance and Kepler's third law.⟧ */
#include <math.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1, CUBOID = 1 };

int main(void) {
    /* ⟦扭秤：转轴用旋转关节，1e-5 N m/rad 的力控位置电机充当扭丝。|Torsion balance: a revolute joint whose force-based position motor is the fibre.⟧ */
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw pivot = world_insert_rigid_body(world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    struct RigidBodyBuilderHandle *bar_builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_can_sleep(bar_builder, Bool_FALSE);
    RigidBodyHandleRaw bar = world_insert_rigid_body(world, rigid_body_builder_build(bar_builder));
    struct ColliderBuilderHandle *collider = collider_builder_create(CUBOID,
            (struct Vec3){ 0.1, 0.0025, 0.0025 });
    collider_builder_set_density(collider, 1000.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), bar);

    struct JointBuilderHandle *joint_builder = joint_builder_create(1, (struct Vec3){ 0.0, 1.0, 0.0 }, 0.0, 0.0);
    joint_builder_set_local_anchor1(joint_builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(joint_builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    ImpulseJointHandleRaw joint = world_insert_impulse_joint(world, pivot, bar, joint_builder, Bool_TRUE);
    /* ⟦运行时的电机总是基于力；目标为 0，因此它就是一根扭转弹簧。|The runtime motor is always force-based; a zero target makes it a torsion spring.⟧ */
    world_joint_set_motor(world, joint, 3, 0.0, 1.0e-5, 2.0e-5, 1.0);

    double big = 158.0, small = 0.73, distance = 0.23, arm = 0.1;
    double torque = 2.0 * 6.67430e-11 * big * small * arm / (distance * distance);
    /* ⟦扭矩会跨步保留，只需加一次。|Torque persists across steps, so add it once.⟧ */
    rigid_body_add_torque(world, bar, (struct Vec3){ 0.0, torque, 0.0 }, Bool_TRUE);
    for (int step = 0; step < 30000; step++)
        world_step(world, 1.0 / 1000.0);

    struct Quat q;
    rigid_body_get_rotation_out(world, bar, &q);
    double theta = 2.0 * atan2(q.j, q.w);
    double recovered = 1.0e-5 * theta * distance * distance / (2.0 * big * small * arm);
    printf("cavendish theta=%.5e rad  G=%.5e\n", theta, recovered);
    world_destroy(world);

    /* ⟦开普勒第三定律：同一中心天体的 T^2/a^3 应为常数。|Kepler's third law: T^2/a^3 is constant for one central body.⟧ */
    const double earth_gm = 3.986004415e14;
    double radii[] = { 7.0e6, 1.0e7, 3.0e7 };
    for (int i = 0; i < 3; i++) {
        double period = space_kepler_period(earth_gm, radii[i]);
        printf("kepler a=%.0e m  T=%.1f s  T^2/a^3=%.6e\n",
               radii[i], period, period * period / (radii[i] * radii[i] * radii[i]));
    }
    return 0;
}"##;

const GRAV_MAIN_JNI: &str = r##"import static org.polaris2023.mps.MPSNative.*;

public final class Gravitation {
    static final int DYNAMIC = 0, FIXED = 1, CUBOID = 1;

    public static void main(String[] args) {
        // ⟦扭秤：位置电机充当扭转弹簧。|Torsion balance: the position motor is the torsion spring.⟧
        long world = worldCreate(0.0, 0.0, 0.0);
        long pivot = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
        long barBuilder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetCanSleep(barBuilder, 0);
        long bar = worldInsertRigidBody(world, rigidBodyBuilderBuild(barBuilder));
        long collider = colliderBuilderCreate(CUBOID, 0.1, 0.0025, 0.0025);
        colliderBuilderSetDensity(collider, 1000.0);
        colliderBuilderSetFriction(collider, 0.0);
        colliderBuilderSetRestitution(collider, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(collider), bar);
        long jointBuilder = jointBuilderCreate(1, 0.0, 1.0, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor1(jointBuilder, 0.0, 0.0, 0.0);
        jointBuilderSetLocalAnchor2(jointBuilder, 0.0, 0.0, 0.0);
        long joint = worldInsertImpulseJoint(world, pivot, bar, jointBuilder, 1);
        worldJointSetMotor(world, joint, 3, 0.0, 1.0e-5, 2.0e-5, 1.0);

        double big = 158.0, small = 0.73, distance = 0.23, arm = 0.1;
        double torque = 2.0 * 6.67430e-11 * big * small * arm / (distance * distance);
        rigidBodyAddTorque(world, bar, 0.0, torque, 0.0, 1);
        for (int step = 0; step < 30000; step++) worldStep(world, 1.0 / 1000.0);
        double[] q = rigidBodyGetRotation(world, bar);
        double theta = 2.0 * Math.atan2(q[1], q[3]);
        double recovered = 1.0e-5 * theta * distance * distance / (2.0 * big * small * arm);
        System.out.printf("cavendish theta=%.5e rad  G=%.5e%n", theta, recovered);
        worldDestroy(world);

        // ⟦开普勒第三定律的三组半长轴。|Three semi-major axes for Kepler's third law.⟧
        double mu = 3.986004415e14;
        double[] radii = { 7.0e6, 1.0e7, 3.0e7 };
        for (double a : radii) {
            double period = spaceKeplerPeriod(mu, a);
            System.out.printf("kepler a=%.0e m  T=%.1f s  T^2/a^3=%.6e%n",
                    a, period, period * period / (a * a * a));
        }
    }
}"##;

const GRAV_MAIN_RUST: &str = r##"// ⟦卡文迪许扭秤与开普勒第三定律。|Cavendish torsion balance and Kepler's third law.⟧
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
    rigid_body_builder_set_can_sleep, rigid_body_get_rotation_out, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn main() {
    // ⟦扭秤：旋转关节的力控位置电机是一根 1e-5 N m/rad 的扭转弹簧。|Torsion balance: the revolute joint's force-based position motor is a 1e-5 N m/rad torsion spring.⟧
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot = world_insert_rigid_body(
        world,
        rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
    );
    let bar_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_can_sleep(bar_builder, Bool::FALSE);
    let bar = world_insert_rigid_body(world, rigid_body_builder_build(bar_builder));
    let collider = collider_builder_create(1, v(0.1, 0.0025, 0.0025));
    collider_builder_set_density(collider, 1000.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), bar);

    let joint = joint_builder_create(1, v(0.0, 1.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    let handle = world_insert_impulse_joint(world, pivot, bar, joint, Bool::TRUE);
    world_joint_set_motor(world, handle, 3, 0.0, 1.0e-5, 2.0e-5, 1.0);

    let (big, small, distance, arm) = (158.0, 0.73, 0.23, 0.1);
    let torque = 2.0 * 6.67430e-11 * big * small * arm / (distance * distance);
    rigid_body_add_torque(world, bar, v(0.0, torque, 0.0), Bool::TRUE);
    for _ in 0..30000 {
        world_step(world, 1.0 / 1000.0);
    }
    let mut q = Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 };
    rigid_body_get_rotation_out(world, bar, &mut q);
    let theta = 2.0 * q.j.atan2(q.w);
    let recovered = 1.0e-5 * theta * distance * distance / (2.0 * big * small * arm);
    println!("cavendish theta={theta:.5e} rad  G={recovered:.5e}");
    world_destroy(world);

    // ⟦开普勒第三定律：同一个 GM 下 T^2/a^3 不变。|Kepler's third law: T^2/a^3 is constant for one GM.⟧
    let earth_gm = 3.986004415e14;
    for a in [7.0e6_f64, 1.0e7, 3.0e7] {
        let period = mps_formula::spaceflight::kepler_period(earth_gm, a).expect("positive a");
        println!(
            "kepler a={a:.0e} m  T={period:.1} s  T^2/a^3={:.6e}",
            period * period / (a * a * a)
        );
    }
}"##;

const GRAV_ELEMENTS_RS: &str = r##"// ⟦同一组状态矢量可以直接化成六个轨道根数。|One state vector is reduced straight to six orbital elements.⟧
use mps_formula::integrators::keplerian_elements;
use mps_formula::math::Vec3;

let r = Vec3::new(7.0e6, 0.0, 0.0);
let v = Vec3::new(0.0, 7_546.0, 0.0);
let (a, e, inclination, raan, argp, nu) =
    keplerian_elements(r, v, mps_formula::celestial_data::EARTH_GM);
println!("a={a:.0} m  e={e:.4}  i={:.3} rad  RAAN={raan:.3}  argp={argp:.3}  nu={nu:.3}",
        inclination);"##;

/// Gravitation and celestial mechanics chapter.
pub fn GravitationTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-gravitation", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("grav-tag") } }
                    h1 { class: "page-title", { t!("grav-title") } }
                    p { class: "page-desc", { t!("grav-desc") } }
                }
                div { class: "page-index", "T·61" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("grav-s1-title") } }
                p { class: "p-lead", { t!("grav-s1-p1") } }
                p { class: "p-muted", { t!("grav-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("grav-s2-title") } }
                p { class: "p-lead", { t!("grav-s2-p1") } }
                p { class: "p-muted", { t!("grav-s2-p2") } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(GRAV_ELEMENTS_RS) } } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("grav-s3-title") } }
                p { class: "p-lead", { t!("grav-s3-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(GRAV_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(GRAV_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(GRAV_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("grav-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("grav-s4-title") } }
                p { class: "p-lead", { t!("grav-s4-p1") } }
            }
        }
    }
}
