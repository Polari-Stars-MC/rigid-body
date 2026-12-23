use dioxus::prelude::*;
use dioxus_i18n::t;

const AMAT_MAIN_C: &str = r##"/* ⟦拉伸/压缩、扭转试验、弯扭组合主应力。|Tension/compression, torsion test and combined bending-torsion principal stress.⟧ */
#include <math.h>
#include <stdio.h>

#include "rigid_body.h"

enum { DYNAMIC = 0, FIXED = 1, CUBOID = 1 };
#define PI 3.141592653589793

int main(void) {
    /* ⟦低碳钢：E = 200 GPa、屈服 250 MPa、强度极限 400 MPa。|Mild steel: E = 200 GPa, yield 250 MPa, ultimate 400 MPa.⟧ */
    double strain;
    material_mechanics_hookes_law_uniaxial(250.0e6, 200.0e9, &strain);
    printf("steel E=2.000e11 yield=2.500e8 strain_yield=%.6e ultimate=4.000e8\n", strain);
    material_mechanics_hookes_law_uniaxial(150.0e6, 170.0e9, &strain);
    printf("cast iron tensile strain=%.6e\n", strain);
    material_mechanics_hookes_law_uniaxial(600.0e6, 170.0e9, &strain);
    printf("cast iron compressive strain=%.6e\n", strain);

    /* ⟦扭转：G = E/(2(1+nu))，J = pi D^4/32，T = 100 N m。|Torsion: G = E/(2(1+nu)), J = pi D^4/32, T = 100 N m.⟧ */
    double shear;
    material_mechanics_shear_modulus(200.0e9, 0.3, &shear);
    double diameter = 0.02, length = 1.0, torque = 100.0;
    double polar = PI * diameter * diameter * diameter * diameter / 32.0;
    double stiffness = shear * polar / length;
    printf("torsion G=%.4e J=%.4e K=%.1f tau=%.2e\n",
           shear, polar, stiffness, torque * (diameter / 2.0) / polar);

    /* ⟦用旋转关节的扭转弹簧测扭转角：K = GJ/L，加 T 后平衡角 = T/K。|Use the revolute joint's torsion spring: K = GJ/L; with T the angle is T/K.⟧ */
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
    RigidBodyHandleRaw pivot = world_insert_rigid_body(world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)));
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(DYNAMIC);
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool_FALSE);
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    struct ColliderBuilderHandle *collider = collider_builder_create(CUBOID, (struct Vec3){ 0.2, 0.2, 0.05 });
    collider_builder_set_density(collider, 500.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), body);
    struct JointBuilderHandle *joint_builder =
            joint_builder_create(1, (struct Vec3){ 1.0, 0.0, 0.0 }, 0.0, 0.0);
    joint_builder_set_local_anchor1(joint_builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    joint_builder_set_local_anchor2(joint_builder, (struct Vec3){ 0.0, 0.0, 0.0 });
    ImpulseJointHandleRaw joint =
            world_insert_impulse_joint(world, pivot, body, joint_builder, Bool_TRUE);
    world_joint_set_motor(world, joint, 3, 0.0, stiffness, 10.0, 1.0e6);
    rigid_body_add_torque(world, body, (struct Vec3){ torque, 0.0, 0.0 }, Bool_TRUE);
    for (int step = 0; step < 6000; step++)
        world_step(world, 1.0 / 2000.0);
    struct Quat q;
    rigid_body_get_rotation_out(world, body, &q);
    double angle = 2.0 * atan2(q.i, q.w);
    printf("torsion engine angle=%.5f rad  closed=%.5f  G_measured=%.4e\n",
           angle, torque / stiffness, (torque / angle) * length / polar);
    world_destroy(world);

    /* ⟦弯扭组合：D = 0.04 m，M = 200 N m，T = 100 N m。|Combined bending-torsion: D = 0.04 m, M = 200 N m, T = 100 N m.⟧ */
    double d = 0.04, moment = 200.0, torsion = 100.0;
    double inertia = PI * d * d * d * d / 64.0;
    double polar2 = 2.0 * inertia;
    double sigma = moment * (d / 2.0) / inertia;
    double tau = torsion * (d / 2.0) / polar2;
    double principal[3], equivalent;
    material_mechanics_principal_stresses(sigma, 0.0, 0.0, tau, 0.0, 0.0, principal);
    material_mechanics_von_mises_stress(sigma, 0.0, 0.0, tau, 0.0, 0.0, &equivalent);
    printf("combined sigma=%.3f MPa tau=%.3f MPa principal=(%.3f, %.3f, %.3f) MPa von_mises=%.3f MPa\n",
           sigma / 1.0e6, tau / 1.0e6, principal[0] / 1.0e6, principal[1] / 1.0e6,
           principal[2] / 1.0e6, equivalent / 1.0e6);
    return 0;
}"##;

const AMAT_MAIN_JNI: &str = r##"import java.lang.foreign.*;
import static java.lang.foreign.ValueLayout.*;
import static org.polaris2023.mps.MPSNative.*;

public final class AdvancedMaterials {
    static final int DYNAMIC = 0, FIXED = 1, CUBOID = 1;
    static final double PI = Math.PI;

    public static void main(String[] args) {
        try (Arena arena = Arena.ofConfined()) {
            // ⟦低碳钢与铸铁的应力-应变点。|Stress-strain points for mild steel and cast iron.⟧
            MemorySegment out = arena.allocate(8);
            materialMechanicsHookesLawUniaxial(250.0e6, 200.0e9, out.address());
            System.out.printf("steel strain_yield=%.6e%n", out.get(JAVA_DOUBLE, 0L));
            materialMechanicsHookesLawUniaxial(150.0e6, 170.0e9, out.address());
            System.out.printf("cast iron tensile strain=%.6e%n", out.get(JAVA_DOUBLE, 0L));
            materialMechanicsHookesLawUniaxial(600.0e6, 170.0e9, out.address());
            System.out.printf("cast iron compressive strain=%.6e%n", out.get(JAVA_DOUBLE, 0L));

            // ⟦扭转：G、J、K 与最大切应力。|Torsion: G, J, K and the maximum shear stress.⟧
            materialMechanicsShearModulus(200.0e9, 0.3, out.address());
            double shear = out.get(JAVA_DOUBLE, 0L);
            double diameter = 0.02, length = 1.0, torque = 100.0;
            double polar = PI * diameter * diameter * diameter * diameter / 32.0;
            double stiffness = shear * polar / length;
            System.out.printf("torsion G=%.4e J=%.4e K=%.1f tau=%.2e%n",
                    shear, polar, stiffness, torque * (diameter / 2.0) / polar);

            // ⟦用旋转关节的扭转弹簧测扭转角。|Measure the twist with the revolute joint's torsion spring.⟧
            long world = worldCreate(0.0, 0.0, 0.0);
            long pivot = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
            long builder = rigidBodyBuilderCreate(DYNAMIC);
            rigidBodyBuilderSetGravityScale(builder, 0.0);
            rigidBodyBuilderSetCanSleep(builder, 0);
            long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
            long collider = colliderBuilderCreate(CUBOID, 0.2, 0.2, 0.05);
            colliderBuilderSetDensity(collider, 500.0);
            colliderBuilderSetFriction(collider, 0.0);
            colliderBuilderSetRestitution(collider, 0.0);
            worldInsertColliderWithParent(world, colliderBuilderBuild(collider), body);
            long jointBuilder = jointBuilderCreate(1, 1.0, 0.0, 0.0, 0.0, 0.0);
            jointBuilderSetLocalAnchor1(jointBuilder, 0.0, 0.0, 0.0);
            jointBuilderSetLocalAnchor2(jointBuilder, 0.0, 0.0, 0.0);
            long joint = worldInsertImpulseJoint(world, pivot, body, jointBuilder, 1);
            worldJointSetMotor(world, joint, 3, 0.0, stiffness, 10.0, 1.0e6);
            rigidBodyAddTorque(world, body, torque, 0.0, 0.0, 1);
            for (int step = 0; step < 6000; step++) worldStep(world, 1.0 / 2000.0);
            double[] q = rigidBodyGetRotation(world, body);
            double angle = 2.0 * Math.atan2(q[0], q[3]);
            System.out.printf("torsion engine angle=%.5f rad  closed=%.5f  G_measured=%.4e%n",
                    angle, torque / stiffness, (torque / angle) * length / polar);
            worldDestroy(world);

            // ⟦弯扭组合的主应力与 von Mises 应力。|Principal and von Mises stress under combined bending-torsion.⟧
            double d = 0.04, moment = 200.0, torsion = 100.0;
            double inertia = PI * d * d * d * d / 64.0;
            double polar2 = 2.0 * inertia;
            double sigma = moment * (d / 2.0) / inertia;
            double tau = torsion * (d / 2.0) / polar2;
            MemorySegment principal = arena.allocate(24);
            MemorySegment vm = arena.allocate(8);
            materialMechanicsPrincipalStresses(sigma, 0.0, 0.0, tau, 0.0, 0.0, principal.address());
            materialMechanicsVonMisesStress(sigma, 0.0, 0.0, tau, 0.0, 0.0, vm.address());
            System.out.printf("combined sigma=%.3f MPa tau=%.3f MPa principal=(%.3f, %.3f, %.3f) MPa von_mises=%.3f MPa%n",
                    sigma / 1.0e6, tau / 1.0e6,
                    principal.get(JAVA_DOUBLE, 0L) / 1.0e6,
                    principal.get(JAVA_DOUBLE, 8L) / 1.0e6,
                    principal.get(JAVA_DOUBLE, 16L) / 1.0e6,
                    vm.get(JAVA_DOUBLE, 0L) / 1.0e6);
        }
    }
}"##;

const AMAT_MAIN_RUST: &str = r##"// ⟦拉伸/压缩、扭转试验、弯扭组合主应力。|Tension/compression, torsion test and combined bending-torsion principal stress.⟧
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
    rigid_body_builder_set_can_sleep, rigid_body_builder_set_gravity_scale,
    rigid_body_get_rotation_out, world_insert_rigid_body,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};
use mps_formula::material_mechanics::{
    hookes_law_uniaxial, principal_stresses, shear_modulus, von_mises_stress,
};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn main() {
    // ⟦低碳钢与铸铁：弹性段的应力-应变点。|Mild steel and cast iron: stress-strain points in the elastic range.⟧
    let steel_strain = hookes_law_uniaxial(250.0e6, 200.0e9).expect("positive modulus");
    println!("steel E=2.000e11 yield=2.500e8 strain_yield={steel_strain:.6e} ultimate=4.000e8");
    let cast_tension = hookes_law_uniaxial(150.0e6, 170.0e9).expect("positive modulus");
    let cast_compression = hookes_law_uniaxial(600.0e6, 170.0e9).expect("positive modulus");
    println!("cast iron tensile strain={cast_tension:.6e} compressive strain={cast_compression:.6e}");

    // ⟦扭转：G、J、K 与最大切应力。|Torsion: G, J, K and the maximum shear stress.⟧
    let shear = shear_modulus(200.0e9, 0.3).expect("valid steel");
    let (diameter, length, torque) = (0.02_f64, 1.0_f64, 100.0_f64);
    let polar = std::f64::consts::PI * diameter.powi(4) / 32.0;
    let stiffness = shear * polar / length;
    println!(
        "torsion G={shear:.4e} J={polar:.4e} K={stiffness:.1} tau={:.2e}",
        torque * (diameter / 2.0) / polar
    );

    // ⟦用旋转关节的扭转弹簧测扭转角。|Measure the twist with the revolute joint's torsion spring.⟧
    let world = world_create(v(0.0, 0.0, 0.0));
    let pivot = world_insert_rigid_body(world, rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)));
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_gravity_scale(builder, 0.0);
    rigid_body_builder_set_can_sleep(builder, Bool::FALSE);
    let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    let collider = collider_builder_create(1, v(0.2, 0.2, 0.05));
    collider_builder_set_density(collider, 500.0);
    collider_builder_set_friction(collider, 0.0);
    collider_builder_set_restitution(collider, 0.0);
    world_insert_collider_with_parent(world, collider_builder_build(collider), body);
    let joint = joint_builder_create(1, v(1.0, 0.0, 0.0), 0.0, 0.0);
    joint_builder_set_local_anchor1(joint, v(0.0, 0.0, 0.0));
    joint_builder_set_local_anchor2(joint, v(0.0, 0.0, 0.0));
    let handle = world_insert_impulse_joint(world, pivot, body, joint, Bool::TRUE);
    world_joint_set_motor(world, handle, 3, 0.0, stiffness, 10.0, 1.0e6);
    rigid_body_add_torque(world, body, v(torque, 0.0, 0.0), Bool::TRUE);
    for _ in 0..6000 {
        world_step(world, 1.0 / 2000.0);
    }
    let mut q = Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 };
    rigid_body_get_rotation_out(world, body, &mut q);
    let angle = 2.0 * q.i.atan2(q.w);
    println!(
        "torsion engine angle={angle:.5} rad  closed={:.5}  G_measured={:.4e}",
        torque / stiffness,
        (torque / angle) * length / polar
    );
    world_destroy(world);

    // ⟦弯扭组合：D = 0.04 m、M = 200 N m、T = 100 N m。|Combined bending-torsion: D = 0.04 m, M = 200 N m, T = 100 N m.⟧
    let d = 0.04_f64;
    let inertia = std::f64::consts::PI * d.powi(4) / 64.0;
    let sigma = 200.0 * (d / 2.0) / inertia;
    let tau = 100.0 * (d / 2.0) / (2.0 * inertia);
    let (s1, s2, s3) = principal_stresses(sigma, 0.0, 0.0, tau, 0.0, 0.0).expect("finite stress");
    let vm = von_mises_stress(sigma, 0.0, 0.0, tau, 0.0, 0.0).expect("finite stress");
    println!(
        "combined sigma={:.3} MPa tau={:.3} MPa principal=({:.3}, {:.3}, {:.3}) MPa von_mises={:.3} MPa",
        sigma / 1.0e6,
        tau / 1.0e6,
        s1 / 1.0e6,
        s2 / 1.0e6,
        s3 / 1.0e6,
        vm / 1.0e6
    );
}"##;

/// Advanced materials chapter.
pub fn AdvancedMaterialsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-advanced-materials", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("amat-tag") } }
                    h1 { class: "page-title", { t!("amat-title") } }
                    p { class: "page-desc", { t!("amat-desc") } }
                }
                div { class: "page-index", "T·69" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("amat-s1-title") } }
                p { class: "p-lead", { t!("amat-s1-p1") } }
                p { class: "p-muted", { t!("amat-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("amat-s2-title") } }
                p { class: "p-lead", { t!("amat-s2-p1") } }
                p { class: "p-muted", { t!("amat-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("amat-s3-title") } }
                p { class: "p-lead", { t!("amat-s3-p1") } }
                p { class: "p-muted", { t!("amat-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("amat-s4-title") } }
                p { class: "p-lead", { t!("amat-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(AMAT_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(AMAT_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(AMAT_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("amat-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("amat-s5-title") } }
                p { class: "p-lead", { t!("amat-s5-p1") } }
            }
        }
    }
}
