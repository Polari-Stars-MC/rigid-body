use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, never in an `rsx!` literal: a
// literal inside `rsx!` is parsed as a format string, so the braces in C or
// Java would start an interpolation. Interpolating the constant renders it
// verbatim.

const TJ_S2_C: &str = r##"/* ⟦发射状态和环境：2 kg、0.05 m^2、Cd 0.47、Cl 0.30。|Launch state and environment: 2 kg, 0.05 m^2, Cd 0.47, Cl 0.30.⟧ */
struct TrajectoryState launch = { { 0.0, 0.0, 0.0 }, { 30.0, 40.0, 0.0 } };
struct TrajectoryEnvironment env = {
    .gravity          = { 0.0, -9.81, 0.0 },
    .flow_velocity    = { 0.0, 0.0, 0.0 },
    .mass             = 2.0,
    .reference_area   = 0.05,
    .density          = 1.225,
    .drag_coefficient = 0.47,
    .lift_coefficient = 0.30,
    .lift_direction   = { 0.0, 0.0, 1.0 },
};

struct TrajectoryForceReport report;
if (!trajectory_estimate_forces(launch, env, &report)._0)
    return 1;                 /* ⟦非有限输入、mass <= 0、area/rho/Cd/Cl < 0|non-finite input, mass <= 0, area/rho/Cd/Cl < 0⟧ */

/* ⟦report.gravity_force  (0.00, -19.62, 0.00) N|report.gravity_force  (0.00, -19.62, 0.00) N⟧
   ⟦report.drag_force     (-21.59, -28.79, 0.00) N|report.drag_force     (-21.59, -28.79, 0.00) N⟧
   ⟦report.lift_force     (0.00, 0.00, 22.97) N|report.lift_force     (0.00, 0.00, 22.97) N⟧
   ⟦report.total_force    (-21.59, -48.41, 22.97) N|report.total_force    (-21.59, -48.41, 22.97) N⟧
   ⟦report.acceleration   (-10.80, -24.20, 11.48) m/s^2|report.acceleration   (-10.80, -24.20, 11.48) m/s^2⟧ */"##;

const TJ_S3_C: &str = r##"/* ⟦面积为 0 是文档记载的关闭阻力和升力的开关。|Area 0 is the documented switch that turns drag and lift off.⟧ */
struct TrajectoryEnvironment vacuum = env;
vacuum.reference_area = 0.0;

struct TrajectoryState vacuum_step, drag_step;
struct TrajectoryForceReport step_report;

/* ⟦v' = v + a * 0.5, p' = p + v' * 0.5；dt 必须位于 (0, 10] s 内。|v' = v + a * 0.5, p' = p + v' * 0.5; dt must lie in (0, 10] s.⟧ */
if (!trajectory_integrate_step(launch, vacuum, 0.5, &vacuum_step, &step_report)._0)
    return 1;
/* ⟦vacuum_step.velocity (30.00, 35.10, 0.00) m/s|vacuum_step.velocity (30.00, 35.10, 0.00) m/s⟧
   ⟦vacuum_step.position (15.00, 17.55, 0.00) m|vacuum_step.position (15.00, 17.55, 0.00) m⟧ */

/* ⟦开启空气后的同一步。|The same step with the air on.⟧ */
if (!trajectory_integrate_step(launch, env, 0.5, &drag_step, &step_report)._0)
    return 1;
/* ⟦drag_step.velocity (24.60, 27.90, 5.74) m/s|drag_step.velocity (24.60, 27.90, 5.74) m/s⟧
   ⟦drag_step.position (12.30, 13.95, 2.87) m|drag_step.position (12.30, 13.95, 2.87) m⟧ */"##;

const TJ_S4_C: &str = r##"/* ⟦滑翔质点：200 m/s，gamma = -5 deg，h = 10 km，beta = 366.2。|A gliding point mass: 200 m/s, gamma = -5 deg, h = 10 km, beta = 366.2.⟧ */
struct TrajectoryGlideState glide = { 200.0, -0.0872665, 10000.0, 0.0 };
struct TrajectoryGlideEnvironment air = {
    .gravity               = 9.80665,
    .planet_radius         = 6378136.3,
    .ballistic_coefficient = 366.2,
    .lift_to_drag          = 0.5,
    .bank_angle            = 0.0,
    .reference_density     = 1.225,
    .scale_height          = 8500.0,
};

struct TrajectoryGlideReport d;
if (!trajectory_glide_estimate(glide, air, &d)._0)
    return 1;                 /* ⟦g、行星半径、beta 和 H 必须为正|g, planet radius, beta and H must be positive⟧ */
/* ⟦d.density 0.37775 kg/m^3    d.drag_acceleration 20.63 m/s^2|d.density 0.37775 kg/m^3    d.drag_acceleration 20.63 m/s^2⟧
   ⟦d.speed_dot -19.78 m/s^2    d.flight_path_angle_dot +0.00291 rad/s|d.speed_dot -19.78 m/s^2    d.flight_path_angle_dot +0.00291 rad/s⟧
   ⟦d.altitude_dot -17.43 m/s   d.downrange_dot 198.93 m/s|d.altitude_dot -17.43 m/s   d.downrange_dot 198.93 m/s⟧ */

/* ⟦RK4：求值 k1..k4，然后状态按和的 dt/6 推进。|RK4: k1..k4 are evaluated, then the state advances by dt/6 of the sum.⟧ */
struct TrajectoryGlideState next;
if (!trajectory_glide_integrate_step(glide, air, 1.0, &next, &d)._0)
    return 1;                 /* ⟦d 是 k1，即输入状态处的报告|d is k1, the report at the input state⟧ */"##;

const TJ_S5_C: &str = r##"/* ⟦世界本身没有重力：环境是唯一的来源。|The world has no gravity of its own: the environment is the only source.⟧ */
struct WorldHandle *world = world_create((struct Vec3){ 0.0, 0.0, 0.0 });
struct RigidBodyBuilderHandle *b = rigid_body_builder_create(0);  /* ⟦0 = 动态|0 = dynamic⟧ */
rigid_body_builder_set_additional_mass(b, 2.0);
rigid_body_builder_set_translation(b, launch.position);
rigid_body_builder_set_linvel(b, launch.velocity);
RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(b));

/* ⟦第一步把构建器的附加质量并入刚体。|The first step folds the builder's additional mass into the body.⟧ */
world_step(world, 0.001);
rigid_body_set_translation(world, body, launch.position, Bool_TRUE);
rigid_body_set_linvel(world, body, launch.velocity, Bool_TRUE);

struct TrajectoryForceReport applied;
if (!trajectory_apply_forces_to_body(world, body, env, Bool_FALSE, &applied)._0)
    return 1;                 /* ⟦刚体状态 == launch，因此 applied == estimate|body state == launch, so applied == estimate⟧ */

world_step(world, 0.5);       /* ⟦该力仅作用于这一步|the force acts for this step only⟧ */
struct Vec3 p, v;
rigid_body_get_translation_out(world, body, &p);
rigid_body_get_linvel_out(world, body, &v);
/* ⟦v = (24.602, 27.898, 5.742) m/s, p = (12.301, 13.949, 2.871) m|v = (24.602, 27.898, 5.742) m/s, p = (12.301, 13.949, 2.871) m⟧ */"##;

const TJ_MAIN_C: &str = r##"/* ⟦trajectory.c - 估算、积分，然后在真实刚体上飞行同一状态。|trajectory.c - estimate, integrate, then fly the same state on a real body.⟧
   ⟦构建：cc trajectory.c -lm -l:libmps.so   （mps-jni / mps-ffm 动态库）|Build: cc trajectory.c -lm -l:libmps.so   (the mps-jni / mps-ffm cdylib)⟧ */
#include "rigid_body.h"
#include <math.h>
#include <stdio.h>

#define MASS 2.0
#define AREA 0.05
#define CD   0.47
#define CL   0.30
#define DT   0.5

static struct Vec3 v3(double x, double y, double z) {
    struct Vec3 v = { x, y, z };
    return v;
}

static int equal3(struct Vec3 a, struct Vec3 b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

static int near3(struct Vec3 a, struct Vec3 b, double eps) {
    return fabs(a.x - b.x) <= eps && fabs(a.y - b.y) <= eps && fabs(a.z - b.z) <= eps;
}

int main(void) {
    struct TrajectoryState launch = { { 0.0, 0.0, 0.0 }, { 30.0, 40.0, 0.0 } };
    struct TrajectoryEnvironment env = {
        .gravity = { 0.0, -9.81, 0.0 }, .flow_velocity = { 0.0, 0.0, 0.0 },
        .mass = MASS, .reference_area = AREA, .density = 1.225,
        .drag_coefficient = CD, .lift_coefficient = CL,
        .lift_direction = { 0.0, 0.0, 1.0 },
    };
    struct TrajectoryEnvironment vacuum = env;
    vacuum.reference_area = 0.0;

    /* ⟦1. 发射点处的力。|1. The forces at the launch point.⟧ */
    struct TrajectoryForceReport est;
    if (!trajectory_estimate_forces(launch, env, &est)._0) return 1;
    printf("estimate: drag (%.2f %.2f %.2f) N\n",
           est.drag_force.x, est.drag_force.y, est.drag_force.z);
    printf("          total (%.2f %.2f %.2f) N a (%.2f %.2f %.2f) m/s^2\n",
           est.total_force.x, est.total_force.y, est.total_force.z,
           est.acceleration.x, est.acceleration.y, est.acceleration.z);

    /* ⟦2. 真空中的一步（解析）和空气中的一步（同一估算器）。|2. One step in vacuum (analytic) and one with air (same estimator).⟧ */
    struct TrajectoryState vacuum_step, drag_step;
    struct TrajectoryForceReport step_report;
    if (!trajectory_integrate_step(launch, vacuum, DT, &vacuum_step, &step_report)._0)
        return 1;
    printf("vacuum:   v (%.2f %.2f %.2f) p (%.2f %.2f %.2f)\n",
           vacuum_step.velocity.x, vacuum_step.velocity.y, vacuum_step.velocity.z,
           vacuum_step.position.x, vacuum_step.position.y, vacuum_step.position.z);
    if (!trajectory_integrate_step(launch, env, DT, &drag_step, &step_report)._0)
        return 1;
    printf("with air: v (%.2f %.2f %.2f) p (%.2f %.2f %.2f)\n",
           drag_step.velocity.x, drag_step.velocity.y, drag_step.velocity.z,
           drag_step.position.x, drag_step.position.y, drag_step.position.z);

    /* ⟦3. 在刚体上施加同一环境；世界保持零重力。|3. The same environment on a body; the world keeps zero gravity.⟧ */
    struct WorldHandle *world = world_create(v3(0.0, 0.0, 0.0));
    if (world == NULL) return 1;
    struct RigidBodyBuilderHandle *b = rigid_body_builder_create(0);
    rigid_body_builder_set_additional_mass(b, MASS);
    rigid_body_builder_set_translation(b, launch.position);
    rigid_body_builder_set_linvel(b, launch.velocity);
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(b));
    if (body == 0) return 1;

    /* ⟦第一步把构建器的附加质量并入刚体。|The first step folds the builder's additional mass into the body.⟧ */
    world_step(world, 0.001);
    rigid_body_set_translation(world, body, launch.position, Bool_TRUE);
    rigid_body_set_linvel(world, body, launch.velocity, Bool_TRUE);
    printf("body mass %.3f kg\n", rigid_body_get_mass(world, body));

    struct TrajectoryForceReport applied;
    if (!trajectory_apply_forces_to_body(world, body, env, Bool_FALSE, &applied)._0)
        return 1;
    printf("report equal: %s\n",
           equal3(est.total_force, applied.total_force) ? "yes" : "no");

    world_step(world, DT);        /* ⟦该力在步进结束时清除|the force is cleared at the end of the step⟧ */
    struct Vec3 p, v;
    rigid_body_get_translation_out(world, body, &p);
    rigid_body_get_linvel_out(world, body, &v);
    printf("engine:   v (%.3f %.3f %.3f) p (%.3f %.3f %.3f)\n",
           v.x, v.y, v.z, p.x, p.y, p.z);
    printf("step twin:v (%.3f %.3f %.3f) p (%.3f %.3f %.3f)\n",
           drag_step.velocity.x, drag_step.velocity.y, drag_step.velocity.z,
           drag_step.position.x, drag_step.position.y, drag_step.position.z);
    printf("agreement: %s, errors %u\n",
           near3(v, drag_step.velocity, 1e-9) && near3(p, drag_step.position, 1e-9)
               ? "yes" : "no",
           last_error_code());

    world_destroy(world);
    return 0;
}"##;

const TJ_MAIN_JNI: &str = r##"// ⟦TrajectoryJni.java - 施加侧的对应实现；四个公式入口没有 JNI API。|TrajectoryJni.java - the apply twin; the four formula entries have no JNI API.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

// ⟦MPSNative.java 这样声明唯一的轨迹入口：|MPSNative.java declares the one trajectory entry like this:⟧
// ⟦public static native boolean trajectoryApplyForcesToBody(|public static native boolean trajectoryApplyForcesToBody(⟧
//     ⟦long world, long body,|long world, long body,⟧
//     ⟦double gravityX, double gravityY, double gravityZ,|double gravityX, double gravityY, double gravityZ,⟧
//     ⟦double flowX, double flowY, double flowZ,|double flowX, double flowY, double flowZ,⟧
//     ⟦double mass, double area, double density, double cd, double cl,|double mass, double area, double density, double cd, double cl,⟧
//     ⟦double liftX, double liftY, double liftZ,|double liftX, double liftY, double liftZ,⟧
//     ⟦int wakeUp, long outReport);|int wakeUp, long outReport);⟧

public final class TrajectoryJni {
    private static final int DYNAMIC = 0;          // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧

    public static void main(String[] args) {
        System.load(args[0]);                      // ⟦mps-jni 动态库（libmps）|the mps-jni cdylib (libmps)⟧

        long world = worldCreate(0, 0, 0);         // ⟦环境拥有重力|the environment owns gravity⟧
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetAdditionalMass(builder, 2.0);
        rigidBodyBuilderSetTranslation(builder, 0, 0, 0);
        rigidBodyBuilderSetLinvel(builder, 30, 40, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));

        worldStep(world, 0.001);                   // ⟦并入附加质量|fold the additional mass⟧
        rigidBodySetTranslation(world, body, 0, 0, 0, 1);
        rigidBodySetLinvel(world, body, 30, 40, 0, 1);

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment report = arena.allocate(120);   // ⟦五个 Vec3，15 个 double|five Vec3, 15 doubles⟧
            if (!trajectoryApplyForcesToBody(world, body,
                    0, -9.81, 0,        // ⟦gravity|gravity⟧
                    0, 0, 0,            // ⟦流速|flow velocity⟧
                    2.0, 0.05, 1.225,   // ⟦质量、参考面积、密度|mass, reference area, density⟧
                    0.47, 0.30,         // ⟦Cd, Cl|Cd, Cl⟧
                    0, 0, 1,            // ⟦升力方向|lift direction⟧
                    0, report.address())) {
                throw new IllegalStateException("apply: " + abiLastErrorCode());
            }
            // ⟦偏移：gravity 0、drag 24、lift 48、total 72、acceleration 96|offsets: gravity 0, drag 24, lift 48, total 72, acceleration 96⟧
            double fy = report.get(ValueLayout.JAVA_DOUBLE, 80L);
            System.out.printf("mass %.1f kg, total fy %.3f N%n",
                    rigidBodyGetMass(world, body), fy);
        } finally {
            worldDestroy(world);
        }
    }
}"##;

const TJ_MAIN_FFM: &str = r##"// ⟦TrajectoryFfm.java - 通过 C ABI 的同样调用，无 Java 包装。|TrajectoryFfm.java - the same calls through the C ABI, no Java wrapper.⟧
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class TrajectoryFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 =
            MemoryLayout.structLayout(JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE);
    // ⟦struct Bool 是一字节；apply/wake 参数是 JAVA_BYTE。|struct Bool is one byte; the apply/wake arguments are JAVA_BYTE.⟧
    private static final MemoryLayout ENV = MemoryLayout.structLayout(
            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,    // ⟦gravity|gravity⟧
            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,    // ⟦流速|flow velocity⟧
            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,    // ⟦质量、面积、密度|mass, area, density⟧
            JAVA_DOUBLE, JAVA_DOUBLE,                 // ⟦Cd, Cl|Cd, Cl⟧
            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE);   // ⟦升力方向|lift direction⟧

    private static MethodHandle fn(SymbolLookup lookup, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lookup.find(name).orElseThrow(), fd);
    }

    public static void main(String[] args) throws Throwable {
        System.load(args[0]);                         // ⟦mps-jni 动态库|the mps-jni cdylib⟧
        SymbolLookup lookup = SymbolLookup.loaderLookup();

        // ⟦探测函数随 mps-ffm 层提供，而不是随 C 头文件提供。|The probe ships with the mps-ffm layer, not with the C header.⟧
        if ((byte) fn(lookup, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE))
                .invokeExact() == 0)
            throw new IllegalStateException("this cdylib is not FFM-capable");

        try (Arena arena = Arena.ofConfined()) {
            // ⟦零重力：struct Vec3 按值传入，环境拥有重力。|zero gravity: struct Vec3 by value, and the environment owns it.⟧
            MemorySegment p = arena.allocate(VEC3);    // ⟦发射位置 (0, 0, 0)|launch position (0, 0, 0)⟧
            MemorySegment world = (MemorySegment) fn(lookup, "world_create",
                    FunctionDescriptor.of(ADDRESS, VEC3)).invokeExact(p);
            MemorySegment builder = (MemorySegment) fn(lookup, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT)).invokeExact(0);
            fn(lookup, "rigid_body_builder_set_additional_mass",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE)).invokeExact(builder, 2.0);

            MemorySegment v = arena.allocate(VEC3);    // ⟦发射速度 (30, 40, 0)|launch velocity (30, 40, 0)⟧
            v.set(JAVA_DOUBLE, 0L, 30.0);
            v.set(JAVA_DOUBLE, 8L, 40.0);
            v.set(JAVA_DOUBLE, 16L, 0.0);
            fn(lookup, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3)).invokeExact(builder, p);
            fn(lookup, "rigid_body_builder_set_linvel",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3)).invokeExact(builder, v);

            MemorySegment mem = (MemorySegment) fn(lookup, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS)).invokeExact(builder);
            long body = (long) fn(lookup, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS)).invokeExact(world, mem);

            // ⟦预热步并入质量；然后重新摆到发射状态。|Warm-up step folds the mass in; then re-pose at the launch state.⟧
            fn(lookup, "world_step", FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE))
                    .invokeExact(world, 0.001);
            fn(lookup, "rigid_body_set_translation",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG, VEC3, JAVA_BYTE))
                    .invokeExact(world, body, p, (byte) 1);
            fn(lookup, "rigid_body_set_linvel",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG, VEC3, JAVA_BYTE))
                    .invokeExact(world, body, v, (byte) 1);

            MemorySegment env = arena.allocate(ENV);
            env.set(JAVA_DOUBLE, 8L, -9.81);           // ⟦重力 y|gravity y⟧
            env.set(JAVA_DOUBLE, 48L, 2.0);            // ⟦质量|mass⟧
            env.set(JAVA_DOUBLE, 56L, 0.05);           // ⟦参考面积|reference area⟧
            env.set(JAVA_DOUBLE, 64L, 1.225);          // ⟦密度|density⟧
            env.set(JAVA_DOUBLE, 72L, 0.47);           // ⟦Cd|Cd⟧
            env.set(JAVA_DOUBLE, 80L, 0.30);           // ⟦Cl|Cl⟧
            env.set(JAVA_DOUBLE, 104L, 1.0);           // ⟦升力方向 z|lift direction z⟧

            MemorySegment report = arena.allocate(120);
            byte ok = (byte) fn(lookup, "trajectory_apply_forces_to_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG, ENV, JAVA_BYTE, ADDRESS))
                    .invokeExact(world, body, env, (byte) 0, report);
            if (ok == 0)
                throw new IllegalStateException("apply rejected");

            // ⟦total_force 从偏移 72 开始：(fx, fy, fz) 分别是 72、80、88。|total_force starts at offset 72: (fx, fy, fz) are 72, 80, 88.⟧
            System.out.printf("total fy %.3f N%n", report.get(JAVA_DOUBLE, 80L));
            fn(lookup, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS)).invokeExact(world);
        }
    }
}"##;

const TJ_MAIN_RUST: &str = r##"// ⟦trajectory.rs - 通过 C ABI 的同一运行，无绑定层。|trajectory.rs - the same run through the C ABI, with no binding layer.⟧
// ⟦构建：rustc trajectory.rs -L target/release|Build: rustc trajectory.rs -L target/release⟧
#[repr(C)]
#[derive(Clone, Copy, Default, PartialEq)]
struct Vec3 { x: f64, y: f64, z: f64 }

// ⟦struct Bool 是一字节：非零字段为 true。|struct Bool is one byte: a non-zero field is true.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

// ⟦句柄保持不透明：只有指针值跨过此边界。|Handles stay opaque: only the pointer value crosses this boundary.⟧
#[repr(C)]
struct WorldHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyBuilderHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyMemHandle { _private: [u8; 0] }

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct TrajectoryState { position: Vec3, velocity: Vec3 }

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct TrajectoryEnvironment {
    gravity: Vec3,
    flow_velocity: Vec3,
    mass: f64,
    reference_area: f64,
    density: f64,
    drag_coefficient: f64,
    lift_coefficient: f64,
    lift_direction: Vec3,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct TrajectoryForceReport {
    gravity_force: Vec3,
    drag_force: Vec3,
    lift_force: Vec3,
    total_force: Vec3,
    acceleration: Vec3,
}

#[link(name = "mps")]
unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn world_insert_rigid_body(world: *mut WorldHandle,
                               memory_handle: *mut RigidBodyMemHandle) -> u64;
    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle,
                                          translation: Vec3);
    fn rigid_body_builder_set_linvel(builder: *mut RigidBodyBuilderHandle, linvel: Vec3);
    fn rigid_body_builder_set_additional_mass(builder: *mut RigidBodyBuilderHandle, mass: f64);
    fn rigid_body_set_translation(world: *mut WorldHandle, handle: u64,
                                  translation: Vec3, wake_up: Bool) -> Bool;
    fn rigid_body_set_linvel(world: *mut WorldHandle, handle: u64,
                             linvel: Vec3, wake_up: Bool) -> Bool;
    fn rigid_body_get_mass(world: *mut WorldHandle, handle: u64) -> f64;
    fn rigid_body_get_translation_out(world: *const WorldHandle, handle: u64,
                                      out_translation: *mut Vec3);
    fn rigid_body_get_linvel_out(world: *const WorldHandle, handle: u64,
                                 out_linvel: *mut Vec3);
    fn trajectory_estimate_forces(state: TrajectoryState, env: TrajectoryEnvironment,
                                  out_report: *mut TrajectoryForceReport) -> Bool;
    fn trajectory_integrate_step(state: TrajectoryState, env: TrajectoryEnvironment, dt: f64,
                                 out_state: *mut TrajectoryState,
                                 out_report: *mut TrajectoryForceReport) -> Bool;
    fn trajectory_apply_forces_to_body(world: *mut WorldHandle, body_handle: u64,
                                       env: TrajectoryEnvironment, wake_up: Bool,
                                       out_report: *mut TrajectoryForceReport) -> Bool;
    fn last_error_code() -> u32;
}

fn v3(x: f64, y: f64, z: f64) -> Vec3 { Vec3 { x, y, z } }

fn near3(a: Vec3, b: Vec3, eps: f64) -> bool {
    (a.x - b.x).abs() <= eps && (a.y - b.y).abs() <= eps && (a.z - b.z).abs() <= eps
}

fn main() {
    // ⟦SAFETY：world 动态库在进程生命周期内一直加载，且下面每个|SAFETY: the world cdylib is loaded for the process lifetime, and every⟧
    // ⟦句柄都来自本函数中对此世界的创建调用。|handle below comes from a create call on this world in this function.⟧
    unsafe {
        let launch = TrajectoryState { position: v3(0.0, 0.0, 0.0),
                                       velocity: v3(30.0, 40.0, 0.0) };
        let env = TrajectoryEnvironment {
            gravity: v3(0.0, -9.81, 0.0),
            flow_velocity: v3(0.0, 0.0, 0.0),
            mass: 2.0,
            reference_area: 0.05,
            density: 1.225,
            drag_coefficient: 0.47,
            lift_coefficient: 0.30,
            lift_direction: v3(0.0, 0.0, 1.0),
        };
        let vacuum = TrajectoryEnvironment { reference_area: 0.0, ..env };

        // ⟦1. 发射点处的力。|1. The forces at the launch point.⟧
        let mut est = TrajectoryForceReport::default();
        if trajectory_estimate_forces(launch, env, &mut est)._0 == 0 {
            eprintln!("estimate: {}", last_error_code());
            return;
        }
        println!("estimate: drag ({:.2} {:.2} {:.2}) N",
                 est.drag_force.x, est.drag_force.y, est.drag_force.z);
        println!("          total ({:.2} {:.2} {:.2}) N a ({:.2} {:.2} {:.2}) m/s^2",
                 est.total_force.x, est.total_force.y, est.total_force.z,
                 est.acceleration.x, est.acceleration.y, est.acceleration.z);

        // ⟦2. 真空中的一步（解析）和空气中的一步（同一估算器）。|2. One step in vacuum (analytic) and one with air (same estimator).⟧
        let (mut vacuum_step, mut drag_step) =
            (TrajectoryState::default(), TrajectoryState::default());
        let mut step_report = TrajectoryForceReport::default();
        if trajectory_integrate_step(launch, vacuum, 0.5,
                                     &mut vacuum_step, &mut step_report)._0 == 0 {
            return;
        }
        println!("vacuum:   v ({:.2} {:.2} {:.2}) p ({:.2} {:.2} {:.2})",
                 vacuum_step.velocity.x, vacuum_step.velocity.y, vacuum_step.velocity.z,
                 vacuum_step.position.x, vacuum_step.position.y, vacuum_step.position.z);
        if trajectory_integrate_step(launch, env, 0.5,
                                     &mut drag_step, &mut step_report)._0 == 0 {
            return;
        }
        println!("with air: v ({:.2} {:.2} {:.2}) p ({:.2} {:.2} {:.2})",
                 drag_step.velocity.x, drag_step.velocity.y, drag_step.velocity.z,
                 drag_step.position.x, drag_step.position.y, drag_step.position.z);

        // ⟦3. 在刚体上施加同一环境；世界保持零重力。|3. The same environment on a body; the world keeps zero gravity.⟧
        let world = world_create(v3(0.0, 0.0, 0.0));
        if world.is_null() { return; }
        let builder = rigid_body_builder_create(0);          // ⟦0 = BodyStatus_Dynamic|0 = BodyStatus_Dynamic⟧
        rigid_body_builder_set_additional_mass(builder, 2.0);
        rigid_body_builder_set_translation(builder, launch.position);
        rigid_body_builder_set_linvel(builder, launch.velocity);
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if body == 0 { world_destroy(world); return; }

        // ⟦第一步把构建器的附加质量并入刚体。|The first step folds the builder's additional mass into the body.⟧
        world_step(world, 0.001);
        rigid_body_set_translation(world, body, launch.position, Bool { _0: 1 });
        rigid_body_set_linvel(world, body, launch.velocity, Bool { _0: 1 });
        println!("body mass {:.3} kg", rigid_body_get_mass(world, body));

        let mut applied = TrajectoryForceReport::default();
        if trajectory_apply_forces_to_body(world, body, env,
                                           Bool { _0: 0 }, &mut applied)._0 == 0 {
            world_destroy(world);
            return;
        }
        println!("report equal: {}", est.total_force == applied.total_force);

        world_step(world, 0.5);                 // ⟦该力仅作用于这一步|the force acts for this step only⟧
        let (mut p, mut v) = (Vec3::default(), Vec3::default());
        rigid_body_get_translation_out(world, body, &mut p);
        rigid_body_get_linvel_out(world, body, &mut v);
        println!("engine:   v ({:.3} {:.3} {:.3}) p ({:.3} {:.3} {:.3})",
                 v.x, v.y, v.z, p.x, p.y, p.z);
        println!("step twin:v ({:.3} {:.3} {:.3}) p ({:.3} {:.3} {:.3})",
                 drag_step.velocity.x, drag_step.velocity.y, drag_step.velocity.z,
                 drag_step.position.x, drag_step.position.y, drag_step.position.z);
        println!("agreement: {}, errors {}",
                 near3(v, drag_step.velocity, 1e-9) && near3(p, drag_step.position, 1e-9),
                 last_error_code());

        world_destroy(world);
    }
}"##;

/// Trajectory estimation — one ballistic arc, one glide arc, and the same state
/// on a real body.
///
/// Prose lives in `i18n/locales/*.ftl` (`tj-*`); every C name below is the
/// generated header's (`rigid_body.h`), every Java name is the published JNI
/// surface (`MPSNative`), and every number is recomputed from the inputs shown.
pub fn TrajectoryTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-trajectory", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tj-tag") } }
                h1 { class: "page-title", { t!("tj-title") } }
                p { class: "page-desc", { t!("tj-desc") } }
            }
            div { class: "page-index", "T·43" }
        }

        // ── 1. The six entries ─────────────────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("tj-s1-title") } }
            p { class: "p-lead", { t!("tj-s1-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("tj-s1-t1-h1") } }
                        th { { t!("tj-s1-t1-h2") } }
                        th { { t!("tj-s1-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("tj-s1-t1-r1c1") } }
                            td { { t!("tj-s1-t1-r1c2") } }
                            td { { t!("tj-s1-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("tj-s1-t1-r2c1") } }
                            td { { t!("tj-s1-t1-r2c2") } }
                            td { { t!("tj-s1-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("tj-s1-t1-r3c1") } }
                            td { { t!("tj-s1-t1-r3c2") } }
                            td { { t!("tj-s1-t1-r3c3") } }
                        }
                        tr {
                            td { { t!("tj-s1-t1-r4c1") } }
                            td { { t!("tj-s1-t1-r4c2") } }
                            td { { t!("tj-s1-t1-r4c3") } }
                        }
                        tr {
                            td { { t!("tj-s1-t1-r5c1") } }
                            td { { t!("tj-s1-t1-r5c2") } }
                            td { { t!("tj-s1-t1-r5c3") } }
                        }
                        tr {
                            td { { t!("tj-s1-t1-r6c1") } }
                            td { { t!("tj-s1-t1-r6c2") } }
                            td { { t!("tj-s1-t1-r6c3") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("tj-s1-p2") } }
        }

        // ── 2. The forces at the launch point ──────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tj-s2-title") } }
            p { class: "p-lead", { t!("tj-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("tj-s2-t1-h1") } }
                        th { { t!("tj-s2-t1-h2") } }
                        th { { t!("tj-s2-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("tj-s2-t1-r1c1") } }
                            td { { t!("tj-s2-t1-r1c2") } }
                            td { { t!("tj-s2-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("tj-s2-t1-r2c1") } }
                            td { { t!("tj-s2-t1-r2c2") } }
                            td { { t!("tj-s2-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("tj-s2-t1-r3c1") } }
                            td { { t!("tj-s2-t1-r3c2") } }
                            td { { t!("tj-s2-t1-r3c3") } }
                        }
                        tr {
                            td { { t!("tj-s2-t1-r4c1") } }
                            td { { t!("tj-s2-t1-r4c2") } }
                            td { { t!("tj-s2-t1-r4c3") } }
                        }
                        tr {
                            td { { t!("tj-s2-t1-r5c1") } }
                            td { { t!("tj-s2-t1-r5c2") } }
                            td { { t!("tj-s2-t1-r5c3") } }
                        }
                        tr {
                            td { { t!("tj-s2-t1-r6c1") } }
                            td { { t!("tj-s2-t1-r6c2") } }
                            td { { t!("tj-s2-t1-r6c3") } }
                        }
                        tr {
                            td { { t!("tj-s2-t1-r7c1") } }
                            td { { t!("tj-s2-t1-r7c2") } }
                            td { { t!("tj-s2-t1-r7c3") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("tj-s2-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TJ_S2_C) } } }
            }
            p { class: "p-muted", { t!("tj-s2-p3") } }
        }

        // ── 3. One step, and the analytic parabola ─────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tj-s3-title") } }
            p { class: "p-lead", { t!("tj-s3-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("tj-s3-t1-h1") } }
                        th { { t!("tj-s3-t1-h2") } }
                        th { { t!("tj-s3-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("tj-s3-t1-r1c1") } }
                            td { { t!("tj-s3-t1-r1c2") } }
                            td { { t!("tj-s3-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("tj-s3-t1-r2c1") } }
                            td { { t!("tj-s3-t1-r2c2") } }
                            td { { t!("tj-s3-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("tj-s3-t1-r3c1") } }
                            td { { t!("tj-s3-t1-r3c2") } }
                            td { { t!("tj-s3-t1-r3c3") } }
                        }
                        tr {
                            td { { t!("tj-s3-t1-r4c1") } }
                            td { { t!("tj-s3-t1-r4c2") } }
                            td { { t!("tj-s3-t1-r4c3") } }
                        }
                        tr {
                            td { { t!("tj-s3-t1-r5c1") } }
                            td { { t!("tj-s3-t1-r5c2") } }
                            td { { t!("tj-s3-t1-r5c3") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("tj-s3-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TJ_S3_C) } } }
            }
            p { class: "p-muted", { t!("tj-s3-p3") } }
        }

        // ── 4. Glide: lift and drag in an exponential atmosphere ───────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tj-s4-title") } }
            p { class: "p-lead", { t!("tj-s4-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("tj-s4-t1-h1") } }
                        th { { t!("tj-s4-t1-h2") } }
                        th { { t!("tj-s4-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("tj-s4-t1-r1c1") } }
                            td { { t!("tj-s4-t1-r1c2") } }
                            td { { t!("tj-s4-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("tj-s4-t1-r2c1") } }
                            td { { t!("tj-s4-t1-r2c2") } }
                            td { { t!("tj-s4-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("tj-s4-t1-r3c1") } }
                            td { { t!("tj-s4-t1-r3c2") } }
                            td { { t!("tj-s4-t1-r3c3") } }
                        }
                        tr {
                            td { { t!("tj-s4-t1-r4c1") } }
                            td { { t!("tj-s4-t1-r4c2") } }
                            td { { t!("tj-s4-t1-r4c3") } }
                        }
                        tr {
                            td { { t!("tj-s4-t1-r5c1") } }
                            td { { t!("tj-s4-t1-r5c2") } }
                            td { { t!("tj-s4-t1-r5c3") } }
                        }
                        tr {
                            td { { t!("tj-s4-t1-r6c1") } }
                            td { { t!("tj-s4-t1-r6c2") } }
                            td { { t!("tj-s4-t1-r6c3") } }
                        }
                        tr {
                            td { { t!("tj-s4-t1-r7c1") } }
                            td { { t!("tj-s4-t1-r7c2") } }
                            td { { t!("tj-s4-t1-r7c3") } }
                        }
                        tr {
                            td { { t!("tj-s4-t1-r8c1") } }
                            td { { t!("tj-s4-t1-r8c2") } }
                            td { { t!("tj-s4-t1-r8c3") } }
                        }
                        tr {
                            td { { t!("tj-s4-t1-r9c1") } }
                            td { { t!("tj-s4-t1-r9c2") } }
                            td { { t!("tj-s4-t1-r9c3") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("tj-s4-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TJ_S4_C) } } }
            }
            p { class: "p-muted", { t!("tj-s4-p3") } }
        }

        // ── 5. The same state, on a real body ──────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tj-s5-title") } }
            p { class: "p-lead", { t!("tj-s5-p1") } }
            p { class: "p-muted", { t!("tj-s5-p2") } }
            div { class: "callout-note",
                p { { t!("tj-s5-p3") } }
            }
            p { class: "p-muted", { t!("tj-s5-p4") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TJ_S5_C) } } }
            }
            p { class: "p-muted", { t!("tj-s5-p5") } }
        }

        // ── 6. The complete program, four hosts ────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tj-s6-title") } }
            p { class: "p-lead", { t!("tj-s6-p1") } }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(TJ_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(TJ_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(TJ_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(TJ_MAIN_RUST) } } }
            }
            p { class: "p-muted", { t!("tj-s6-p2") } }
            p { class: "p-muted", { t!("tj-s6-p3") } }
            p { class: "p-muted", { t!("tj-s6-p4") } }
        }

        }
    }
}
