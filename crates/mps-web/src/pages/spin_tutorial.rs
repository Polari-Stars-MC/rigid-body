use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so the braces in C, Java
// and C comments would start an interpolation. Interpolating the constant as an
// expression renders the text verbatim.

const SPIN_C: &str = r##"#include <stdio.h>
#include "cosmos.h"

#define SAT_MASS   500.0
#define SAT_RADIUS 2.0
/* ⟦satellite_builder 推导出一个标量惯量，2/5 m r^2 = 0.4 * 500 * 2^2 =|satellite_builder derives one scalar inertia, 2/5 m r^2 = 0.4 * 500 * 2^2 =⟧
   ⟦800 kg*m^2，并将其应用于刚体的全部三个轴。|800 kg*m^2, and applies it to all three body axes.⟧ */
#define DT         0.25

struct CosmosWorld *world = cosmos_world_create(DT, 8, 1, 2, 1, 0.0);   /* ⟦2 = Yoshida4|2 = Yoshida4⟧ */
struct CosmosRigidBodyBuilder *b =
    cosmos_satellite_builder(SAT_MASS, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, SAT_RADIUS);
uint64_t sat = cosmos_world_insert_body(world, b);       /* ⟦builder 的所有权转移|builder ownership transfers⟧ */

/* ⟦世界坐标轴，rad/s，替换整个向量：绕 +z 的 1 rad/s 是|World axes, rad/s, replaces the whole vector: 1 rad/s about +z is⟧
   ⟦800 kg*m^2/s 的角动量，每 6.2832 s 转一圈。|800 kg*m^2/s of angular momentum, one turn every 6.2832 s.⟧ */
uint32_t rc = cosmos_body_set_angvel(world, sat, 0.0, 0.0, 1.0);
if (rc != ERR_OK) return 1;            /* ⟦1 空世界，2 非有限值，3 未知句柄|1 null world, 2 non-finite, 3 unknown handle⟧ */

/* ⟦读回四步。|Read it back for four steps.⟧ */
struct Vec3 w;
for (int i = 0; i < 4; ++i) {
    cosmos_world_step(world, DT);
    if (cosmos_body_angvel_out(world, sat, &w) != 1) return 1;
    printf("t %.2f s  w %.6f %.6f %.6f\n", DT * (i + 1), w.x, w.y, w.z);
}
/* ⟦四行完全相同，0.000000 0.000000 1.000000：没有力矩到达刚体，|Four identical lines, 0.000000 0.000000 1.000000: no torque reaches the body,⟧
   ⟦而标量惯量让自转轴停留在设置器放置的位置。|and a scalar inertia leaves the spin axis where the setter put it.⟧ */"##;

const DAMP_C: &str = r##"#include <math.h>

/* ⟦构建阶段：该速率是刚体定义的一部分，因此必须在插入之前设置。|Builder time: the rate is part of the body definition, so it is set before insertion.⟧
   ⟦SAT_MASS 和 SAT_RADIUS 来自上面的代码片段。|SAT_MASS and SAT_RADIUS are the ones from the snippet above.⟧ */
struct CosmosRigidBodyBuilder *b =
    cosmos_satellite_builder(SAT_MASS, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, SAT_RADIUS);
cosmos_builder_set_angular_damping(b, 0.1);          /* ⟦1/s，必须有限且 >= 0|1/s, must be finite and >= 0⟧ */
uint64_t sat = cosmos_world_insert_body(world, b);   /* ⟦所有权在此转移|ownership transfers here⟧ */

/* ⟦该步隐式应用它：w /= (1 + dt * rate)，所以 1.0 rad/s 变成|The step applies it implicitly: w /= (1 + dt * rate), so 1.0 rad/s becomes⟧
   ⟦一个 0.25 s 步之后为 0.975610，自转从不穿过零。|0.975610 after one 0.25 s step and the spin never crosses zero.⟧ */
struct Vec3 w;
for (int i = 0; i < 3; ++i) {
    cosmos_world_step(world, DT);
    cosmos_body_angvel_out(world, sat, &w);
    printf("t %.2f s  |w| %.6f\n", DT * (i + 1),
           sqrt(w.x * w.x + w.y * w.y + w.z * w.z));   /* ⟦0.975610 0.951814 0.928599|0.975610 0.951814 0.928599⟧ */
}"##;

const KICK_C: &str = r##"/* ⟦质心处的瞬时角冲量，N*m*s：w += I^-1 * impulse。|An instantaneous angular impulse at the centre of mass, N*m*s: w += I^-1 * impulse.⟧ */
uint32_t rc = cosmos_body_add_torque_impulse(world, sat, 0.0, 0.0, 400.0);
if (rc != ERR_OK) return 1;                          /* ⟦400 / 800 = +0.5 rad/s|400 / 800 = +0.5 rad/s⟧ */

struct Vec3 w;
cosmos_body_angvel_out(world, sat, &w);
printf("w %.3f %.3f %.3f rad/s\n", w.x, w.y, w.z);   /* ⟦从 1 rad/s 开始得到 0.000 0.000 1.500|0.000 0.000 1.500 from a 1 rad/s start⟧ */

/* ⟦命令环的命令 1 是连续形式：以 N*m 为单位的力矩，按刚体缓存，|The ring's command 1 is the continuous form: a torque in N*m, cached per body, and⟧
   ⟦该步把它变成 I^-1 * torque * dt。|the step turns it into I^-1 * torque * dt.⟧ */"##;

const RING_JAVA: &str = r##"// ⟦MPSNative 发布了 builder 设置器和 arena，但没有 cosmos 自转入口，|MPSNative publishes the builder setter and the arena, but no cosmos spin entry,⟧
// ⟦所以 Java 宿主自行写入命令环。|so a Java host writes the command ring itself.⟧
long world = cosmosWorldCreate(0.25, 8, 1, 2, 1, 0.0);          // ⟦2 = Yoshida4|2 = Yoshida4⟧
long b = cosmosSatelliteBuilder(500.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 2.0);
cosmosBuilderSetAngularDamping(b, 0.0);                        // ⟦消旋由指令控制|the despin is commanded⟧
long sat = cosmosWorldInsertBody(world, b);

MemorySegment outAddr = arena.allocate(8), outSize = arena.allocate(8);
if (!cosmosWorldCreateSharedArena(world, 1024, 64, outAddr.address(), outSize.address()))
    throw new IllegalStateException("arena: " + abiLastErrorCode());
MemorySegment a = MemorySegment.ofAddress(outAddr.get(ValueLayout.JAVA_LONG, 0))
        .reinterpret(outSize.get(ValueLayout.JAVA_LONG, 0));

a.set(ValueLayout.JAVA_INT, 12, 3 << 16);          // ⟦flags 第 16..31 位：命令协议 3|flags bits 16..31: command protocol 3⟧
long slot = a.get(ValueLayout.JAVA_LONG, 96);      // ⟦OFF_CMD_RING，且槽 0 空闲|OFF_CMD_RING, and slot 0 is free⟧
a.set(ValueLayout.JAVA_INT, slot, 14);             // ⟦14 = SetAngularVelocity，rad/s|14 = SetAngularVelocity, rad/s⟧
a.set(ValueLayout.JAVA_INT, slot + 4, 0);          // ⟦刚体索引，不是句柄|body index, not a handle⟧
a.set(ValueLayout.JAVA_DOUBLE, slot + 8, 0.0);     // ⟦a0..a2 = 自转向量|a0..a2 = the spin vector⟧
a.set(ValueLayout.JAVA_DOUBLE, slot + 16, 0.0);
a.set(ValueLayout.JAVA_DOUBLE, slot + 24, 1.0);
a.set(ValueLayout.JAVA_INT, 44, 1);                // ⟦OFF_CMD_WRITE：发布一条命令|OFF_CMD_WRITE: publish one command⟧
cosmosWorldStep(world, 0.25);                      // ⟦在该步开始时排空|drained at the start of the step⟧

// ⟦读回：arena 中索引 0 的刚体槽在 8..80 处携带 pos/vel/angvel，所以|Read-back: the arena body slot of index 0 carries pos/vel/angvel at 8..80, so the⟧
// ⟦自转的 z 分量位于 128 + 0 * 256 + 56，从不经过 JNI 调用。|spin's z component is at 128 + 0 * 256 + 56 and never crosses a JNI call.⟧
double wz = a.get(ValueLayout.JAVA_DOUBLE, 128 + 56);
int rejected = a.get(ValueLayout.JAVA_INT, 124);   // ⟦OFF_CMD_REJECTED，此步之后为 0|OFF_CMD_REJECTED, 0 after this step⟧
System.out.printf("wz %.3f rad/s, rejected %d%n", wz, rejected);"##;

const SCENE_C: &str = r##"#include <math.h>
#include <stdio.h>
#include "cosmos.h"

/* ⟦视轴是刚体 +z，自转轴也是同一轴，所以目标保持在|The boresight is body +z and the spin axis is that same axis, so the target stays⟧
   ⟦其上，同时自转被指令降低。|on it while the spin is commanded down.⟧ */
#define SAT_MASS   500.0
#define SAT_RADIUS 2.0
#define I_AXIS     (0.4 * SAT_MASS * SAT_RADIUS * SAT_RADIUS)   /* ⟦800 kg*m^2|800 kg*m^2⟧ */
#define DT         0.25
#define SPIN       1.0        /* ⟦rad/s，绕视轴|rad/s, about the boresight⟧ */
#define GAIN       0.5        /* ⟦1/s，消旋环|1/s, the despin loop⟧ */
#define STEPS      65

int main(void) {
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 1, 2, 1, 0.0);
    struct CosmosRigidBodyBuilder *b =
        cosmos_satellite_builder(SAT_MASS, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, SAT_RADIUS);
    cosmos_builder_set_angular_damping(b, 0.0);        /* ⟦消旋由指令控制，而不是衰减|the despin is commanded, not decayed⟧ */
    uint64_t sat = cosmos_world_insert_body(world, b);

    /* ⟦捕获：自转轴就是视轴，所以加速自转不会让目标移动。|Acquire: the spin axis is the boresight, so spinning it up moves the target nowhere.⟧ */
    if (cosmos_body_set_angvel(world, sat, 0.0, 0.0, SPIN) != ERR_OK) return 1;

    for (int step = 0; step < STEPS; ++step) {
        struct Vec3 w;
        if (cosmos_body_angvel_out(world, sat, &w) != 1) return 1;
        double speed = sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
        if (speed > 0.0) {
            /* ⟦减去测量得到的自转：冲量没有偏离自转轴的分量，|Minus the measured spin: the impulse has no component off the spin axis,⟧
               ⟦所以角动量保持方向，视轴保持指向目标。|so the angular momentum keeps its direction and the boresight keeps the target.⟧ */
            double k = I_AXIS * GAIN * DT;             /* ⟦800 * 0.5 * 0.25 = 100 N*m*s 每 rad/s|800 * 0.5 * 0.25 = 100 N*m*s per rad/s⟧ */
            if (cosmos_body_add_torque_impulse(world, sat, -k * w.x, -k * w.y, -k * w.z) != ERR_OK)
                return 1;
        }
        if (cosmos_world_step(world, DT) < 0) return 1;   /* ⟦< 0 = 该步被跳过|< 0 = the step was skipped⟧ */

        if (step % 10 == 0 || step == STEPS - 1) {
            uint64_t handles[1];
            double poses[7];
            if (cosmos_world_dynamic_body_snapshot(world, handles, poses, 1) != 1) return 1;
            /* ⟦四元数 i, j, k, w：旋转的第三列就是视轴。|Quaternion i, j, k, w: the third column of the rotation is the boresight.⟧ */
            double x = poses[3], y = poses[4];
            double bz = 1.0 - 2.0 * (x * x + y * y);
            double error = acos(fmin(1.0, fmax(-1.0, bz))) * 180.0 / 3.141592653589793;
            printf("step %2d  |w| %.6f rad/s  pointing error %.4f deg\n", step, speed, error);
        }
    }

    cosmos_world_destroy(world);
    return 0;
}"##;

const SCENE_OUT: &str = r##"step  0  |w| 1.000000 rad/s  pointing error 0.0000 deg
step 10  |w| 0.263076 rad/s  pointing error 0.0000 deg
step 20  |w| 0.069209 rad/s  pointing error 0.0000 deg
step 30  |w| 0.018207 rad/s  pointing error 0.0000 deg
step 40  |w| 0.004790 rad/s  pointing error 0.0000 deg
step 50  |w| 0.001260 rad/s  pointing error 0.0000 deg
step 60  |w| 0.000332 rad/s  pointing error 0.0000 deg
step 64  |w| 0.000194 rad/s  pointing error 0.0000 deg"##;

const SCENE_FFM: &str = r##"// ⟦SpinFfm.java —— 没有绑定层的同样消旋环：每个 cosmos|SpinFfm.java -- the same despin loop with no binding layer: every cosmos⟧
// ⟦入口都按 C 名称查找，struct Vec3 是连续三个 f64。|entry is looked up by its C name, and struct Vec3 is three f64 in a row.⟧
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class SpinFfm {
    static final Linker LINKER = Linker.nativeLinker();
    static final MemoryLayout VEC3  = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout SEVEN = MemoryLayout.sequenceLayout(7, JAVA_DOUBLE);
    static final MemoryLayout BOOL  = MemoryLayout.structLayout(JAVA_BYTE);   // ⟦struct Bool|struct Bool⟧

    static final double SAT_MASS   = 500.0;
    static final double SAT_RADIUS = 2.0;
    static final double I_AXIS     = 0.4 * SAT_MASS * SAT_RADIUS * SAT_RADIUS;  // ⟦800 kg*m^2|800 kg*m^2⟧
    static final double DT         = 0.25;
    static final double SPIN       = 1.0;     // ⟦rad/s，绕视轴|rad/s, about the boresight⟧
    static final double GAIN       = 0.5;     // ⟦1/s，消旋环|1/s, the despin loop⟧
    static final int    STEPS      = 65;

    static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor descriptor) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), descriptor);
    }

    public static void main(String[] args) throws Throwable {
        String probeLib = args[0];                  // ⟦mps_ffm.dll / libmps_ffm.so|mps_ffm.dll / libmps_ffm.so⟧
        String worldLib = args[1];                  // ⟦mps-jni 的 cdylib：mps.dll / libmps.so|the mps-jni cdylib: mps.dll / libmps.so⟧

        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
            SymbolLookup lib   = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

            // ⟦先探测：struct Bool 占一个字节，所以探测调用返回一个组|Probe first: struct Bool is one byte, so a probe call returns a group⟧
            // ⟦布局，并且句柄以 arena 作为第一个参数。|layout and the handle takes the arena as its first argument.⟧
            MethodHandle supportsFfm = fn(probe, "abi_supports_ffm",
                    FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle satelliteBuilder = fn(lib, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle setAngularDamping = fn(lib, "cosmos_builder_set_angular_damping",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            MethodHandle insertBody = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle setAngvel = fn(lib, "cosmos_body_set_angvel",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle angvelOut = fn(lib, "cosmos_body_angvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle addTorqueImpulse = fn(lib, "cosmos_body_add_torque_impulse",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle worldStep = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));
            MethodHandle snapshot = fn(lib, "cosmos_world_dynamic_body_snapshot",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle worldDestroy = fn(lib, "cosmos_world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));

            // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化。|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening.⟧
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(DT, 8, 1, 2, 1, 0.0);
            MemorySegment b = (MemorySegment) satelliteBuilder.invokeExact(
                    SAT_MASS, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, SAT_RADIUS);
            setAngularDamping.invokeExact(b, 0.0);   // ⟦消旋由指令控制，而不是衰减|the despin is commanded, not decayed⟧
            long sat = (long) insertBody.invokeExact(world, b);
            if (sat == 0L) throw new IllegalStateException("insert refused");   // ⟦uint64：0 = 失败|uint64: 0 = failure⟧

            // ⟦捕获：自转轴就是视轴，所以加速自转不会让目标移动。|Acquire: the spin axis is the boresight, so spinning it up moves the target nowhere.⟧
            if ((int) setAngvel.invokeExact(world, sat, 0.0, 0.0, SPIN) != 0)
                throw new IllegalStateException("set_angvel");

            MemorySegment w = arena.allocate(VEC3);
            MemorySegment handles = arena.allocate(JAVA_LONG);   // ⟦uint64_t handles[1]|uint64_t handles[1]⟧
            MemorySegment poses = arena.allocate(SEVEN);         // ⟦double poses[7]|double poses[7]⟧

            for (int step = 0; step < STEPS; step++) {
                if ((int) angvelOut.invokeExact(world, sat, w) != 1)
                    throw new IllegalStateException("angvel_out");
                double wx = w.get(C_DOUBLE, 0L);
                double wy = w.get(C_DOUBLE, 8L);
                double wz = w.get(C_DOUBLE, 16L);
                double speed = Math.sqrt(wx * wx + wy * wy + wz * wz);
                if (speed > 0.0) {
                    // ⟦减去测量得到的自转：800 * 0.5 * 0.25 = 100 N*m*s 每 rad/s。|Minus the measured spin: 800 * 0.5 * 0.25 = 100 N*m*s per rad/s.⟧
                    double k = I_AXIS * GAIN * DT;
                    if ((int) addTorqueImpulse.invokeExact(world, sat,
                            -k * wx, -k * wy, -k * wz) != 0)
                        throw new IllegalStateException("add_torque_impulse");
                }
                if ((int) worldStep.invokeExact(world, DT) < 0)
                    throw new IllegalStateException("step rejected");   // ⟦< 0 = 被跳过|< 0 = skipped⟧

                if (step % 10 == 0 || step == STEPS - 1) {
                    if ((int) snapshot.invokeExact(world, handles, poses, 1) != 1)
                        throw new IllegalStateException("snapshot");
                    // ⟦四元数 i, j, k, w：旋转的第三列就是视轴。|Quaternion i, j, k, w: the third column of the rotation is the boresight.⟧
                    double qx = poses.get(C_DOUBLE, 24L);
                    double qy = poses.get(C_DOUBLE, 32L);
                    double bz = 1.0 - 2.0 * (qx * qx + qy * qy);
                    double error = Math.toDegrees(Math.acos(Math.min(1.0, Math.max(-1.0, bz))));
                    System.out.printf("step %2d  |w| %.6f rad/s  pointing error %.4f deg%n",
                            step, speed, error);
                }
            }

            worldDestroy.invokeExact(world);
        }
    }
}"##;

const SCENE_RUST: &str = r##"// ⟦spin.rs —— 以 Rust 宿主实现同样的消旋环：cosmos.h 是唯一的|spin.rs -- the same despin loop as a Rust host: cosmos.h is the only⟧
// ⟦契约，所以不透明句柄、按值传递的 Vec3 和每个入口都在|contract, so the opaque handles, the by-value Vec3 and every entry are⟧
// ⟦这里声明。|declared here.⟧
use std::f64::consts::PI;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
struct CosmosWorld {
    _private: [u8; 0],
}

#[repr(C)]
struct CosmosRigidBodyBuilder {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn cosmos_world_create(
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        orbit_integration: u32,
        verlet_substeps: u32,
        n_body_softening_sq: f64,
    ) -> *mut CosmosWorld;
    fn cosmos_satellite_builder(
        mass: f64,
        px: f64,
        py: f64,
        pz: f64,
        vx: f64,
        vy: f64,
        vz: f64,
        radius: f64,
    ) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_builder_set_angular_damping(builder: *mut CosmosRigidBodyBuilder, value: f64);
    fn cosmos_world_insert_body(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
    ) -> u64;
    fn cosmos_body_set_angvel(world: *mut CosmosWorld, body: u64, x: f64, y: f64, z: f64) -> u32;
    fn cosmos_body_angvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_body_add_torque_impulse(
        world: *mut CosmosWorld,
        body: u64,
        x: f64,
        y: f64,
        z: f64,
    ) -> u32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_world_dynamic_body_snapshot(
        world: *const CosmosWorld,
        out_handles: *mut u64,
        out_values: *mut f64,
        capacity: u32,
    ) -> u32;
    fn cosmos_world_destroy(world: *mut CosmosWorld);
}

const SAT_MASS: f64 = 500.0;
const SAT_RADIUS: f64 = 2.0;
const I_AXIS: f64 = 0.4 * SAT_MASS * SAT_RADIUS * SAT_RADIUS; // ⟦800 kg*m^2|800 kg*m^2⟧
const DT: f64 = 0.25;
const SPIN: f64 = 1.0; // ⟦rad/s，绕视轴|rad/s, about the boresight⟧
const GAIN: f64 = 0.5; // ⟦1/s，消旋环|1/s, the despin loop⟧
const STEPS: usize = 65;

fn main() {
    unsafe {
        let world = cosmos_world_create(DT, 8, 1, 2, 1, 0.0); // ⟦2 = Yoshida4|2 = Yoshida4⟧
        assert!(!world.is_null(), "world_create refused");

        let builder = cosmos_satellite_builder(
            SAT_MASS, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, SAT_RADIUS,
        );
        cosmos_builder_set_angular_damping(builder, 0.0); // ⟦消旋由指令控制|the despin is commanded⟧
        let sat = cosmos_world_insert_body(world, builder);
        assert_ne!(sat, 0, "insert refused");

        // ⟦捕获：自转轴就是视轴，所以加速自转不会让目标移动。|Acquire: the spin axis is the boresight, so spinning it up moves the target nowhere.⟧
        assert_eq!(cosmos_body_set_angvel(world, sat, 0.0, 0.0, SPIN), 0);

        let mut w = Vec3::default();
        for step in 0..STEPS {
            assert_eq!(cosmos_body_angvel_out(world, sat, &mut w), 1);
            let speed = (w.x * w.x + w.y * w.y + w.z * w.z).sqrt();
            if speed > 0.0 {
                // ⟦减去测量得到的自转：800 * 0.5 * 0.25 = 100 N*m*s 每 rad/s。|Minus the measured spin: 800 * 0.5 * 0.25 = 100 N*m*s per rad/s.⟧
                let k = I_AXIS * GAIN * DT;
                assert_eq!(
                    cosmos_body_add_torque_impulse(world, sat, -k * w.x, -k * w.y, -k * w.z),
                    0
                );
            }
            assert!(cosmos_world_step(world, DT) >= 0, "step rejected"); // ⟦< 0 = 被跳过|< 0 = skipped⟧

            if step % 10 == 0 || step == STEPS - 1 {
                let mut handles = [0u64; 1];
                let mut poses = [0f64; 7];
                assert_eq!(
                    cosmos_world_dynamic_body_snapshot(
                        world,
                        handles.as_mut_ptr(),
                        poses.as_mut_ptr(),
                        1
                    ),
                    1
                );
                // ⟦四元数 i, j, k, w：旋转的第三列就是视轴。|Quaternion i, j, k, w: the third column of the rotation is the boresight.⟧
                let qx = poses[3];
                let qy = poses[4];
                let bz = 1.0 - 2.0 * (qx * qx + qy * qy);
                let error = f64::acos(bz.min(1.0).max(-1.0)) * 180.0 / PI;
                println!("step {step:2}  |w| {speed:.6} rad/s  pointing error {error:.4} deg");
            }
        }

        cosmos_world_destroy(world);
    }
}"##;

/// Spin stabilisation and attitude control — giving a body spin, the torque-free
/// response it gets, the damping that removes it and the impulse that changes it,
/// ending in a spin-stabilised observation satellite.
///
/// Prose lives in `i18n/locales/*.ftl` (`sp-*`). Every C name is the generated
/// `cosmos.h` surface, every Java name is `MPSNative`'s published JNI entry, and
/// every number is either the header's constant or derived from the formula the
/// header states (the builder's inertia `I = 2/5 m r^2`, the impulse relation
/// `w += I^-1 * impulse`, the implicit damping `w /= 1 + dt * rate`).
pub fn SpinTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-spin", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("sp-tag") } }
                h1 { class: "page-title", { t!("sp-title") } }
                p { class: "page-desc", { t!("sp-desc") } }
            }
            div { class: "page-index", "T·30" }
        }

        // ── Intro ──────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("sp-intro") } }
        }

        // ── 1. Spin, and the torque-free response ──────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sp-s1-title") } }
            p { class: "p-lead", { t!("sp-s1-p1") } }
            p { class: "p-muted", { t!("sp-s1-p2") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("sp-s1-t1-h1") } }
                        th { { t!("sp-s1-t1-h2") } }
                        th { { t!("sp-s1-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("sp-s1-t1-r1c1") } }
                            td { { t!("sp-s1-t1-r1c2") } }
                            td { { t!("sp-s1-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("sp-s1-t1-r2c1") } }
                            td { { t!("sp-s1-t1-r2c2") } }
                            td { { t!("sp-s1-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("sp-s1-t1-r3c1") } }
                            td { { t!("sp-s1-t1-r3c2") } }
                            td { { t!("sp-s1-t1-r3c3") } }
                        }
                    }
                }
            }

            p { class: "p-muted", { t!("sp-s1-p3") } }
            p { class: "p-muted", { t!("sp-s1-p4") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SPIN_C) } } }
            }

            p { class: "p-muted", { t!("sp-s1-p5") } }
            p { class: "p-muted", { t!("sp-s1-p6") } }
            p { class: "p-muted", { t!("sp-s1-p7") } }
            p { class: "p-muted", { t!("sp-s1-p8") } }
        }

        // ── 2. Angular damping ─────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sp-s2-title") } }
            p { class: "p-lead", { t!("sp-s2-p1") } }
            p { class: "p-muted", { t!("sp-s2-p2") } }
            p { class: "p-muted", { t!("sp-s2-p3") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("sp-s2-t1-h1") } }
                        th { { t!("sp-s2-t1-h2") } }
                        th { { t!("sp-s2-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("sp-s2-t1-r1c1") } }
                            td { { t!("sp-s2-t1-r1c2") } }
                            td { { t!("sp-s2-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("sp-s2-t1-r2c1") } }
                            td { { t!("sp-s2-t1-r2c2") } }
                            td { { t!("sp-s2-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("sp-s2-t1-r3c1") } }
                            td { { t!("sp-s2-t1-r3c2") } }
                            td { { t!("sp-s2-t1-r3c3") } }
                        }
                    }
                }
            }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(DAMP_C) } } }
            }

            p { class: "p-muted", { t!("sp-s2-p4") } }
            p { class: "p-muted", { t!("sp-s2-p5") } }
        }

        // ── 3. Angular impulse ─────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sp-s3-title") } }
            p { class: "p-lead", { t!("sp-s3-p1") } }
            p { class: "p-muted", { t!("sp-s3-p2") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("sp-s3-t1-h1") } }
                        th { { t!("sp-s3-t1-h2") } }
                        th { { t!("sp-s3-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("sp-s3-t1-r1c1") } }
                            td { { t!("sp-s3-t1-r1c2") } }
                            td { { t!("sp-s3-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("sp-s3-t1-r2c1") } }
                            td { { t!("sp-s3-t1-r2c2") } }
                            td { { t!("sp-s3-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("sp-s3-t1-r3c1") } }
                            td { { t!("sp-s3-t1-r3c2") } }
                            td { { t!("sp-s3-t1-r3c3") } }
                        }
                    }
                }
            }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(KICK_C) } } }
            }

            p { class: "p-muted", { t!("sp-s3-p3") } }
            div { class: "callout-note",
                p { { t!("sp-s3-p4") } }
            }
        }

        // ── 4. The Java channel ────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sp-s4-title") } }
            p { class: "p-lead", { t!("sp-s4-p1") } }
            p { class: "p-muted", { t!("sp-s4-p2") } }

            div { class: "code-block",
                pre { code { { crate::code_loc::loc(RING_JAVA) } } }
            }

            p { class: "p-muted", { t!("sp-s4-p3") } }
            p { class: "p-muted", { t!("sp-s4-p4") } }
        }

        // ── 5. The complete scene ──────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sp-s5-title") } }
            p { class: "p-lead", { t!("sp-s5-p1") } }
            p { class: "p-muted", { t!("sp-s5-p2") } }
            p { class: "p-muted", { t!("sp-s5-p3") } }

            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(SCENE_C) } } }
                // No jni frame: cosmos_body_set_angvel, cosmos_body_angvel_out and cosmos_body_add_torque_impulse have no MPSNative entry.
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(SCENE_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(SCENE_RUST) } } }
            }

            p { class: "p-muted", { t!("sp-s5-p4") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SCENE_OUT) } } }
            }
            p { class: "p-muted", { t!("sp-s5-p5") } }
        }

        }
    }
}
