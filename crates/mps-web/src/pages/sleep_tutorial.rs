use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so a brace in C would
// start an interpolation. Interpolating the constant as an expression renders
// the text verbatim.

const SL_SWITCH_C: &str = r##"// ⟦完整的开关：一个 builder 标志加三个世界调用。|The whole switch: one builder flag and three world calls.⟧
struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(BodyStatus_Dynamic);
rigid_body_builder_set_can_sleep(builder, Bool_TRUE);    // ⟦0 会把两个阈值都固定为 -1|0 would pin both thresholds to -1⟧
RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));

rigid_body_sleep(world, body);                            // ⟦现在处于休眠，计时器固定为满值|asleep now, timer pinned full⟧
rigid_body_wake_up(world, body, Bool_TRUE);               // ⟦strong：计时器重置为 0|strong: timer reset to 0⟧
uint8_t sleeping = rigid_body_is_sleeping_flag(world, body);   // ⟦1 = 休眠|1 = asleep⟧

// ⟦标志背后的数字；三者都保存在刚体上，而 ABI 没有|The numbers behind the flag; all three live on the body, and the ABI exposes⟧
// ⟦设置它们的接口，所以唯一的公开开关就是上面的 builder 标志。|no setter for them, so the only public switch is the builder flag above.⟧
//   ⟦线速度阈值  0.05 m/s      角速度阈值  0.5 rad/s|linear threshold  0.05 m/s       angular threshold  0.5 rad/s⟧
//   ⟦入睡时间  两者都低于阈值后 0.5 s|time until sleep  0.5 s below both⟧
// ⟦每步的门限是 0.5 * drift < threshold * dt，所以即使两个速度都已低于|The per-step gate is 0.5 * drift < threshold * dt, so a solver correction⟧
// ⟦各自的阈值，求解器修正仍算作运动。|counts as motion even when both velocities are already below their limits.⟧"##;

const SL_COMMAND_C: &str = r##"// ⟦Sleep = 7，WakeUp = 6：命令环是唯一承载它们的接口。|Sleep = 7, WakeUp = 6: the command ring is the only surface that carries them.⟧
struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
uint64_t addr = 0, size = 0;
if (world_create_shared_arena(world, 10000, 10000, 256, 64, &addr, &size)._0 != 1) return 1;

uint8_t *arena = (uint8_t *)(uintptr_t)addr;
/* ⟦第 0..16 位是 arena 自身的标志；第 16..32 位声明本宿主支持的能力|bits 0..16 are the arena's own flags; bits 16..32 declare what this host speaks⟧ */
uint32_t *flags = (uint32_t *)(arena + 12);
*flags = (*flags & 0xFFFFu) | (MPS_CMD_PROTOCOL_VERSION << MPS_CMD_HOST_PROTOCOL_SHIFT);

uint32_t *cmd_write = (uint32_t *)(arena + 44);            // ⟦已写入槽位，尚未排空|slots written, not drained yet⟧
uint32_t  stride    = *(uint32_t *)(arena + 56);           // ⟦MPS_CORE_CMD_SLOT_STRIDE = 64|MPS_CORE_CMD_SLOT_STRIDE = 64⟧
uint64_t  ring      = *(uint64_t *)(arena + 96);           // ⟦cmd_ring_offset，相对于 arena 的偏移|cmd_ring_offset, arena-relative⟧
uint64_t  base      = ring + (uint64_t)*cmd_write * stride;

*(uint32_t *)(arena + base + MPS_CORE_CMD_OFF_TYPE) = CommandType_Sleep;  // ⟦7，无参数|7, no arguments⟧
*(uint32_t *)(arena + base + MPS_CORE_CMD_OFF_BODY) = arena_index;        // ⟦arena 索引|arena index⟧
*cmd_write += 1;                                                          // ⟦提交|commit⟧

world_step(world, 1.0 / 60.0);           // ⟦排空时应用它；错误的索引会被计数，而不会抛出|drain applies it; a bad index is counted, not thrown⟧
uint32_t rejected = *(uint32_t *)(arena + MPS_CORE_CMD_REJECTED_OFFSET);  // ⟦永远不要假定为 0|never assume 0⟧"##;

const SL_COMMAND_JAVA: &str = r##"// ⟦Java 中的同一个槽位。JNI 宿主和 FFM 宿主写入相同的字节，|The same slot from Java. JNI hosts and FFM hosts write identical bytes, which⟧
// ⟦这就是两个接口都没有把命令环包装成方法的原因。|is why neither surface wraps the command ring in a method.⟧
MemorySegment outAddr = arena.allocate(8), outSize = arena.allocate(8);
if (!worldCreateSharedArena(world, 10000, 10000, 256, 64,
        outAddr.address(), outSize.address()))
    throw new IllegalStateException("arena: " + abiLastErrorCode());

long base0 = outAddr.get(ValueLayout.JAVA_LONG, 0);
long bytes = outSize.get(ValueLayout.JAVA_LONG, 0);
MemorySegment a = MemorySegment.ofAddress(base0).reinterpret(bytes);
// ⟦如果头部标志的第 0 位（分段 arena）已设置，一次 reinterpret 并不覆盖|If header flags bit 0 (segmented arena) is set, one reinterpret is not the⟧
// ⟦整个 arena：应改用分段访问器映射每个段。|whole arena: map every segment through the segment accessors instead.⟧
a.set(ValueLayout.JAVA_INT, 12,
        (a.get(ValueLayout.JAVA_INT, 12) & 0xFFFF) | (3 << 16));   // ⟦协议 v3，保留标志|protocol v3, flags kept⟧

int  write  = a.get(ValueLayout.JAVA_INT, 44);
int  stride = a.get(ValueLayout.JAVA_INT, 56);
long slot   = a.get(ValueLayout.JAVA_LONG, 96) + (long) write * stride;

a.set(ValueLayout.JAVA_INT, slot, 7);                  // ⟦CommandType_Sleep|CommandType_Sleep⟧
a.set(ValueLayout.JAVA_INT, slot + 4, arenaIndex);     // ⟦arena 索引，不是句柄|arena index, not a handle⟧
a.set(ValueLayout.JAVA_INT, 44, write + 1);            // ⟦提交；worldStep 会排空它|commit; worldStep drains it⟧

worldStep(world, 1.0 / 60.0);
int rejected = a.get(ValueLayout.JAVA_INT, 124);       // ⟦累计的排空拒绝次数|cumulative drain rejections⟧
if (rejected != 0) throw new IllegalStateException("commands rejected: " + rejected);"##;

const SL_MEASURE_C: &str = r##"// ⟦每次采样问两个问题：有多少刚体醒着，以及这一帧的时间去哪了。|Two questions per sample: how many bodies are awake, and where did the frame go.⟧
static unsigned awake_now(struct WorldHandle *world) {
    unsigned awake = 0;
    for (int i = 0; i < body_count; ++i)
        awake += rigid_body_is_sleeping_flag(world, bodies[i]) == 0;   // ⟦每个都是一次带门控的调用|one gated call each⟧
    return awake;
}

double timings[7];   // ⟦更新、宽相、窄相、岛、求解器、ccd、总计|update, broad phase, narrow phase, islands, solver, ccd, total⟧
uint32_t written = world_get_pipeline_timings(world, timings, 7);
// ⟦未启用 profiler 特性时全为零：检查返回值，而不是数字。|All zeros without the profiler feature: check the return value, not the numbers.⟧
if (written == 7) printf("solver %.3f ms of %.3f ms total\n", timings[4], timings[6]);"##;

const SL_MAIN_C: &str = r##"// ⟦sleep_scene.c - 10 000 个刚体场景的十秒：唤醒计数、区域唤醒、冲量。|sleep_scene.c - ten seconds of a 10 000-body scene: awake count, region wake, impulse.⟧
// ⟦构建：cc sleep_scene.c -I crates/mps-core/include -L target/release -lmps -lm|build: cc sleep_scene.c -I crates/mps-core/include -L target/release -lmps -lm⟧
#include <stdio.h>
#include "rigid_body.h"

#define STACKS 50
#define PER_STACK 4
#define BODIES (STACKS * STACKS * PER_STACK)   /* ⟦10 000|10 000⟧ */
#define HALF 0.4                               /* ⟦0.8 m 立方体边长|0.8 m cube edge⟧ */
#define DROP 0.6                               /* ⟦底部立方体与地面之间的间隙|gap between the bottom cube and the ground⟧ */

static RigidBodyHandleRaw bodies[BODIES];
static int body_count;

static void add_cube(struct WorldHandle *world, double x, double y, double z) {
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(builder, (struct Vec3){ x, y, z });
    rigid_body_builder_set_can_sleep(builder, Bool_TRUE);   /* ⟦默认值，显式写出|the default, written out⟧ */
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    struct Vec3 he = { HALF, HALF, HALF };
    world_insert_collider_with_parent(world,
        collider_builder_build(collider_builder_create(1u, he)), body);   /* ⟦1 = 长方体|1 = Cuboid⟧ */
    bodies[body_count++] = body;
}

static unsigned awake_now(struct WorldHandle *world) {
    unsigned awake = 0;
    for (int i = 0; i < body_count; ++i)
        awake += rigid_body_is_sleeping_flag(world, bodies[i]) == 0;
    return awake;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return 1;

    /* ⟦一个无父级的半空间：y = 0 处的无限地面，不属于任何刚体或岛。|A parentless halfspace: infinite ground at y = 0, no body, no island member.⟧ */
    world_insert_collider(world, collider_builder_build(
        collider_builder_create_halfspace((struct Vec3){ 0.0, 1.0, 0.0 })));

    for (int i = 0; i < STACKS; ++i) {
        for (int j = 0; j < STACKS; ++j) {
            double x = 2.0 * i - (STACKS - 1);   /* ⟦奇数坐标：-49 .. 49|odd coordinates: -49 .. 49⟧ */
            double z = 2.0 * j - (STACKS - 1);
            for (int k = 0; k < PER_STACK; ++k)
                add_cube(world, x, HALF + DROP + 2.0 * HALF * k, z);
        }
    }
    if (last_error_code() != ERR_OK) return 2;

    /* ⟦enable_sleeping = 1。为 0 会把两个阈值固定为 -1 并唤醒每个刚体。|enable_sleeping = 1. A 0 pins both thresholds to -1 and wakes every body.⟧ */
    if (world_apply_runtime_settings(world, 4, 1, 0, 0, 0, 1)._0 != 1) return 3;

    double timings[7];
    for (int step = 0; step < 600; ++step) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) return 4;

        if (step == 180) {          /* ⟦t = 3 s：一次冲量唤醒一个 4 立方体组成的岛|t = 3 s: one impulse wakes one 4-cube island⟧ */
            if (rigid_body_apply_impulse(world, bodies[(25 * STACKS + 25) * PER_STACK],
                                         (struct Vec3){ 1.2, 0.0, 0.0 }, Bool_TRUE)._0 != 1)
                return 5;
        }
        if (step == 420)            /* ⟦t = 7 s：5 m 内的 16 个堆叠醒来并保持清醒|t = 7 s: the 16 stacks inside 5 m wake and stay awake⟧ */
            printf("region wake %u\n",
                   world_wake_region(world, (struct Vec3){ 0.0, 1.6, 0.0 }, 5.0));
        if (step == 540)            /* ⟦t = 9 s：一个非活动区域把它们重新固定为休眠|t = 9 s: an inactive region pins them asleep again⟧ */
            printf("region sleep %u\n",
                   world_set_region_active(world, (struct Vec3){ 0.0, 1.6, 0.0 }, 5.0,
                                           Bool_FALSE));

        if (step % 30 == 29) {
            uint32_t written = world_get_pipeline_timings(world, timings, 7);
            printf("t=%4.1f s awake=%5u in-region=%u timings=%u total=%.3f ms\n",
                   (step + 1) / 60.0, awake_now(world),
                   world_get_region_body_count(world, (struct Vec3){ 0.0, 1.6, 0.0 }, 5.0),
                   written, written == 7 ? timings[6] : 0.0);
        }
    }

    world_destroy(world);
    return 0;
}"##;

const SL_MAIN_JNI: &str = r##"// ⟦SleepScene.java - 通过 org.polaris2023.mps.MPSNative 实现的同样十秒。|SleepScene.java - the same ten seconds through org.polaris2023.mps.MPSNative.⟧
// ⟦在 recipes 页面之外，这里还使用以下已发布的 JNI 声明：|On top of the recipes page, these published JNI declarations are used here:⟧
//   ⟦void    rigidBodyBuilderSetCanSleep(long builder, int value)|void    rigidBodyBuilderSetCanSleep(long builder, int value)⟧
//   ⟦boolean rigidBodySleep(long world, long body)|boolean rigidBodySleep(long world, long body)⟧
//   ⟦boolean rigidBodyWakeUp(long world, long body, int strong)|boolean rigidBodyWakeUp(long world, long body, int strong)⟧
//   ⟦boolean rigidBodyIsSleeping(long world, long body)|boolean rigidBodyIsSleeping(long world, long body)⟧
//   ⟦boolean rigidBodyApplyImpulse(long world, long body, double x, double y, double z, int wakeUp)|boolean rigidBodyApplyImpulse(long world, long body, double x, double y, double z, int wakeUp)⟧
//   ⟦long    worldInsertCollider(long world, long memory_handle)|long    worldInsertCollider(long world, long memory_handle)⟧
//   ⟦long    colliderBuilderCreate(int shape_type, double a, double b, double c)|long    colliderBuilderCreate(int shape_type, double a, double b, double c)⟧
//   ⟦long    colliderBuilderCreateHalfSpace(double nx, double ny, double nz)|long    colliderBuilderCreateHalfSpace(double nx, double ny, double nz)⟧
//   ⟦int     worldWakeRegion(long world, double x, double y, double z, double radius)|int     worldWakeRegion(long world, double x, double y, double z, double radius)⟧
//   ⟦int     worldSetRegionActive(long world, double x, double y, double z, double radius, boolean active)|int     worldSetRegionActive(long world, double x, double y, double z, double radius, boolean active)⟧
//   ⟦boolean worldApplyRuntimeSettings(long world, int it, int sub, int coll, int contact, int ccd, int sleeping)|boolean worldApplyRuntimeSettings(long world, int it, int sub, int coll, int contact, int ccd, int sleeping)⟧
//   ⟦int     worldGetPipelineTimings(long world, long outValues, int capacity)|int     worldGetPipelineTimings(long world, long outValues, int capacity)⟧
//   ⟦int     worldGetRegionBodyCount(long world, double x, double y, double z, double radius)|int     worldGetRegionBodyCount(long world, double x, double y, double z, double radius)⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class SleepScene {
    private static final int DYNAMIC = 0;               // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
    private static final int STACKS = 50;
    private static final int PER_STACK = 4;
    private static final long[] bodies = new long[STACKS * STACKS * PER_STACK];
    private static int bodyCount;

    private static void addCube(long world, double x, double y, double z) {
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, x, y, z);
        rigidBodyBuilderSetCanSleep(builder, 1);        // ⟦默认值，显式写出|the default, written out⟧
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        // ⟦1 = 长方体；三个 double 是半尺寸。|1 = Cuboid; the three doubles are the half extents.⟧
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreate(1, 0.4, 0.4, 0.4)), body);
        bodies[bodyCount++] = body;
    }

    private static int awakeNow(long world) {
        int awake = 0;
        for (int i = 0; i < bodyCount; i++)
            if (!rigidBodyIsSleeping(world, bodies[i])) awake++;
        return awake;
    }

    public static void main(String[] args) {
        System.load(args[0]);
        long world = worldCreate(0, -9.81, 0);
        worldInsertCollider(world, colliderBuilderBuild(colliderBuilderCreateHalfSpace(0, 1, 0)));

        for (int i = 0; i < STACKS; i++)
            for (int j = 0; j < STACKS; j++)
                for (int k = 0; k < PER_STACK; k++)
                    addCube(world, 2.0 * i - (STACKS - 1), 1.0 + 0.8 * k,
                            2.0 * j - (STACKS - 1));

        if (!worldApplyRuntimeSettings(world, 4, 1, 0, 0, 0, 1))
            throw new IllegalStateException("settings: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment timings = arena.allocate(8L * 7, 8);
            for (int step = 0; step < 600; step++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step: " + abiLastErrorCode());

                if (step == 180 && !rigidBodyApplyImpulse(world,
                        bodies[(25 * STACKS + 25) * PER_STACK], 1.2, 0, 0, 1))
                    throw new IllegalStateException("impulse: " + abiLastErrorCode());
                if (step == 420)
                    System.out.println("region wake " + worldWakeRegion(world, 0, 1.6, 0, 5.0));
                if (step == 540)
                    System.out.println("region sleep "
                            + worldSetRegionActive(world, 0, 1.6, 0, 5.0, false));

                if (step % 30 == 29) {
                    int written = worldGetPipelineTimings(world, timings.address(), 7);
                    System.out.printf("t=%4.1f s awake=%5d in-region=%d timings=%d total=%.3f ms%n",
                            (step + 1) / 60.0, awakeNow(world),
                            worldGetRegionBodyCount(world, 0, 1.6, 0, 5.0), written,
                            written == 7 ? timings.get(ValueLayout.JAVA_DOUBLE, 48) : 0.0);
                }
            }
        } finally {
            worldDestroy(world);
        }
    }
}"##;

const SL_MAIN_FFM: &str = r##"// ⟦SleepSceneFfm.java - 通过 Linker/SymbolLookup 实现的同一程序；没有包装层。|SleepSceneFfm.java - the same program through Linker/SymbolLookup; no wrapper layer.⟧
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

public final class SleepSceneFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE);
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(ValueLayout.JAVA_BYTE);
    private static final int STACKS = 50, PER_STACK = 4;

    private static MethodHandle down(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(
                () -> new IllegalStateException("missing export: " + name)), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(ValueLayout.JAVA_DOUBLE, 0, x);
        v.set(ValueLayout.JAVA_DOUBLE, 8, y);
        v.set(ValueLayout.JAVA_DOUBLE, 16, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        long[] bodies = new long[STACKS * STACKS * PER_STACK];
        int[] count = { 0 };

        try (Arena arena = Arena.ofConfined()) {
            // ⟦先探测：mps-ffm 会回答接口是否为普通 extern "C"。|Probe first: mps-ffm answers whether the surface is plain extern "C".⟧
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);
            MethodHandle supports = down(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supports.invokeExact()).get(ValueLayout.JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("abi_supports_ffm() is false");

            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);
            MethodHandle worldCreate = down(lib, "world_create",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, VEC3));
            MethodHandle builderCreate = down(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.JAVA_INT));
            MethodHandle setTranslation = down(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS, ValueLayout.JAVA_DOUBLE,
                            ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE));
            MethodHandle setCanSleep = down(lib, "rigid_body_builder_set_can_sleep",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS, BOOL));
            MethodHandle buildBody = down(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.ADDRESS));
            MethodHandle insertBody = down(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(ValueLayout.JAVA_LONG, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS));
            MethodHandle makeCollider = down(lib, "collider_builder_create",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.JAVA_INT, VEC3));
            MethodHandle buildCollider = down(lib, "collider_builder_build",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.ADDRESS));
            MethodHandle insertChild = down(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(ValueLayout.JAVA_LONG, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS, ValueLayout.JAVA_LONG));
            MethodHandle halfspace = down(lib, "collider_builder_create_halfspace",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, VEC3));
            MethodHandle insertStatic = down(lib, "world_insert_collider",
                    FunctionDescriptor.of(ValueLayout.JAVA_LONG, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS));
            MethodHandle settings = down(lib, "world_apply_runtime_settings",
                    FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                            ValueLayout.JAVA_INT, ValueLayout.JAVA_INT, ValueLayout.JAVA_INT,
                            ValueLayout.JAVA_INT, ValueLayout.JAVA_INT));
            MethodHandle step = down(lib, "world_step",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS, ValueLayout.JAVA_DOUBLE));
            MethodHandle isSleeping = down(lib, "rigid_body_is_sleeping_flag",
                    FunctionDescriptor.of(ValueLayout.JAVA_BYTE, ValueLayout.ADDRESS,
                            ValueLayout.JAVA_LONG));
            MethodHandle impulse = down(lib, "rigid_body_apply_impulse",
                    FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_LONG,
                            VEC3, BOOL));
            MethodHandle wakeRegion = down(lib, "world_wake_region",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS, VEC3,
                            ValueLayout.JAVA_DOUBLE));
            MethodHandle setRegion = down(lib, "world_set_region_active",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS, VEC3,
                            ValueLayout.JAVA_DOUBLE, BOOL));
            MethodHandle regionCount = down(lib, "world_get_region_body_count",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS, VEC3,
                            ValueLayout.JAVA_DOUBLE));
            MethodHandle timings = down(lib, "world_get_pipeline_timings",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS, ValueLayout.JAVA_INT));
            MethodHandle lastError = down(lib, "last_error_code",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT));
            MethodHandle destroy = down(lib, "world_destroy",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS));

            MemorySegment t = arena.allocate(BOOL);
            t.set(ValueLayout.JAVA_BYTE, 0, (byte) 1);
            MemorySegment f = arena.allocate(BOOL);
            MemorySegment cube = vec(arena, 0.4, 0.4, 0.4);
            MemorySegment out = arena.allocate(8L * 7, 8);
            MemorySegment region = vec(arena, 0.0, 1.6, 0.0);

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(
                    vec(arena, 0.0, -9.81, 0.0));
            insertStatic.invokeExact(world, (MemorySegment) buildCollider.invokeExact(
                    (MemorySegment) halfspace.invokeExact(vec(arena, 0.0, 1.0, 0.0))));

            for (int i = 0; i < STACKS; i++) {
                for (int j = 0; j < STACKS; j++) {
                    for (int k = 0; k < PER_STACK; k++) {
                        MemorySegment b = (MemorySegment) builderCreate.invokeExact(0);
                        setTranslation.invokeExact(b, 2.0 * i - (STACKS - 1),
                                1.0 + 0.8 * k, 2.0 * j - (STACKS - 1));
                        setCanSleep.invokeExact(b, t);
                        long body = (long) insertBody.invokeExact(world,
                                (MemorySegment) buildBody.invokeExact(b));
                        insertChild.invokeExact(world, (MemorySegment) buildCollider.invokeExact(
                                (MemorySegment) makeCollider.invokeExact(1, cube)), body);
                        bodies[count[0]++] = body;
                    }
                }
            }

            if (((MemorySegment) settings.invokeExact(world, 4, 1, 0, 0, 0, 1))
                    .get(ValueLayout.JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("settings: " + (int) lastError.invokeExact());

            for (int s = 0; s < 600; s++) {
                step.invokeExact(world, 1.0 / 60.0);
                if ((int) lastError.invokeExact() != 0)
                    throw new IllegalStateException("step: " + (int) lastError.invokeExact());

                if (s == 180 && ((MemorySegment) impulse.invokeExact(world,
                        bodies[(25 * STACKS + 25) * PER_STACK], vec(arena, 1.2, 0.0, 0.0), t))
                        .get(ValueLayout.JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("impulse");
                if (s == 420)
                    System.out.println("region wake "
                            + (int) wakeRegion.invokeExact(world, region, 5.0));
                if (s == 540)
                    System.out.println("region sleep "
                            + (int) setRegion.invokeExact(world, region, 5.0, f));

                if (s % 30 == 29) {
                    int awake = 0;
                    for (int i = 0; i < count[0]; i++)
                        if ((byte) isSleeping.invokeExact(world, bodies[i]) == 0) awake++;
                    int written = (int) timings.invokeExact(world, out, 7);
                    System.out.printf("t=%4.1f s awake=%5d in-region=%d timings=%d total=%.3f ms%n",
                            (s + 1) / 60.0, awake,
                            (int) regionCount.invokeExact(world, region, 5.0), written,
                            written == 7 ? out.get(ValueLayout.JAVA_DOUBLE, 48) : 0.0);
                }
            }

            destroy.invokeExact(world);
        }
    }
}"##;

const SL_MAIN_RUST: &str = r##"// ⟦sleep_scene.rs - 从 Rust 调用 C ABI 实现的同样十秒。|sleep_scene.rs - the same ten seconds against the C ABI from Rust.⟧
// ⟦构建：cargo build --release -p mps-jni|Build: cargo build --release -p mps-jni⟧
//        ⟦rustc sleep_scene.rs --edition 2024 -L target/release -lmps|rustc sleep_scene.rs --edition 2024 -L target/release -lmps⟧

#[derive(Clone, Copy)]
#[repr(C)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// ⟦rigid_body.h：struct Bool 是一个 uint8_t。|rigid_body.h: struct Bool is one uint8_t.⟧
#[derive(Clone, Copy)]
#[repr(C)]
struct Bool(u8);

// ⟦不透明句柄：ABI 从不公布布局，因此用空标记保持|Opaque handles: the ABI never publishes a layout, so empty markers keep the⟧
// ⟦指针的类型。|pointers typed.⟧
#[repr(C)]
struct WorldHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct RigidBodyBuilderHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct RigidBodyMemHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct ColliderBuilderHandle {
    _opaque: [u8; 0],
}

#[repr(C)]
struct ColliderMemHandle {
    _opaque: [u8; 0],
}

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, dt: f64);
    fn last_error_code() -> u32;

    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle,
                                          translation: Vec3);
    fn rigid_body_builder_set_can_sleep(builder: *mut RigidBodyBuilderHandle,
                                        can_sleep: Bool);
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle)
        -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle,
                               memory_handle: *mut RigidBodyMemHandle) -> u64;

    fn collider_builder_create(shape_type: u32, shape_data: Vec3)
        -> *mut ColliderBuilderHandle;
    fn collider_builder_create_halfspace(normal: Vec3) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider(world: *mut WorldHandle,
                             memory_handle: *mut ColliderMemHandle) -> u64;
    fn world_insert_collider_with_parent(world: *mut WorldHandle,
                                         memory_handle: *mut ColliderMemHandle,
                                         parent: u64) -> u64;

    fn world_apply_runtime_settings(world: *mut WorldHandle, solver_iterations: u32,
                                    ccd_substeps: u32, collision_events: u32,
                                    contact_force_events: u32, enable_ccd: u32,
                                    enable_sleeping: u32) -> Bool;
    fn rigid_body_apply_impulse(world: *mut WorldHandle, handle: u64,
                                impulse: Vec3, wake_up: Bool) -> Bool;
    fn rigid_body_is_sleeping_flag(world: *const WorldHandle, handle: u64) -> u8;
    fn world_wake_region(world: *mut WorldHandle, center: Vec3, radius: f64) -> u32;
    fn world_set_region_active(world: *mut WorldHandle, center: Vec3, radius: f64,
                               active: Bool) -> u32;
    fn world_get_region_body_count(world: *const WorldHandle, center: Vec3,
                                   radius: f64) -> u32;
    fn world_get_pipeline_timings(world: *const WorldHandle, out_values: *mut f64,
                                  capacity: u32) -> u32;
}

const STACKS: usize = 50;
const PER_STACK: usize = 4;
const HALF: f64 = 0.4;                // ⟦0.8 m 立方体边长|0.8 m cube edge⟧
const DROP: f64 = 0.6;                // ⟦底部立方体与地面之间的间隙|gap between the bottom cube and the ground⟧

fn add_cube(world: *mut WorldHandle, bodies: &mut Vec<u64>, x: f64, y: f64, z: f64) {
    unsafe {
        let builder = rigid_body_builder_create(0);              // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
        rigid_body_builder_set_translation(builder, Vec3 { x, y, z });
        rigid_body_builder_set_can_sleep(builder, Bool(1));      // ⟦默认值，显式写出|the default, written out⟧
        let body = world_insert_rigid_body(world, rigid_body_builder_build(builder));

        // ⟦1 = 长方体；三个 double 是半尺寸。|1 = Cuboid; the three doubles are the half extents.⟧
        let half_extents = Vec3 { x: HALF, y: HALF, z: HALF };
        world_insert_collider_with_parent(
            world,
            collider_builder_build(collider_builder_create(1, half_extents)),
            body,
        );
        bodies.push(body);
    }
}

fn awake_now(world: *const WorldHandle, bodies: &[u64]) -> usize {
    bodies
        .iter()
        .filter(|&&body| unsafe { rigid_body_is_sleeping_flag(world, body) == 0 })
        .count()
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            panic!("world_create");
        }

        // ⟦一个无父级的半空间：y = 0 处的无限地面。|A parentless halfspace: infinite ground at y = 0.⟧
        world_insert_collider(
            world,
            collider_builder_build(collider_builder_create_halfspace(
                Vec3 { x: 0.0, y: 1.0, z: 0.0 },
            )),
        );

        let mut bodies = Vec::with_capacity(STACKS * STACKS * PER_STACK);
        for i in 0..STACKS {
            for j in 0..STACKS {
                // ⟦奇数坐标：-49 .. 49。|Odd coordinates: -49 .. 49.⟧
                let x = 2.0 * i as f64 - (STACKS - 1) as f64;
                let z = 2.0 * j as f64 - (STACKS - 1) as f64;
                for k in 0..PER_STACK {
                    add_cube(world, &mut bodies, x, HALF + DROP + 2.0 * HALF * k as f64, z);
                }
            }
        }
        if last_error_code() != 0 {
            panic!("insert: {}", last_error_code());
        }

        // ⟦enable_sleeping = 1；为 0 会把两个阈值固定为 -1 并唤醒每个刚体。|enable_sleeping = 1; a 0 pins both thresholds to -1 and wakes every body.⟧
        if world_apply_runtime_settings(world, 4, 1, 0, 0, 0, 1).0 != 1 {
            panic!("settings: {}", last_error_code());
        }

        let center = Vec3 { x: 0.0, y: 1.6, z: 0.0 };
        let mut timings = [0.0_f64; 7];
        for step in 0..600 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                panic!("step {step}: {}", last_error_code());
            }

            if step == 180 {
                // ⟦t = 3 s：一次冲量唤醒一个 4 立方体组成的岛。|t = 3 s: one impulse wakes one 4-cube island.⟧
                let impulse = Vec3 { x: 1.2, y: 0.0, z: 0.0 };
                let target = bodies[(25 * STACKS + 25) * PER_STACK];
                if rigid_body_apply_impulse(world, target, impulse, Bool(1)).0 != 1 {
                    panic!("impulse: {}", last_error_code());
                }
            }
            if step == 420 {
                // ⟦t = 7 s：5 m 内的 16 个堆叠醒来并保持清醒。|t = 7 s: the 16 stacks inside 5 m wake and stay awake.⟧
                println!("region wake {}", world_wake_region(world, center, 5.0));
            }
            if step == 540 {
                // ⟦t = 9 s：一个非活动区域把它们重新固定为休眠。|t = 9 s: an inactive region pins them asleep again.⟧
                println!("region sleep {}",
                         world_set_region_active(world, center, 5.0, Bool(0)));
            }

            if step % 30 == 29 {
                let written = world_get_pipeline_timings(world, timings.as_mut_ptr(), 7);
                let total = if written == 7 { timings[6] } else { 0.0 };
                println!(
                    "t={:4.1} s awake={:5} in-region={} timings={} total={:.3} ms",
                    (step + 1) as f64 / 60.0,
                    awake_now(world, &bodies),
                    world_get_region_body_count(world, center, 5.0),
                    written,
                    total,
                );
            }
        }

        world_destroy(world);
    }
}"##;

/// Sleeping bodies and a large world — `can_sleep` on the builder, the
/// sleep/wake entries of the C ABI, the `Sleep`/`WakeUp` command types, and a
/// 10 000-body scene whose awake count is the budget.
///
/// The prose is in `i18n/locales/*.ftl` (`sl-*`); every C name below is
/// declared in `crates/mps-core/include/rigid_body.h`, every Java name is a
/// published `org.polaris2023.mps.MPSNative` entry, and the FFM block resolves
/// the same C symbols through `Linker`/`SymbolLookup`.
pub fn SleepTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-sleep", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("sl-tag") } }
                h1 { class: "page-title", { t!("sl-title") } }
                p { class: "page-desc", { t!("sl-desc") } }
            }
            div { class: "page-index", "T·54" }
        }

        p { class: "p-lead", { t!("sl-intro") } }

        // ── 1. The switch and the timer ─────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("sl-s1-title") } }
            p { class: "p-lead", { t!("sl-s1-lead") } }
            p { class: "p-muted", { t!("sl-s1-thresholds") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SL_SWITCH_C) } } }
            }
            p { class: "p-muted", { t!("sl-s1-strong") } }
            p { class: "p-muted", { t!("sl-s1-never") } }
            div { class: "callout-note",
                p { { t!("sl-s1-error") } }
            }
        }

        // ── 2. Sleep and WakeUp on the command ring ─────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s2-title") } }
            p { class: "p-lead", { t!("sl-s2-lead") } }
            p { class: "p-muted", { t!("sl-s2-layout") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SL_COMMAND_C) } } }
            }
            p { class: "p-muted", { t!("sl-s2-drain") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SL_COMMAND_JAVA) } } }
            }
            p { class: "p-note", { t!("sl-s2-java") } }
        }

        // ── 3. A 10 000-body scene in numbers ───────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s3-title") } }
            p { class: "p-lead", { t!("sl-s3-lead") } }
            p { class: "p-muted", { t!("sl-s3-geometry") } }
            p { class: "p-muted", { t!("sl-s3-islands") } }
            p { class: "p-muted", { t!("sl-s3-latency") } }
            p { class: "p-muted", { t!("sl-s3-memory") } }
        }

        // ── 4. The awake count is the budget ────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s4-title") } }
            p { class: "p-lead", { t!("sl-s4-lead") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(SL_MEASURE_C) } } }
            }
            p { class: "p-muted", { t!("sl-s4-cost") } }
            p { class: "p-muted", { t!("sl-s4-arithmetic") } }
            h3 { class: "step-title", { t!("sl-s4-ram-title") } }
            p { class: "p-muted", { t!("sl-s4-ram") } }
            div { class: "callout-note",
                p { { t!("sl-s4-timings") } }
            }
        }

        // ── 5. Wake a region, then hit it ───────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s5-title") } }
            p { class: "p-lead", { t!("sl-s5-lead") } }
            p { class: "p-muted", { t!("sl-s5-region") } }
            p { class: "p-muted", { t!("sl-s5-island") } }
            p { class: "p-muted", { t!("sl-s5-contact") } }
            p { class: "p-muted", { t!("sl-s5-impulse") } }
            p { class: "p-muted", { t!("sl-s5-persistent") } }
            div { class: "callout-note",
                p { { t!("sl-s5-budget") } }
            }
        }

        // ── 6. The complete program, three surfaces ─────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s6-title") } }
            p { class: "p-lead", { t!("sl-s6-lead") } }
            p { class: "p-muted", { t!("sl-s6-arc") } }
            p { class: "p-muted", { t!("sl-s6-jni") } }
            p { class: "p-muted", { t!("sl-s6-ffm") } }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(SL_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(SL_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(SL_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(SL_MAIN_RUST) } } }
            }
            p { class: "p-note", { t!("sl-s6-omitted") } }
        }

        }
    }
}
