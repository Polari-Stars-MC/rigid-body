use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, never in an `rsx!` string literal:
// a literal inside `rsx!` is parsed as a format string, and the braces in Java
// would start an interpolation. Interpolating the constant renders it verbatim.

const VT_TERRAIN_JAVA: &str = r##"// ⟦Java -- 位于 try (Arena arena = Arena.ofConfined()) 内。|Java -- inside try (Arena arena = Arena.ofConfined()).⟧
// ⟦无父物体的碰撞体是静态地形：它不随任何物体移动。|A parentless collider is static terrain: it never moves with a body.⟧
MemorySegment heights = arena.allocate(25 * 8L);
double[] grid = {
        4.0, 4.0, 4.0, 4.0, 4.0,
        4.0, 2.0, 1.0, 2.0, 4.0,
        4.0, 1.0, 0.0, 1.0, 4.0,
        4.0, 2.0, 1.0, 2.0, 4.0,
        4.0, 4.0, 4.0, 4.0, 4.0,
};
for (int i = 0; i < grid.length; i++)
    heights.set(ValueLayout.JAVA_DOUBLE, i * 8L, grid[i]);

long world = worldCreate(0, -9.81, 0);
if (world == 0)
    throw new IllegalStateException("worldCreate: " + abiLastErrorCode());

long terrain = colliderBuilderCreateHeightmap(heights.address(), 5, 5, 200.0, 1.0, 200.0);
if (terrain == 0)
    throw new IllegalStateException("heightmap: " + abiLastErrorCode());
worldInsertCollider(world, colliderBuilderBuild(terrain));

// ⟦坑底上方三条岩石球：一个动态物体，各带一个碰撞体。|Three rock spheres above the crater floor: one dynamic body, one collider each.⟧
long[] bodies = new long[3];
double[][] spawn = {{20, 6, 0}, {30, 6, 20}, {40, 6, -20}};
for (int i = 0; i < bodies.length; i++) {
    long builder = rigidBodyBuilderCreate(0);   // ⟦0 = 动态|0 = dynamic⟧
    rigidBodyBuilderSetTranslation(builder, spawn[i][0], spawn[i][1], spawn[i][2]);
    long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    if (body == 0)
        throw new IllegalStateException("insert body: " + abiLastErrorCode());

    long sphere = colliderBuilderCreateSphere(0, 0, 0, 0.8);
    colliderBuilderSetDensity(sphere, 2700.0);
    worldInsertColliderWithParent(world, colliderBuilderBuild(sphere), body);
    bodies[i] = body;
}"##;

const VT_SOURCE_JAVA: &str = r##"// ⟦坑底一个源。lavaTemperature 为 0 时选择 1473.15 K。|One source at the crater floor. lavaTemperature 0 selects 1473.15 K.⟧
MemorySegment idSlot = arena.allocate(4);
int rc = volcanoAdd(world,
        0, 0, 0,              // ⟦喷口 x/y/z（m）|vent x/y/z (m)⟧
        200.0, 2000.0,        // ⟦plumeRadius（m）、plumeHeight（m）|plumeRadius (m), plumeHeight (m)⟧
        60.0,                 // ⟦maxUpdraft（m/s）|maxUpdraft (m/s)⟧
        0.0,                  // ⟦lavaTemperature（K，0 = 玄武岩默认值）|lavaTemperature (K, 0 = basaltic default)⟧
        3.0,                  // ⟦ejectaRate（每秒喷出物数，0 = 关闭）|ejectaRate (bombs per second, 0 = off)⟧
        idSlot.address());
if (rc != 0)
    throw new IllegalStateException("volcanoAdd: " + abiLastErrorCode());
int source = idSlot.get(ValueLayout.JAVA_INT, 0);"##;

const VT_READ_JAVA: &str = r##"MemorySegment flow = arena.allocate(24);    // ⟦Vec3：3 个 f64|Vec3: 3 x f64⟧
MemorySegment temp = arena.allocate(8);     // ⟦f64，开尔文|f64, kelvin⟧

// ⟦在喷口上方 100 m 处采样，用于羽流叠加。|Sampled 100 m above the vent for a plume overlay.⟧
if (volcanoSampleFlow(world, 0, 100, 0, flow.address()) != 0)
    throw new IllegalStateException("sampleFlow: " + abiLastErrorCode());
if (volcanoSampleTemperature(world, 0, 100, 0, temp.address()) != 0)
    throw new IllegalStateException("sampleTemperature: " + abiLastErrorCode());

double updraft = flow.get(ValueLayout.JAVA_DOUBLE, 8);    // ⟦m/s|m/s⟧
double exposure = temp.get(ValueLayout.JAVA_DOUBLE, 0);   // ⟦K|K⟧
System.out.printf("updraft %.2f m/s, exposure %.2f K%n", updraft, exposure);

// ⟦每个物体：0 = 已追踪，3 = ERR_NOT_FOUND（尚无热状态）。|Per body: 0 = tracked, 3 = ERR_NOT_FOUND (no thermal state yet).⟧
if (volcanoBodyTemperature(world, bodies[0], temp.address()) == 0)
    System.out.printf("body 0 at %.1f K%n", temp.get(ValueLayout.JAVA_DOUBLE, 0));"##;

const VT_MELT_JAVA: &str = r##"MemorySegment bombCount = arena.allocate(4);       // ⟦u32，本次调用的喷出物数|u32, bombs this call⟧
MemorySegment melted = arena.allocate(4 * 8L);  // ⟦4 个打包句柄 (u64)|4 packed handles (u64)⟧
MemorySegment meltedCount = arena.allocate(4);  // ⟦u32，本次调用熔化数|u32, melted this call⟧
MemorySegment bodyTemp = arena.allocate(8);

volcanoAdvance(world, dt);
int rc = volcanoApply(world,
        dt,
        600.0,   // ⟦meltPoint（K），较低的演示阈值|meltPoint (K), a low demo threshold⟧
        1.0,     // ⟦meltRate，在熔点的两倍时每秒比例|meltRate, fraction per second at twice the melt point⟧
        0.8,     // ⟦heatExchangeRate (1/s)|heatExchangeRate (1/s)⟧
        1,       // ⟦wakeUp，包含休眠物体|wakeUp, include sleeping bodies⟧
        bombCount.address(),
        melted.address(),
        4,       // ⟦meltedCapacity|meltedCapacity⟧
        meltedCount.address());
if (rc != 0)
    throw new IllegalStateException("volcanoApply: " + abiLastErrorCode());
worldStep(world, dt);

// ⟦T += heatExchangeRate * (exposure - T) * dt|T += heatExchangeRate * (exposure - T) * dt⟧
// ⟦loss = meltRate * (T - meltPoint) / meltPoint，按剩余质量的每秒速率|loss = meltRate * (T - meltPoint) / meltPoint, per second of the remaining mass⟧
// ⟦massScale -= loss * dt；当 massScale <= 0.05 时物体原地禁用|massScale -= loss * dt; at massScale <= 0.05 the body is disabled in place⟧
int newMelted = meltedCount.get(ValueLayout.JAVA_INT, 0);
for (int i = 0; i < newMelted; i++)
    System.out.printf("melted handle %d%n", melted.get(ValueLayout.JAVA_LONG, i * 8L));"##;

const VT_CLEAR_JAVA: &str = r##"MemorySegment bodyTemp = arena.allocate(8);   // ⟦来自熔化循环|from the melt loop⟧
long[] meltedHandles = new long[4];          // ⟦每帧从 out_melted 填充|filled from out_melted each frame⟧
int meltedTotal = 0;

// ⟦停止一个源（source 是 volcanoAdd 写入的 id）：每个物体的|Stop one source (source is the id volcanoAdd wrote): the per-body⟧
// ⟦温度和质量缩放保持不变。|temperature and mass scale stay in place.⟧
volcanoRemove(world, source);

// ⟦停止一切：源和整张热图都被丢弃。|Stop everything: the sources and the whole thermal map are dropped.⟧
if (volcanoClear(world) != 0)
    throw new IllegalStateException("volcanoClear: " + abiLastErrorCode());

// ⟦熔化的句柄仍处于禁用状态。读取一个即可证明已重置：|Melted handles are still disabled. Reading one proves the reset:⟧
// ⟦状态 3 = ERR_NOT_FOUND，因为 volcano_clear 移除了其热状态。|status 3 = ERR_NOT_FOUND, because volcano_clear removed its thermal state.⟧
for (int i = 0; i < meltedTotal; i++) {
    int status = volcanoBodyTemperature(world, meltedHandles[i], bodyTemp.address());
    double left = rigidBodyGetMass(world, meltedHandles[i]);
    System.out.printf("melted %d: status %d, mass %.1f kg%n",
            meltedHandles[i], status, left);
}"##;

const VT_SCENE_JAVA: &str = r##"import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.rapier.RapierNative.*;

public final class VolcanoScene {
    private static final double DT = 1.0 / 60.0;
    private static final int FRAMES = 600;

    public static void main(String[] args) {
        System.load(args[0]);
        long world = worldCreate(0, -9.81, 0);
        if (world == 0)
            throw new IllegalStateException("worldCreate: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            // ⟦---- 地形：5 x 5 高度图，宽 200 m，以原点为中心 ----|---- terrain: a 5 x 5 heightmap, 200 m across, centred at the origin ----⟧
            MemorySegment heights = arena.allocate(25 * 8L);
            double[] grid = {
                    4.0, 4.0, 4.0, 4.0, 4.0,
                    4.0, 2.0, 1.0, 2.0, 4.0,
                    4.0, 1.0, 0.0, 1.0, 4.0,
                    4.0, 2.0, 1.0, 2.0, 4.0,
                    4.0, 4.0, 4.0, 4.0, 4.0,
            };
            for (int i = 0; i < grid.length; i++)
                heights.set(ValueLayout.JAVA_DOUBLE, i * 8L, grid[i]);

            long terrain = colliderBuilderCreateHeightmap(heights.address(), 5, 5, 200.0, 1.0, 200.0);
            if (terrain == 0)
                throw new IllegalStateException("heightmap: " + abiLastErrorCode());
            worldInsertCollider(world, colliderBuilderBuild(terrain));

            // ⟦---- 三个动态岩石球 ----|---- three dynamic rock spheres ----⟧
            long[] bodies = new long[3];
            double[][] spawn = {{20, 6, 0}, {30, 6, 20}, {40, 6, -20}};
            for (int i = 0; i < bodies.length; i++) {
                long builder = rigidBodyBuilderCreate(0);   // ⟦0 = 动态|0 = dynamic⟧
                rigidBodyBuilderSetTranslation(builder, spawn[i][0], spawn[i][1], spawn[i][2]);
                long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
                if (body == 0)
                    throw new IllegalStateException("insert body: " + abiLastErrorCode());

                long sphere = colliderBuilderCreateSphere(0, 0, 0, 0.8);
                colliderBuilderSetDensity(sphere, 2700.0);
                worldInsertColliderWithParent(world, colliderBuilderBuild(sphere), body);
                bodies[i] = body;
            }

            worldStep(world, DT);   // ⟦首次应用前刷新碰撞体质量|refresh the collider mass before the first apply⟧

            double[] startMass = new double[bodies.length];
            for (int i = 0; i < bodies.length; i++)
                startMass[i] = rigidBodyGetMass(world, bodies[i]);

            // ⟦---- 一个火山源 ----|---- one volcano source ----⟧
            MemorySegment idSlot = arena.allocate(4);
            if (volcanoAdd(world, 0, 0, 0, 200.0, 2000.0, 60.0, 0.0, 3.0,
                    idSlot.address()) != 0)
                throw new IllegalStateException("volcanoAdd: " + abiLastErrorCode());

            MemorySegment bombCount = arena.allocate(4);
            MemorySegment melted = arena.allocate(4 * 8L);
            MemorySegment meltedCount = arena.allocate(4);
            MemorySegment bodyTemp = arena.allocate(8);
            long[] meltedHandles = new long[4];
            int meltedTotal = 0;
            long bombsTotal = 0;

            // ⟦---- 十秒：推进、应用、步进 ----|---- ten seconds: advance, apply, step ----⟧
            for (int frame = 0; frame < FRAMES && meltedTotal < bodies.length; frame++) {
                volcanoAdvance(world, DT);
                int rc = volcanoApply(world,
                        DT,
                        600.0,   // ⟦meltPoint（K）|meltPoint (K)⟧
                        1.0,     // ⟦meltRate，在两倍过热度时按每秒计|meltRate at twice the superheat, per second⟧
                        0.8,     // ⟦heatExchangeRate (1/s)|heatExchangeRate (1/s)⟧
                        1,       // ⟦wakeUp|wakeUp⟧
                        bombCount.address(),
                        melted.address(),
                        4,       // ⟦meltedCapacity|meltedCapacity⟧
                        meltedCount.address());
                if (rc != 0)
                    throw new IllegalStateException("volcanoApply: " + abiLastErrorCode());

                bombsTotal += Integer.toUnsignedLong(bombCount.get(ValueLayout.JAVA_INT, 0));
                int newMelted = meltedCount.get(ValueLayout.JAVA_INT, 0);
                for (int i = 0; i < newMelted && meltedTotal < meltedHandles.length; i++)
                    meltedHandles[meltedTotal++] = melted.get(ValueLayout.JAVA_LONG, i * 8L);

                worldStep(world, DT);

                if (frame % 60 == 0) {
                    for (int i = 0; i < bodies.length; i++) {
                        if (volcanoBodyTemperature(world, bodies[i], bodyTemp.address()) != 0)
                            continue;
                        double left = rigidBodyGetMass(world, bodies[i]);
                        System.out.printf("frame %3d body %d: %7.1f K, mass %.2f of start%n",
                                frame, i,
                                bodyTemp.get(ValueLayout.JAVA_DOUBLE, 0),
                                left / startMass[i]);
                    }
                }
            }

            System.out.printf("%d of %d bodies melted, %d bombs delivered%n",
                    meltedTotal, bodies.length, bombsTotal);

            // ⟦---- 清理：清空场，熔化的物体保持禁用 ----|---- cleanup: clear the field, keep the melted bodies disabled ----⟧
            if (volcanoClear(world) != 0)
                throw new IllegalStateException("volcanoClear: " + abiLastErrorCode());

            for (int i = 0; i < meltedTotal; i++) {
                int status = volcanoBodyTemperature(world, meltedHandles[i], bodyTemp.address());
                double left = rigidBodyGetMass(world, meltedHandles[i]);
                System.out.printf("melted body %d: temperature status %d, mass %.1f kg%n",
                        meltedHandles[i], status, left);
            }
            for (int frame = 0; frame < 60; frame++)
                worldStep(world, DT);
        } finally {
            worldDestroy(world);
        }
    }
}"##;

const VT_SCENE_C: &str = r##"/* ⟦volcano.c -- 地形、三个岩石、一个源、十秒加热。|volcano.c -- terrain, three rocks, one source, ten seconds of heating.⟧
   ⟦构建：cc volcano.c -I crates/mps-core/include -L target/release -lmps -lm|Build: cc volcano.c -I crates/mps-core/include -L target/release -lmps -lm⟧ */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define DT (1.0 / 60.0)
#define FRAMES 600

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    double heights[25] = {
        4.0, 4.0, 4.0, 4.0, 4.0,
        4.0, 2.0, 1.0, 2.0, 4.0,
        4.0, 1.0, 0.0, 1.0, 4.0,
        4.0, 2.0, 1.0, 2.0, 4.0,
        4.0, 4.0, 4.0, 4.0, 4.0,
    };
    const double spawn[3][3] = { { 20.0, 6.0, 0.0 }, { 30.0, 6.0, 20.0 }, { 40.0, 6.0, -20.0 } };
    RigidBodyHandleRaw bodies[3];
    double start_mass[3];
    uint32_t source = 0;
    uint32_t bomb_count = 0, melted_count = 0;
    uint64_t melted[4];
    uint64_t melted_handles[4];
    int melted_total = 0;
    uint64_t bombs_total = 0;
    double body_temp = 0.0;

    if (world == NULL) goto fail;

    /* ⟦地形：5 x 5 高度图，宽 200 m，以原点为中心。|Terrain: a 5 x 5 heightmap, 200 m across, centred at the origin.⟧ */
    struct ColliderBuilderHandle *terrain =
        collider_builder_create_heightmap(heights, 5, 5, (struct Vec3){ 200.0, 1.0, 200.0 });
    if (terrain == NULL) goto fail;
    world_insert_collider(world, collider_builder_build(terrain));

    /* ⟦三个动态岩石球，半径 0.8 m，密度 2700 kg/m3。|Three dynamic rock spheres, 0.8 m radius, 2700 kg/m3.⟧ */
    for (int i = 0; i < 3; i++) {
        struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(0);
        rigid_body_builder_set_translation(
            builder, (struct Vec3){ spawn[i][0], spawn[i][1], spawn[i][2] });
        bodies[i] = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        if (bodies[i] == 0) goto fail;

        struct ColliderBuilderHandle *sphere =
            collider_builder_create_sphere((struct Sphere){ { 0.0, 0.0, 0.0 }, 0.8 });
        collider_builder_set_density(sphere, 2700.0);
        world_insert_collider_with_parent(world, collider_builder_build(sphere), bodies[i]);
    }

    world_step(world, DT);   /* ⟦首次应用前刷新碰撞体质量|refresh the collider mass before the first apply⟧ */
    for (int i = 0; i < 3; i++) start_mass[i] = rigid_body_get_mass(world, bodies[i]);

    /* ⟦坑底一个源；lava_temperature 为 0 时选择 1473.15 K。|One source at the crater floor; lava_temperature 0 selects 1473.15 K.⟧ */
    if (volcano_add(world, (struct Vec3){ 0.0, 0.0, 0.0 },
                    200.0, 2000.0, 60.0, 0.0, 3.0, &source) != ERR_OK)
        goto fail;

    /* ⟦十秒：推进、应用、步进。|Ten seconds: advance, apply, step.⟧ */
    for (int frame = 0; frame < FRAMES && melted_total < 3; frame++) {
        if (volcano_advance(world, DT) != ERR_OK) goto fail;
        if (volcano_apply(world, DT,
                          600.0,   /* ⟦melt_point（K）|melt_point (K)⟧ */
                          1.0,     /* ⟦melt_rate，在两倍过热度时按每秒计|melt_rate at twice the superheat, per second⟧ */
                          0.8,     /* ⟦heat_exchange_rate (1/s)|heat_exchange_rate (1/s)⟧ */
                          Bool_TRUE,
                          &bomb_count,
                          melted,
                          4,       /* ⟦melted_capacity|melted_capacity⟧ */
                          &melted_count) != ERR_OK)
            goto fail;

        bombs_total += bomb_count;
        for (uint32_t i = 0; i < melted_count && melted_total < 4; i++)
            melted_handles[melted_total++] = melted[i];

        world_step(world, DT);

        if (frame % 60 == 0) {
            for (int i = 0; i < 3; i++) {
                if (volcano_body_temperature(world, bodies[i], &body_temp) != ERR_OK)
                    continue;
                printf("frame %3d body %d: %7.1f K, mass %.2f of start\n",
                       frame, i, body_temp,
                       rigid_body_get_mass(world, bodies[i]) / start_mass[i]);
            }
        }
    }

    printf("%d of 3 bodies melted, %llu bombs delivered\n",
           melted_total, (unsigned long long)bombs_total);

    /* ⟦清空场；熔化的物体保持禁用。|Clear the field; the melted bodies stay disabled.⟧ */
    if (volcano_clear(world) != ERR_OK) goto fail;
    for (int i = 0; i < melted_total; i++) {
        uint8_t status = volcano_body_temperature(world, melted_handles[i], &body_temp);
        printf("melted body %llu: temperature status %u, mass %.1f kg\n",
               (unsigned long long)melted_handles[i], status,
               rigid_body_get_mass(world, melted_handles[i]));
    }
    for (int frame = 0; frame < 60; frame++) world_step(world, DT);

    world_destroy(world);
    return 0;

fail:
    fprintf(stderr, "volcano: %s\n", last_error_message());
    if (world != NULL) world_destroy(world);
    return 1;
}"##;

const VT_SCENE_FFM: &str = r##"// ⟦VolcanoSceneFfm.java -- 通过 java.lang.foreign 的同一场景：高度图、|VolcanoSceneFfm.java -- the same scene through java.lang.foreign: the heightmap,⟧
// ⟦三个岩石、一个源，以及按 C 符号名查找的每个 volcano 入口。|the three rocks, one source, and every volcano entry by its C symbol name.⟧
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class VolcanoSceneFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    // ⟦struct Bool { uint8_t _0; } -- 一个字节，C 错误码同样是一个字节。|struct Bool { uint8_t _0; } -- one byte, and the C error code is one byte too.⟧
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    // ⟦struct Sphere { struct Vec3 center; double radius; }|struct Sphere { struct Vec3 center; double radius; }⟧
    private static final MemoryLayout SPHERE = MemoryLayout.structLayout(VEC3, C_DOUBLE);

    private static final double DT = 1.0 / 60.0;
    private static final int FRAMES = 600;

    private static MethodHandle down(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(
                () -> new IllegalStateException("missing export: " + name)), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0, x);
        v.set(C_DOUBLE, 8, y);
        v.set(C_DOUBLE, 16, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // ⟦mps_ffm|mps_ffm⟧
            MethodHandle supports = down(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supports.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // ⟦libmps|libmps⟧
            MethodHandle worldCreate  = down(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldStep    = down(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle worldDestroy = down(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));

            MethodHandle heightmap = down(lib, "collider_builder_create_heightmap",
                    FunctionDescriptor.of(ADDRESS, ADDRESS, JAVA_INT, JAVA_INT, VEC3));
            MethodHandle colliderBuild  = down(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertStatic   = down(lib, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle bodyCreate   = down(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle bodyMove     = down(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle bodyBuild    = down(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle bodyInsert   = down(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle sphereCreate = down(lib, "collider_builder_create_sphere",
                    FunctionDescriptor.of(ADDRESS, SPHERE));                  // ⟦按值传入的结构体|struct by value in⟧
            MethodHandle setDensity   = down(lib, "collider_builder_set_density",
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle colliderInsert = down(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle bodyMass = down(lib, "rigid_body_get_mass",
                    FunctionDescriptor.of(C_DOUBLE, ADDRESS, JAVA_LONG));

            // ⟦volcano 入口以一个字节的 C 错误码作答，从不返回 Bool。|The volcano entries answer with the one-byte C error code, never a Bool.⟧
            MethodHandle volcanoAdd = down(lib, "volcano_add",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle volcanoAdvance = down(lib, "volcano_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, C_DOUBLE));
            MethodHandle volcanoApply = down(lib, "volcano_apply",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, BOOL,
                            ADDRESS, ADDRESS, JAVA_INT, ADDRESS));
            MethodHandle bodyTemperature = down(lib, "volcano_body_temperature",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle volcanoClear = down(lib, "volcano_clear",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0L) throw new IllegalStateException("world_create");
            try {
                // ⟦---- 地形：5 x 5 高度图，宽 200 m，以原点为中心 ----|---- terrain: a 5 x 5 heightmap, 200 m across, centred at the origin ----⟧
                MemorySegment heights = arena.allocate(25 * 8L, 8);
                double[] grid = {
                        4.0, 4.0, 4.0, 4.0, 4.0,
                        4.0, 2.0, 1.0, 2.0, 4.0,
                        4.0, 1.0, 0.0, 1.0, 4.0,
                        4.0, 2.0, 1.0, 2.0, 4.0,
                        4.0, 4.0, 4.0, 4.0, 4.0,
                };
                for (int i = 0; i < grid.length; i++)
                    heights.set(C_DOUBLE, i * 8L, grid[i]);

                MemorySegment terrain = (MemorySegment) heightmap.invokeExact(
                        heights, 5, 5, vec(arena, 200.0, 1.0, 200.0));
                if (terrain.address() == 0L) throw new IllegalStateException("heightmap");
                insertStatic.invokeExact(world, (MemorySegment) colliderBuild.invokeExact(terrain));

                // ⟦---- 三个动态岩石球 ----|---- three dynamic rock spheres ----⟧
                long[] bodies = new long[3];
                double[][] spawn = {{20, 6, 0}, {30, 6, 20}, {40, 6, -20}};
                for (int i = 0; i < bodies.length; i++) {
                    MemorySegment builder = (MemorySegment) bodyCreate.invokeExact(0);   // ⟦0 = 动态|0 = dynamic⟧
                    bodyMove.invokeExact(builder, vec(arena, spawn[i][0], spawn[i][1], spawn[i][2]));
                    long body = (long) bodyInsert.invokeExact(world,
                            (MemorySegment) bodyBuild.invokeExact(builder));
                    if (body == 0L) throw new IllegalStateException("insert body");

                    MemorySegment ball = arena.allocate(SPHERE);
                    ball.set(C_DOUBLE, 0, 0.0);        // ⟦Sphere.center|Sphere.center⟧
                    ball.set(C_DOUBLE, 8, 0.0);
                    ball.set(C_DOUBLE, 16, 0.0);
                    ball.set(C_DOUBLE, 24, 0.8);       // ⟦Sphere.radius|Sphere.radius⟧
                    MemorySegment sphere = (MemorySegment) sphereCreate.invokeExact(ball);
                    setDensity.invokeExact(sphere, 2700.0);
                    colliderInsert.invokeExact(world,
                            (MemorySegment) colliderBuild.invokeExact(sphere), body);
                    bodies[i] = body;
                }

                worldStep.invokeExact(world, DT);   // ⟦首次应用前刷新碰撞体质量|refresh the collider mass before the first apply⟧

                double[] startMass = new double[bodies.length];
                for (int i = 0; i < bodies.length; i++)
                    startMass[i] = (double) bodyMass.invokeExact(world, bodies[i]);

                // ⟦---- 一个火山源 ----|---- one volcano source ----⟧
                MemorySegment idSlot = arena.allocate(4);
                if ((byte) volcanoAdd.invokeExact(world, vec(arena, 0, 0, 0),
                        200.0, 2000.0, 60.0, 0.0, 3.0, idSlot) != 0)
                    throw new IllegalStateException("volcanoAdd");

                MemorySegment bombCount   = arena.allocate(4);
                MemorySegment melted      = arena.allocate(4 * 8L, 8);
                MemorySegment meltedCount = arena.allocate(4);
                MemorySegment bodyTemp    = arena.allocate(8, 8);
                MemorySegment wake        = arena.allocate(BOOL);
                wake.set(JAVA_BYTE, 0, (byte) 1);
                long[] meltedHandles = new long[4];
                int meltedTotal = 0;
                long bombsTotal = 0;

                // ⟦---- 十秒：推进、应用、步进 ----|---- ten seconds: advance, apply, step ----⟧
                for (int frame = 0; frame < FRAMES && meltedTotal < bodies.length; frame++) {
                    if ((byte) volcanoAdvance.invokeExact(world, DT) != 0)
                        throw new IllegalStateException("volcanoAdvance");
                    if ((byte) volcanoApply.invokeExact(world, DT,
                            600.0,   // ⟦meltPoint（K）|meltPoint (K)⟧
                            1.0,     // ⟦meltRate，在两倍过热度时按每秒计|meltRate at twice the superheat, per second⟧
                            0.8,     // ⟦heatExchangeRate (1/s)|heatExchangeRate (1/s)⟧
                            wake,
                            bombCount,
                            melted,
                            4,       // ⟦meltedCapacity|meltedCapacity⟧
                            meltedCount) != 0)
                        throw new IllegalStateException("volcanoApply");

                    bombsTotal += Integer.toUnsignedLong(bombCount.get(JAVA_INT, 0));
                    int newMelted = meltedCount.get(JAVA_INT, 0);
                    for (int i = 0; i < newMelted && meltedTotal < meltedHandles.length; i++)
                        meltedHandles[meltedTotal++] = melted.get(JAVA_LONG, i * 8L);

                    worldStep.invokeExact(world, DT);

                    if (frame % 60 == 0) {
                        for (int i = 0; i < bodies.length; i++) {
                            if ((byte) bodyTemperature.invokeExact(world, bodies[i], bodyTemp) != 0)
                                continue;
                            double left = (double) bodyMass.invokeExact(world, bodies[i]);
                            System.out.printf("frame %3d body %d: %7.1f K, mass %.2f of start%n",
                                    frame, i,
                                    bodyTemp.get(C_DOUBLE, 0),
                                    left / startMass[i]);
                        }
                    }
                }

                System.out.printf("%d of %d bodies melted, %d bombs delivered%n",
                        meltedTotal, bodies.length, bombsTotal);

                // ⟦---- 清理：清空场，熔化的物体保持禁用 ----|---- cleanup: clear the field, keep the melted bodies disabled ----⟧
                if ((byte) volcanoClear.invokeExact(world) != 0)
                    throw new IllegalStateException("volcanoClear");

                for (int i = 0; i < meltedTotal; i++) {
                    int status = (byte) bodyTemperature.invokeExact(world, meltedHandles[i], bodyTemp);
                    double left = (double) bodyMass.invokeExact(world, meltedHandles[i]);
                    System.out.printf("melted body %d: temperature status %d, mass %.1f kg%n",
                            meltedHandles[i], status, left);
                }
                for (int frame = 0; frame < 60; frame++)
                    worldStep.invokeExact(world, DT);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const VT_SCENE_RUST: &str = r##"// ⟦volcano.rs -- 公共 C ABI 上的同一场景：`#[repr(C)]` 镜像|volcano.rs -- the same scene on the public C ABI: `#[repr(C)]` mirrors of the⟧
// ⟦头文件的值类型，以及其导出的 `unsafe extern "C"` 声明。|header's value types and `unsafe extern "C"` declarations of its exports.⟧
use std::ffi::{c_char, c_void, CStr};

const DT: f64 = 1.0 / 60.0;
const FRAMES: usize = 600;

/// ⟦struct Vec3 { double x, y, z; }|struct Vec3 { double x, y, z; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

/// ⟦struct Bool { uint8_t _0; } -- 一个字节，按值传入和返回。|struct Bool { uint8_t _0; } -- one byte, passed and returned by value.⟧
#[repr(C)]
struct Bool { _0: u8 }

/// ⟦struct Sphere { Vec3 center; double radius; }|struct Sphere { Vec3 center; double radius; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Sphere { center: Vec3, radius: f64 }

const BOOL_TRUE: Bool = Bool { _0: 1 };

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut c_void;
    fn world_destroy(world: *mut c_void);
    fn world_step(world: *mut c_void, delta_seconds: f64);

    fn collider_builder_create_heightmap(
        data: *const f64,
        data_x: u32,
        data_y: u32,
        scale: Vec3,
    ) -> *mut c_void;
    fn collider_builder_build(builder: *mut c_void) -> *mut c_void;
    fn world_insert_collider(world: *mut c_void, collider: *mut c_void) -> u64;

    fn rigid_body_builder_create(status: u32) -> *mut c_void;
    fn rigid_body_builder_set_translation(builder: *mut c_void, translation: Vec3);
    fn rigid_body_builder_build(builder: *mut c_void) -> *mut c_void;
    fn world_insert_rigid_body(world: *mut c_void, body: *mut c_void) -> u64;
    fn collider_builder_create_sphere(sphere: Sphere) -> *mut c_void;
    fn collider_builder_set_density(builder: *mut c_void, density: f64);
    fn world_insert_collider_with_parent(
        world: *mut c_void,
        collider: *mut c_void,
        parent: u64,
    ) -> u64;

    fn rigid_body_get_mass(world: *mut c_void, body: u64) -> f64;

    fn volcano_add(
        world: *mut c_void,
        vent: Vec3,
        plume_radius: f64,
        plume_height: f64,
        max_updraft: f64,
        lava_temperature: f64,
        ejecta_rate: f64,
        out_id: *mut u32,
    ) -> u8;
    fn volcano_advance(world: *mut c_void, dt: f64) -> u8;
    fn volcano_apply(
        world: *mut c_void,
        dt: f64,
        melt_point: f64,
        melt_rate: f64,
        heat_exchange_rate: f64,
        wake_up: Bool,
        out_bomb_count: *mut u32,
        out_melted: *mut u64,
        melted_capacity: u32,
        out_melted_count: *mut u32,
    ) -> u8;
    fn volcano_body_temperature(world: *mut c_void, body: u64, out_temp: *mut f64) -> u8;
    fn volcano_clear(world: *mut c_void) -> u8;

    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;
}

/// ⟦C ABI 通过线程局部错误槽报告失败，从不 panic。|The C ABI reports failure through the thread-local error slot, never a panic.⟧
fn fail(context: &str) -> ! {
    let code = unsafe { last_error_code() };
    let message = unsafe { CStr::from_ptr(last_error_message()) };
    panic!("{context}: {} (code {code})", message.to_string_lossy());
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            fail("world_create");
        }

        // ⟦地形：5 x 5 高度图，宽 200 m，以原点为中心。|Terrain: a 5 x 5 heightmap, 200 m across, centred at the origin.⟧
        let heights = [
            4.0, 4.0, 4.0, 4.0, 4.0,
            4.0, 2.0, 1.0, 2.0, 4.0,
            4.0, 1.0, 0.0, 1.0, 4.0,
            4.0, 2.0, 1.0, 2.0, 4.0,
            4.0, 4.0, 4.0, 4.0, 4.0,
        ];
        let terrain = collider_builder_create_heightmap(
            heights.as_ptr(),
            5,
            5,
            Vec3 { x: 200.0, y: 1.0, z: 200.0 },
        );
        if terrain.is_null() {
            fail("heightmap");
        }
        world_insert_collider(world, collider_builder_build(terrain));

        // ⟦三个动态岩石球。|Three dynamic rock spheres.⟧
        let spawn = [
            Vec3 { x: 20.0, y: 6.0, z: 0.0 },
            Vec3 { x: 30.0, y: 6.0, z: 20.0 },
            Vec3 { x: 40.0, y: 6.0, z: -20.0 },
        ];
        let mut bodies = [0u64; 3];
        for (i, at) in spawn.iter().enumerate() {
            let builder = rigid_body_builder_create(0); // ⟦BodyStatus_Dynamic|BodyStatus_Dynamic⟧
            rigid_body_builder_set_translation(builder, *at);
            bodies[i] = world_insert_rigid_body(world, rigid_body_builder_build(builder));
            if bodies[i] == 0 {
                fail("insert body");
            }

            let sphere = collider_builder_create_sphere(Sphere {
                center: Vec3 { x: 0.0, y: 0.0, z: 0.0 },
                radius: 0.8,
            });
            collider_builder_set_density(sphere, 2700.0);
            world_insert_collider_with_parent(world, collider_builder_build(sphere), bodies[i]);
        }

        world_step(world, DT); // ⟦首次应用前刷新碰撞体质量|refresh the collider mass before the first apply⟧
        let mut start_mass = [0.0f64; 3];
        for i in 0..3 {
            start_mass[i] = rigid_body_get_mass(world, bodies[i]);
        }

        // ⟦坑底一个源；lava_temperature 为 0 时选择 1473.15 K。|One source at the crater floor; lava_temperature 0 selects 1473.15 K.⟧
        let mut source = 0u32;
        if volcano_add(
            world,
            Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            200.0,
            2_000.0,
            60.0,
            0.0,
            3.0,
            &mut source,
        ) != 0
        {
            fail("volcano_add");
        }

        let mut bomb_count = 0u32;
        let mut melted_count = 0u32;
        let mut melted = [0u64; 4];
        let mut melted_handles = [0u64; 4];
        let mut melted_total = 0usize;
        let mut bombs_total = 0u64;
        let mut body_temp = 0.0f64;

        // ⟦十秒：推进、应用、步进。|Ten seconds: advance, apply, step.⟧
        for frame in 0..FRAMES {
            if melted_total >= 3 {
                break;
            }
            if volcano_advance(world, DT) != 0 {
                fail("volcano_advance");
            }
            if volcano_apply(
                world,
                DT,
                600.0, // ⟦melt_point（K）|melt_point (K)⟧
                1.0,   // ⟦melt_rate，在两倍过热度时按每秒计|melt_rate at twice the superheat, per second⟧
                0.8,   // ⟦heat_exchange_rate (1/s)|heat_exchange_rate (1/s)⟧
                BOOL_TRUE,
                &mut bomb_count,
                melted.as_mut_ptr(),
                4, // ⟦melted_capacity|melted_capacity⟧
                &mut melted_count,
            ) != 0
            {
                fail("volcano_apply");
            }

            bombs_total += u64::from(bomb_count);
            for i in 0..melted_count as usize {
                if melted_total < 4 {
                    melted_handles[melted_total] = melted[i];
                    melted_total += 1;
                }
            }

            world_step(world, DT);

            if frame % 60 == 0 {
                for (i, body) in bodies.iter().enumerate() {
                    if volcano_body_temperature(world, *body, &mut body_temp) != 0 {
                        continue;
                    }
                    let left = rigid_body_get_mass(world, *body);
                    println!(
                        "frame {frame:3} body {i}: {:7.1} K, mass {:.2} of start",
                        body_temp,
                        left / start_mass[i]
                    );
                }
            }
        }

        println!("{melted_total} of 3 bodies melted, {bombs_total} bombs delivered");

        // ⟦清空场；熔化的物体保持禁用。|Clear the field; the melted bodies stay disabled.⟧
        if volcano_clear(world) != 0 {
            fail("volcano_clear");
        }
        for i in 0..melted_total {
            let status = volcano_body_temperature(world, melted_handles[i], &mut body_temp);
            let left = rigid_body_get_mass(world, melted_handles[i]);
            println!(
                "melted body {}: temperature status {status}, mass {left:.1} kg",
                melted_handles[i]
            );
        }
        for _ in 0..60 {
            world_step(world, DT);
        }

        world_destroy(world);
    }
}"##;

/// A volcanic eruption scene — terrain, a source, heating, melting and cleanup.
///
/// Prose lives in `i18n/locales/*.ftl` (`vc-*`); the code lives in the
/// constants above so a Java snippet can never be mangled by the i18n pipeline.
pub fn VolcanoTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-volcano", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("vc-tag") } }
                    h1 { class: "page-title", { t!("vc-title") } }
                    p { class: "page-desc", { t!("vc-desc") } }
                }
                div { class: "page-index", "T·36" }
            }

            // ── Intro ───────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("vc-intro") } }
            }

            // ── 1. Terrain ──────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s1-title") } }
                p { class: "p-lead", { t!("vc-s1-p1") } }
                p { class: "p-muted", { t!("vc-s1-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(VT_TERRAIN_JAVA) } } }
                }
            }

            // ── 2. Source ───────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s2-title") } }
                p { class: "p-lead", { t!("vc-s2-p1") } }
                p { class: "p-muted", { t!("vc-s2-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("vc-s2-t-h1") } }
                            th { { t!("vc-s2-t-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("vc-s2-t-r1c1") } }
                                td { { t!("vc-s2-t-r1c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r2c1") } }
                                td { { t!("vc-s2-t-r2c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r3c1") } }
                                td { { t!("vc-s2-t-r3c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r4c1") } }
                                td { { t!("vc-s2-t-r4c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r5c1") } }
                                td { { t!("vc-s2-t-r5c2") } }
                            }
                            tr {
                                td { { t!("vc-s2-t-r6c1") } }
                                td { { t!("vc-s2-t-r6c2") } }
                            }
                        }
                    }
                }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(VT_SOURCE_JAVA) } } }
                }
                p { class: "p-muted", { t!("vc-s2-p3") } }
            }

            // ── 3. Sampling ─────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s3-title") } }
                p { class: "p-lead", { t!("vc-s3-p1") } }
                p { class: "p-muted", { t!("vc-s3-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(VT_READ_JAVA) } } }
                }
                p { class: "p-muted", { t!("vc-s3-p3") } }
            }

            // ── 4. Melt pipeline ────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s4-title") } }
                p { class: "p-lead", { t!("vc-s4-p1") } }
                p { class: "p-muted", { t!("vc-s4-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(VT_MELT_JAVA) } } }
                }
                p { class: "p-muted", { t!("vc-s4-p3") } }
                div { class: "callout-note",
                    p { { t!("vc-s4-note") } }
                }
            }

            // ── 5. Cleanup ──────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s5-title") } }
                p { class: "p-lead", { t!("vc-s5-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(VT_CLEAR_JAVA) } } }
                }
                p { class: "p-muted", { t!("vc-s5-p2") } }
                p { class: "p-muted", { t!("vc-s5-p3") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("vc-s5-t-h1") } }
                            th { { t!("vc-s5-t-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("vc-s5-t-r1c1") } }
                                td { { t!("vc-s5-t-r1c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r2c1") } }
                                td { { t!("vc-s5-t-r2c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r3c1") } }
                                td { { t!("vc-s5-t-r3c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r4c1") } }
                                td { { t!("vc-s5-t-r4c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r5c1") } }
                                td { { t!("vc-s5-t-r5c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r6c1") } }
                                td { { t!("vc-s5-t-r6c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r7c1") } }
                                td { { t!("vc-s5-t-r7c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r8c1") } }
                                td { { t!("vc-s5-t-r8c2") } }
                            }
                            tr {
                                td { { t!("vc-s5-t-r9c1") } }
                                td { { t!("vc-s5-t-r9c2") } }
                            }
                        }
                    }
                }
            }

            // ── 6. Complete scene ───────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vc-s6-title") } }
                p { class: "p-lead", { t!("vc-s6-p1") } }
                // Four frames: the C ABI is the reference, the JNI and FFM hosts
                // reach the same exports, and the Rust host links them directly.
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(VT_SCENE_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(VT_SCENE_JAVA) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(VT_SCENE_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(VT_SCENE_RUST) } } }
                }
            }
        }
    }
}
