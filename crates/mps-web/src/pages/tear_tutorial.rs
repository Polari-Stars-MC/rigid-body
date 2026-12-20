use dioxus::prelude::*;
use dioxus_i18n::t;

// The Java stays in module-level constants: a literal inside `rsx!` is parsed as
// a format string, so the braces of a class body would start an interpolation.
// Every C name below is in the generated header (crates/mps-core/include/
// rigid_body.h); every Java name is a JNI entry in crates/mps-jni.

const TR_S2_SET: &str = r##"// ⟦这个数字是应变比，不是长度：0.25 表示比静止长度长 25 %。|The number is a strain ratio, not a length: 0.25 means 25 % longer than rest.⟧
if (!softBodySetTearStrain(world, sheet, 0.25, 1))
    throw new IllegalStateException("tearStrain: " + abiLastErrorCode());

// ⟦enabled = 0 关闭撕裂；阈值被忽略，调用仍然|enabled = 0 switches tearing off; the threshold is ignored and the call still⟧
// ⟦成功。阈值 <= 0 也按同样方式处理，绝不会当作“撕裂一切”。|succeeds. A threshold <= 0 is treated the same way, never as "tear everything".⟧
if (!softBodySetTearStrain(world, sheet, 0.25, 0))
    throw new IllegalStateException("tearStrain off: " + abiLastErrorCode());

// ⟦每个刚体只有一个判据：最后一次调用替换前一次。|One criterion per body: the last call replaces the previous one.⟧
if (!softBodySetTearStress(world, sheet, 40.0, 1))       // ⟦/k * (len - rest)/ > 40|/k * (len - rest)/ > 40⟧
    throw new IllegalStateException("tearStress: " + abiLastErrorCode());
if (!softBodySetTearEnergy(world, sheet, 0.5, 1))        // ⟦0.5 * k * (len - rest)^2 > 0.5|0.5 * k * (len - rest)^2 > 0.5⟧
    throw new IllegalStateException("tearEnergy: " + abiLastErrorCode());
if (!softBodySetTearStrain(world, sheet, 0.25, 1))       // ⟦回到应变判据|back to the strain criterion⟧
    throw new IllegalStateException("tearStrain: " + abiLastErrorCode());

// ⟦立即执行一次判定，不推进时间（未设置判据时为空操作）。|A pass right now, without advancing time (a no-op when no criterion is set).⟧
if (!softBodyTearNow(world, sheet))
    throw new IllegalStateException("tearNow: " + abiLastErrorCode());"##;

const TR_S3_PULL: &str = r##"private static final int    COLS = 12;
private static final int    ROWS = 10;
private static final double SPACING = 0.25;
private static final double MASS = 0.1;
private static final double TOP_Y = 3.0;
private static final double COMPLIANCE = 2.0e-3;   // ⟦软边：可以拉伸|soft edges: they can stretch⟧

private static int build(long world) {
    long created = softBodyCreate(world, 0, -9.81, 0);         // ⟦从 MassSpring 开始|starts on MassSpring⟧
    if (created < 0) throw new IllegalStateException("create: " + abiLastErrorCode());
    int id = (int) created;
    if (!softBodyConfigureSolver(world, id, 1, 8, COMPLIANCE))  // ⟦XPBD，8 次迭代|XPBD, 8 passes⟧
        throw new IllegalStateException("solver: " + abiLastErrorCode());

    // ⟦先创建粒子，仍保持平坦：边的静止长度取自它被添加时|Particles first, still flat: an edge records its rest length from the⟧
    // ⟦的间距。|spacing at the moment it is added.⟧
    for (int row = 0; row < ROWS; row++) {
        for (int col = 0; col < COLS; col++) {
            long p = softBodyAddParticle(world, id, col * SPACING, TOP_Y - row * SPACING, 0.0,
                    MASS, row == 0 ? 1 : 0);                        // ⟦整行顶部固定|whole top row pinned⟧
            if (p < 0) throw new IllegalStateException("particle: " + abiLastErrorCode());
        }
    }

    for (int row = 0; row < ROWS; row++) {
        for (int col = 0; col < COLS; col++) {
            int i = row * COLS + col;
            if (col + 1 < COLS && !softBodyAddDistanceConstraint(world, id, i, i + 1, COMPLIANCE))
                throw new IllegalStateException("right edge: " + abiLastErrorCode());
            if (row + 1 < ROWS && !softBodyAddDistanceConstraint(world, id, i, i + COLS, COMPLIANCE))
                throw new IllegalStateException("down edge: " + abiLastErrorCode());
        }
    }
    return id;
}

// ⟦── 拉直到丝线断裂 ────────────────────────────────────────────|── Pull until the strands break ────────────────────────────────────────────⟧
int sheet = build(world);
if (!softBodySetTearStrain(world, sheet, 0.25, 1))
    throw new IllegalStateException("tearStrain: " + abiLastErrorCode());

// ⟦刚体重力独立于世界重力：用四倍重力下拉。|Body gravity is independent of the world's: pull with four times gravity.⟧
if (!softBodySetGravity(world, sheet, 0.0, -39.24, 0.0))
    throw new IllegalStateException("gravity: " + abiLastErrorCode());

// ⟦对底行每个粒子施加一次向下冲量：抓住底边猛拉。|One downward impulse per bottom-row particle: grab the bottom edge and yank.⟧
for (int col = 0; col < COLS; col++) {
    int bottom = (ROWS - 1) * COLS + col;
    if (!softBodyApplyParticleImpulse(world, sheet, bottom, 0.0, -0.5, 0.0))
        throw new IllegalStateException("impulse: " + abiLastErrorCode());
}

int edges = softBodyReadEdges(world, sheet, 0L, 0);        // ⟦仅计数|count only⟧
for (int frame = 0; frame < 120; frame++) {
    worldStep(world, 1.0 / 60.0);
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
    int now = softBodyReadEdges(world, sheet, 0L, 0);
    if (now < edges) {
        System.out.printf("frame %d: %d -> %d edges%n", frame, edges, now);
        edges = now;
    }
}"##;

const TR_S4_READ: &str = r##"// ⟦探测整个拓扑：输出指针为空且容量为 0 时不写入任何内容，|Probe the whole topology: a null output pointer with capacity 0 writes nothing⟧
// ⟦只返回数量。|and only returns the count.⟧
int particles = softBodyReadParticles(world, sheet, 0L, 0L, 0);
int edges     = softBodyReadEdges(world, sheet, 0L, 0);
int faces     = softBodyReadTriangles(world, sheet, 0L, 0);
System.out.printf("%d particles, %d edges, %d faces%n", particles, edges, faces);

// ⟦按读取顺序逐边给出应变：先是弹簧，然后是距离约束。|Per-edge strain in read order: springs first, then distance constraints.⟧
MemorySegment strain = arena.allocate(8L * edges, 8);
if (softBodyReadStress(world, sheet, strain.address(), edges) != edges)
    throw new IllegalStateException("readStress: " + abiLastErrorCode());

int tight = -1;
double worst = 0.0;
for (int e = 0; e < edges; e++) {
    double s = strain.get(ValueLayout.JAVA_DOUBLE, 8L * e);
    if (s > worst) { worst = s; tight = e; }
}
System.out.printf("tightest edge %d at strain %.3f%n", tight, worst);"##;

const TR_S6_SCENE: &str = r##"// ⟦TearSheet.java — 一张 12 x 10 的 XPBD 布片被自身重量撕裂。|TearSheet.java — a 12 x 10 XPBD sheet torn apart by its own weight.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class TearSheet {
    private static final int    COLS = 12;
    private static final int    ROWS = 10;
    private static final double SPACING = 0.25;
    private static final double MASS = 0.1;
    private static final double TOP_Y = 3.0;
    private static final double COMPLIANCE = 2.0e-3;   // ⟦软边：可以拉伸|soft edges: they can stretch⟧
    private static final double TEAR_STRAIN = 0.25;     // ⟦拉伸超过 25 % 时断裂|break above 25 % stretch⟧

    public static void main(String[] args) {
        System.load(args[0]);                           // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧
        long world = worldCreate(0, -9.81, 0);
        int sheet = build(world);

        if (!softBodySetTearStrain(world, sheet, TEAR_STRAIN, 1))
            throw new IllegalStateException("tearStrain: " + abiLastErrorCode());
        if (!softBodySetSelfCollision(world, sheet, 0.1, 0.0))
            throw new IllegalStateException("selfCollision: " + abiLastErrorCode());
        if (!softBodySetGravity(world, sheet, 0.0, -39.24, 0.0))   // ⟦四倍世界重力|four times world gravity⟧
            throw new IllegalStateException("gravity: " + abiLastErrorCode());
        for (int col = 0; col < COLS; col++) {
            int bottom = (ROWS - 1) * COLS + col;
            if (!softBodyApplyParticleImpulse(world, sheet, bottom, 0.0, -0.5, 0.0))
                throw new IllegalStateException("impulse: " + abiLastErrorCode());
        }

        try (Arena arena = Arena.ofConfined()) {
            int edges = softBodyReadEdges(world, sheet, 0L, 0);
            for (int frame = 0; frame < 180; frame++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
                int now = softBodyReadEdges(world, sheet, 0L, 0);
                if (now < edges) {
                    System.out.printf("frame %d: %d -> %d edges%n", frame, edges, now);
                    edges = now;
                }
            }

            long particles = softBodyParticleCount(world, sheet);   // ⟦仍为 120|still 120⟧
            int faces = softBodyReadTriangles(world, sheet, 0L, 0);
            MemorySegment strain = arena.allocate(8L * Math.max(edges, 1), 8);
            int read = softBodyReadStress(world, sheet, strain.address(), edges);
            double worst = 0.0;
            for (int e = 0; e < read; e++)
                worst = Math.max(worst, strain.get(ValueLayout.JAVA_DOUBLE, 8L * e));
            System.out.printf("%d particles, %d edges, %d faces, max strain %.3f%n",
                    particles, edges, faces, worst);
        } finally {
            worldDestroy(world);
        }
    }

    private static int build(long world) {
        long created = softBodyCreate(world, 0, -9.81, 0);         // ⟦从 MassSpring 开始|starts on MassSpring⟧
        if (created < 0) throw new IllegalStateException("create: " + abiLastErrorCode());
        int id = (int) created;
        if (!softBodyConfigureSolver(world, id, 1, 8, COMPLIANCE))  // ⟦XPBD，8 次迭代|XPBD, 8 passes⟧
            throw new IllegalStateException("solver: " + abiLastErrorCode());

        for (int row = 0; row < ROWS; row++) {
            for (int col = 0; col < COLS; col++) {
                long p = softBodyAddParticle(world, id, col * SPACING, TOP_Y - row * SPACING, 0.0,
                        MASS, row == 0 ? 1 : 0);                    // ⟦整行顶部固定|whole top row pinned⟧
                if (p < 0) throw new IllegalStateException("particle: " + abiLastErrorCode());
            }
        }

        for (int row = 0; row < ROWS; row++) {
            for (int col = 0; col < COLS; col++) {
                int i = row * COLS + col;
                if (col + 1 < COLS && !softBodyAddDistanceConstraint(world, id, i, i + 1, COMPLIANCE))
                    throw new IllegalStateException("right edge: " + abiLastErrorCode());
                if (row + 1 < ROWS && !softBodyAddDistanceConstraint(world, id, i, i + COLS, COMPLIANCE))
                    throw new IllegalStateException("down edge: " + abiLastErrorCode());
            }
        }
        return id;
    }
}"##;

const TR_S6_SCENE_FFM: &str = r##"// ⟦TearSheetFfm.java — 通过 C 符号实现的同一布片：下面的布局和|TearSheetFfm.java — the same sheet through C symbols: the layouts below and⟧
// ⟦mps_ffm 探测就是全部绑定，每个入口都是一次向下调用。|the mps_ffm probe are the whole binding, and every entry is a downcall.⟧
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class TearSheetFfm {
    private static final int    COLS = 12;
    private static final int    ROWS = 10;
    private static final double SPACING = 0.25;
    private static final double MASS = 0.1;
    private static final double TOP_Y = 3.0;
    private static final double COMPLIANCE = 2.0e-3;   // ⟦软边：可以拉伸|soft edges: they can stretch⟧
    private static final double TEAR_STRAIN = 0.25;     // ⟦拉伸超过 25 % 时断裂|break above 25 % stretch⟧

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            C_DOUBLE.withName("x"), C_DOUBLE.withName("y"), C_DOUBLE.withName("z"));
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);  // ⟦struct Bool|struct Bool⟧

    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    private static boolean ok(MemorySegment group) {
        return group.get(JAVA_BYTE, 0L) != 0;
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        // ⟦args[0] = mps_ffm 探测 cdylib，args[1] = 世界 cdylib（libmps / mps.dll）。|args[0] = mps_ffm probe cdylib, args[1] = world cdylib (libmps / mps.dll).⟧
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);

            MethodHandle supportsFfm = fn(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (!ok((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)))
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldStep = fn(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle worldDestroy = fn(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            MethodHandle lastCode = fn(lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));

            MethodHandle bodyCreate = fn(lib, "soft_body_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3));
            MethodHandle configure = fn(lib, "soft_body_configure_solver",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle addParticle = fn(lib, "soft_body_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, BOOL));
            MethodHandle addDistance = fn(lib, "soft_body_add_distance_constraint",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle setTear = fn(lib, "soft_body_set_tear_strain",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, JAVA_BYTE));
            MethodHandle setSelfCollision = fn(lib, "soft_body_set_self_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE));
            MethodHandle setGravity = fn(lib, "soft_body_set_gravity",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, VEC3));
            MethodHandle impulse = fn(lib, "soft_body_apply_particle_impulse",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle readEdges = fn(lib, "soft_body_read_edges",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle readTriangles = fn(lib, "soft_body_read_triangles",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle readStress = fn(lib, "soft_body_read_stress",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle particleCount = fn(lib, "soft_body_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            try {
                int sheet = (int) bodyCreate.invokeExact(world, vec(arena, 0.0, -9.81, 0.0));
                if (sheet < 0) throw new IllegalStateException("create: " + (int) lastCode.invokeExact());
                if (!ok((MemorySegment) configure.invokeExact(
                        (SegmentAllocator) arena, world, sheet, 1, 8, COMPLIANCE)))
                    throw new IllegalStateException("solver: " + (int) lastCode.invokeExact());

                MemorySegment free = arena.allocate(BOOL);
                free.set(JAVA_BYTE, 0L, (byte) 0);
                MemorySegment pinned = arena.allocate(BOOL);
                pinned.set(JAVA_BYTE, 0L, (byte) 1);

                for (int row = 0; row < ROWS; row++) {
                    for (int col = 0; col < COLS; col++) {
                        int p = (int) addParticle.invokeExact(world, sheet,
                                col * SPACING, TOP_Y - row * SPACING, 0.0, MASS,
                                row == 0 ? pinned : free);
                        if (p < 0)
                            throw new IllegalStateException("particle: " + (int) lastCode.invokeExact());
                    }
                }

                for (int row = 0; row < ROWS; row++) {
                    for (int col = 0; col < COLS; col++) {
                        int i = row * COLS + col;
                        if (col + 1 < COLS && !ok((MemorySegment) addDistance.invokeExact(
                                (SegmentAllocator) arena, world, sheet, i, i + 1, COMPLIANCE)))
                            throw new IllegalStateException("right edge: " + (int) lastCode.invokeExact());
                        if (row + 1 < ROWS && !ok((MemorySegment) addDistance.invokeExact(
                                (SegmentAllocator) arena, world, sheet, i, i + COLS, COMPLIANCE)))
                            throw new IllegalStateException("down edge: " + (int) lastCode.invokeExact());
                    }
                }

                if (!ok((MemorySegment) setTear.invokeExact(
                        (SegmentAllocator) arena, world, sheet, TEAR_STRAIN, (byte) 1)))
                    throw new IllegalStateException("tearStrain: " + (int) lastCode.invokeExact());
                if (!ok((MemorySegment) setSelfCollision.invokeExact(
                        (SegmentAllocator) arena, world, sheet, 0.1, 0.0)))
                    throw new IllegalStateException("selfCollision: " + (int) lastCode.invokeExact());
                if (!ok((MemorySegment) setGravity.invokeExact(
                        (SegmentAllocator) arena, world, sheet, vec(arena, 0.0, -39.24, 0.0))))
                    throw new IllegalStateException("gravity: " + (int) lastCode.invokeExact());
                for (int col = 0; col < COLS; col++) {
                    int bottom = (ROWS - 1) * COLS + col;
                    if (!ok((MemorySegment) impulse.invokeExact(
                            (SegmentAllocator) arena, world, sheet, bottom, 0.0, -0.5, 0.0)))
                        throw new IllegalStateException("impulse: " + (int) lastCode.invokeExact());
                }

                int edges = (int) readEdges.invokeExact(world, sheet, MemorySegment.NULL, 0);
                for (int frame = 0; frame < 180; frame++) {
                    worldStep.invokeExact(world, 1.0 / 60.0);
                    int code = (int) lastCode.invokeExact();
                    if (code != 0)
                        throw new IllegalStateException("step " + frame + ": " + code);
                    int now = (int) readEdges.invokeExact(world, sheet, MemorySegment.NULL, 0);
                    if (now < edges) {
                        System.out.printf("frame %d: %d -> %d edges%n", frame, edges, now);
                        edges = now;
                    }
                }

                int particles = (int) particleCount.invokeExact(world, sheet);   // ⟦仍为 120|still 120⟧
                int faces = (int) readTriangles.invokeExact(world, sheet, MemorySegment.NULL, 0);
                MemorySegment strain = arena.allocate(8L * Math.max(edges, 1), 8);
                int read = (int) readStress.invokeExact(world, sheet, strain, edges);
                double worst = 0.0;
                for (int e = 0; e < read; e++)
                    worst = Math.max(worst, strain.get(C_DOUBLE, 8L * e));
                System.out.printf("%d particles, %d edges, %d faces, max strain %.3f%n",
                        particles, edges, faces, worst);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const TR_S6_SCENE_C: &str = r##"/* ⟦完整场景，C 接口：一张 12 x 10 的 XPBD 布片被自身重量撕裂。|Complete scene, C surface: a 12 x 10 XPBD sheet torn apart by its own weight.⟧
   ⟦构建：cc tear.c -I crates/mps-core/include -L target/release -lmps|build: cc tear.c -I crates/mps-core/include -L target/release -lmps⟧ */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define COLS 12
#define ROWS 10
#define PARTICLES (COLS * ROWS)

static const double SPACING = 0.25;
static const double MASS = 0.1;
static const double TOP_Y = 3.0;
static const double COMPLIANCE = 2.0e-3;   /* ⟦软边：可以拉伸|soft edges: they can stretch⟧ */
static const double TEAR_STRAIN = 0.25;    /* ⟦拉伸超过 25 % 时断裂|break above 25 % stretch⟧ */

static int failed(const char *what) {
    fprintf(stderr, "%s: %s\n", what, last_error_message());
    return 1;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return failed("world");

    /* ⟦XPBD，8 次迭代，软边：可拉伸的正是这些边。|XPBD with 8 passes and soft edges: those edges are what can stretch.⟧ */
    uint32_t sheet = soft_body_create(world, (struct Vec3){ 0.0, -9.81, 0.0 });
    if (sheet == UINT32_MAX) return failed("soft_body_create");
    if (!soft_body_configure_solver(world, sheet, 1, 8, COMPLIANCE)._0)
        return failed("solver");

    for (uint32_t row = 0; row < ROWS; row++)
        for (uint32_t col = 0; col < COLS; col++)
            if (soft_body_add_particle(world, sheet,
                    col * SPACING, TOP_Y - row * SPACING, 0.0, MASS,
                    row == 0 ? Bool_TRUE : Bool_FALSE) == UINT32_MAX)   /* ⟦顶部一行固定|top row pinned⟧ */
                return failed("particle");

    /* ⟦仅结构边：网格只能因撕裂而改变。|Structural edges only: the tear has to be the only way the mesh changes.⟧ */
    for (uint32_t row = 0; row < ROWS; row++)
        for (uint32_t col = 0; col < COLS; col++) {
            uint32_t i = row * COLS + col;
            if (col + 1 < COLS &&
                !soft_body_add_distance_constraint(world, sheet, i, i + 1, COMPLIANCE)._0)
                return failed("right edge");
            if (row + 1 < ROWS &&
                !soft_body_add_distance_constraint(world, sheet, i, i + COLS, COMPLIANCE)._0)
                return failed("down edge");
        }

    /* ⟦这个数字是应变比，不是长度：0.25 表示比静止长度长 25 %。|The number is a strain ratio, not a length: 0.25 means 25 % longer than rest.⟧ */
    if (!soft_body_set_tear_strain(world, sheet, TEAR_STRAIN, 1)._0)
        return failed("tear_strain");
    if (!soft_body_set_self_collision(world, sheet, 0.1, 0.0)._0)
        return failed("self_collision");
    /* ⟦四倍世界重力，使布片在帧预算内撕裂。|Four times world gravity, so the sheet tears inside the frame budget.⟧ */
    if (!soft_body_set_gravity(world, sheet, (struct Vec3){ 0.0, -39.24, 0.0 })._0)
        return failed("gravity");
    for (uint32_t col = 0; col < COLS; col++) {
        uint32_t bottom = (ROWS - 1) * COLS + col;
        if (!soft_body_apply_particle_impulse(world, sheet, bottom, 0.0, -0.5, 0.0)._0)
            return failed("impulse");
    }

    /* ⟦边数就是撕裂计数器：它只会下降。|The edge count is the tear counter: it only goes down.⟧ */
    uint32_t edges = soft_body_read_edges(world, sheet, NULL, 0);
    for (uint32_t frame = 0; frame < 180; frame++) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) return failed("step");
        uint32_t now = soft_body_read_edges(world, sheet, NULL, 0);
        if (now < edges) {
            printf("frame %u: %u -> %u edges\n", frame, edges, now);
            edges = now;
        }
    }

    uint32_t particles = soft_body_particle_count(world, sheet);   /* ⟦仍为 120|still 120⟧ */
    uint32_t faces = soft_body_read_triangles(world, sheet, NULL, 0);
    double strain[2 * COLS * ROWS];
    if (edges > 2 * COLS * ROWS) return failed("strain buffer");
    uint32_t read = soft_body_read_stress(world, sheet, strain, edges);
    double worst = 0.0;
    for (uint32_t e = 0; e < read; e++)
        if (strain[e] > worst) worst = strain[e];
    printf("%u particles, %u edges, %u faces, max strain %.3f\n",
           particles, edges, faces, worst);

    world_destroy(world);
    return 0;
}"##;

const TR_S6_SCENE_RUST: &str = r##"// ⟦从 Rust 宿主实现的同一撕裂布片：应变阈值、四倍|The same tearing sheet from a Rust host: the strain threshold, the four-times⟧
// ⟦重力下拉，以及只会下降的边数。|gravity pull, and the edge count that only goes down.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool {
    _0: u8,
}

const BOOL_TRUE: Bool = Bool { _0: 1 };
const BOOL_FALSE: Bool = Bool { _0: 0 };

#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

struct WorldHandle {
    _private: [u8; 0],
}

const COLS: u32 = 12;
const ROWS: u32 = 10;
const PARTICLES: usize = (COLS * ROWS) as usize;
const SPACING: f64 = 0.25;
const MASS: f64 = 0.1;
const TOP_Y: f64 = 3.0;
const COMPLIANCE: f64 = 2.0e-3;   // ⟦软边：可以拉伸|soft edges: they can stretch⟧
const TEAR_STRAIN: f64 = 0.25;    // ⟦拉伸超过 25 % 时断裂|break above 25 % stretch⟧

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const core::ffi::c_char;

    fn soft_body_create(world: *mut WorldHandle, gravity: Vec3) -> u32;
    fn soft_body_configure_solver(world: *mut WorldHandle, id: u32, solver_mode: u32,
                                  iterations: u32, compliance: f64) -> Bool;
    fn soft_body_add_particle(world: *mut WorldHandle, id: u32, x: f64, y: f64, z: f64,
                              mass: f64, pinned: Bool) -> u32;
    fn soft_body_add_distance_constraint(world: *mut WorldHandle, id: u32, a: u32, b: u32,
                                         compliance: f64) -> Bool;
    fn soft_body_set_tear_strain(world: *mut WorldHandle, id: u32, strain_to_break: f64,
                                 enabled: u8) -> Bool;
    fn soft_body_set_self_collision(world: *mut WorldHandle, id: u32, radius: f64,
                                    stiffness: f64) -> Bool;
    fn soft_body_set_gravity(world: *mut WorldHandle, id: u32, gravity: Vec3) -> Bool;
    fn soft_body_apply_particle_impulse(world: *mut WorldHandle, id: u32, index: u32,
                                        fx: f64, fy: f64, fz: f64) -> Bool;
    fn soft_body_read_edges(world: *const WorldHandle, id: u32, out_edges: *mut u32,
                            capacity: u32) -> u32;
    fn soft_body_read_triangles(world: *const WorldHandle, id: u32, out_tris: *mut u32,
                                capacity: u32) -> u32;
    fn soft_body_read_stress(world: *const WorldHandle, id: u32, out_strain: *mut f64,
                             capacity: u32) -> u32;
    fn soft_body_particle_count(world: *const WorldHandle, id: u32) -> u32;
}

fn last_error() -> String {
    unsafe {
        let text = last_error_message();
        if text.is_null() {
            return String::from("no message");
        }
        core::ffi::CStr::from_ptr(text).to_string_lossy().into_owned()
    }
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            eprintln!("world: {}", last_error());
            return;
        }

        // ⟦XPBD，8 次迭代，软边：可拉伸的正是这些边。|XPBD with 8 passes and soft edges: those edges are what can stretch.⟧
        let sheet = soft_body_create(world, Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if sheet == u32::MAX {
            eprintln!("soft_body_create: {}", last_error());
            world_destroy(world);
            return;
        }
        if soft_body_configure_solver(world, sheet, 1, 8, COMPLIANCE)._0 == 0 {
            eprintln!("solver: {}", last_error());
            world_destroy(world);
            return;
        }

        for row in 0..ROWS {
            for col in 0..COLS {
                let particle = soft_body_add_particle(
                    world, sheet,
                    col as f64 * SPACING, TOP_Y - row as f64 * SPACING, 0.0, MASS,
                    if row == 0 { BOOL_TRUE } else { BOOL_FALSE },   // ⟦整行顶部固定|whole top row pinned⟧
                );
                if particle == u32::MAX {
                    eprintln!("particle: {}", last_error());
                    world_destroy(world);
                    return;
                }
            }
        }

        // ⟦仅结构边：网格只能因撕裂而改变。|Structural edges only: the tear has to be the only way the mesh changes.⟧
        for row in 0..ROWS {
            for col in 0..COLS {
                let i = row * COLS + col;
                if col + 1 < COLS
                    && soft_body_add_distance_constraint(world, sheet, i, i + 1,
                                                         COMPLIANCE)._0 == 0
                {
                    eprintln!("right edge: {}", last_error());
                    world_destroy(world);
                    return;
                }
                if row + 1 < ROWS
                    && soft_body_add_distance_constraint(world, sheet, i, i + COLS,
                                                         COMPLIANCE)._0 == 0
                {
                    eprintln!("down edge: {}", last_error());
                    world_destroy(world);
                    return;
                }
            }
        }

        // ⟦这个数字是应变比，不是长度：0.25 表示比静止长度长 25 %。|The number is a strain ratio, not a length: 0.25 means 25 % longer than rest.⟧
        if soft_body_set_tear_strain(world, sheet, TEAR_STRAIN, 1)._0 == 0 {
            eprintln!("tear_strain: {}", last_error());
            world_destroy(world);
            return;
        }
        if soft_body_set_self_collision(world, sheet, 0.1, 0.0)._0 == 0 {
            eprintln!("self_collision: {}", last_error());
            world_destroy(world);
            return;
        }
        // ⟦四倍世界重力，使布片在帧预算内撕裂。|Four times world gravity, so the sheet tears inside the frame budget.⟧
        if soft_body_set_gravity(world, sheet, Vec3 { x: 0.0, y: -39.24, z: 0.0 })._0 == 0 {
            eprintln!("gravity: {}", last_error());
            world_destroy(world);
            return;
        }
        for col in 0..COLS {
            let bottom = (ROWS - 1) * COLS + col;
            if soft_body_apply_particle_impulse(world, sheet, bottom, 0.0, -0.5, 0.0)._0 == 0 {
                eprintln!("impulse: {}", last_error());
                world_destroy(world);
                return;
            }
        }

        // ⟦边数就是撕裂计数器：它只会下降。|The edge count is the tear counter: it only goes down.⟧
        let mut edges = soft_body_read_edges(world, sheet, core::ptr::null_mut(), 0);
        for frame in 0..180 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                eprintln!("step {}: {}", frame, last_error());
                world_destroy(world);
                return;
            }
            let now = soft_body_read_edges(world, sheet, core::ptr::null_mut(), 0);
            if now < edges {
                println!("frame {}: {} -> {} edges", frame, edges, now);
                edges = now;
            }
        }

        let particles = soft_body_particle_count(world, sheet);   // ⟦仍为 120|still 120⟧
        let faces = soft_body_read_triangles(world, sheet, core::ptr::null_mut(), 0);
        let mut strain = vec![0.0f64; edges as usize];
        let read = soft_body_read_stress(world, sheet, strain.as_mut_ptr(), edges);
        let mut worst = 0.0f64;
        for value in strain.iter().take(read as usize) {
            if *value > worst {
                worst = *value;
            }
        }
        println!("{} particles, {} edges, {} faces, max strain {:.3}",
                 particles, edges, faces, worst);

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc tear.rs --edition 2024 -L target/release -lmps                    （Linux、macOS）|rustc tear.rs --edition 2024 -L target/release -lmps                    (Linux, macOS)⟧
//        ⟦rustc tear.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  （Windows）|rustc tear.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  (Windows)⟧"##;

/// Tearing tutorial — a strain threshold, the break at the top of a step, and
/// the topology that survives it.
///
/// Prose lives in `i18n/locales/*.ftl` (`tr-*`); the Java snippets live in the
/// constants above so the site's i18n pipeline can never mangle a brace.
pub fn TearTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-tear", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("tr-tag") } }
                    h1 { class: "page-title", { t!("tr-title") } }
                    p { class: "page-desc", { t!("tr-desc") } }
                }
                div { class: "page-index", "T·20" }
            }

            // ── Opening ─────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("tr-intro") } }
            }

            // ── 1. Strain, not length ───────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tr-s1-title") } }
                p { class: "p-lead", { t!("tr-s1-p1") } }
                p { class: "p-muted", { t!("tr-s1-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("tr-s1-t-h1") } }
                            th { { t!("tr-s1-t-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("tr-s1-r1c1") } }
                                td { { t!("tr-s1-r1c2") } }
                            }
                            tr {
                                td { { t!("tr-s1-r2c1") } }
                                td { { t!("tr-s1-r2c2") } }
                            }
                            tr {
                                td { { t!("tr-s1-r3c1") } }
                                td { { t!("tr-s1-r3c2") } }
                            }
                            tr {
                                td { { t!("tr-s1-r4c1") } }
                                td { { t!("tr-s1-r4c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("tr-s1-p3") } }
            }

            // ── 2. Switch, invalid values, criterion ────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tr-s2-title") } }
                p { class: "p-lead", { t!("tr-s2-p1") } }
                p { class: "p-muted", { t!("tr-s2-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(TR_S2_SET) } } }
                }
                p { class: "p-muted", { t!("tr-s2-p3") } }
            }

            // ── 3. Pulling the sheet ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tr-s3-title") } }
                p { class: "p-lead", { t!("tr-s3-p1") } }
                p { class: "p-muted", { t!("tr-s3-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(TR_S3_PULL) } } }
                }
                p { class: "p-muted", { t!("tr-s3-p3") } }
            }

            // ── 4. The topology after the tear ──────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tr-s4-title") } }
                p { class: "p-lead", { t!("tr-s4-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("tr-s4-t-h1") } }
                            th { { t!("tr-s4-t-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("tr-s4-r1c1") } }
                                td { { t!("tr-s4-r1c2") } }
                            }
                            tr {
                                td { { t!("tr-s4-r2c1") } }
                                td { { t!("tr-s4-r2c2") } }
                            }
                            tr {
                                td { { t!("tr-s4-r3c1") } }
                                td { { t!("tr-s4-r3c2") } }
                            }
                            tr {
                                td { { t!("tr-s4-r4c1") } }
                                td { { t!("tr-s4-r4c2") } }
                            }
                            tr {
                                td { { t!("tr-s4-r5c1") } }
                                td { { t!("tr-s4-r5c2") } }
                            }
                        }
                    }
                }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(TR_S4_READ) } } }
                }
                p { class: "p-muted", { t!("tr-s4-p2") } }
                p { class: "p-muted", { t!("tr-s4-p3") } }
                p { class: "p-muted", { t!("tr-s4-p4") } }
            }

            // ── 5. Ductile against brittle ──────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tr-s5-title") } }
                p { class: "p-lead", { t!("tr-s5-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("tr-s5-t-h1") } }
                            th { { t!("tr-s5-t-h2") } }
                            th { { t!("tr-s5-t-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("tr-s5-r1c1") } }
                                td { { t!("tr-s5-r1c2") } }
                                td { { t!("tr-s5-r1c3") } }
                            }
                            tr {
                                td { { t!("tr-s5-r2c1") } }
                                td { { t!("tr-s5-r2c2") } }
                                td { { t!("tr-s5-r2c3") } }
                            }
                            tr {
                                td { { t!("tr-s5-r3c1") } }
                                td { { t!("tr-s5-r3c2") } }
                                td { { t!("tr-s5-r3c3") } }
                            }
                            tr {
                                td { { t!("tr-s5-r4c1") } }
                                td { { t!("tr-s5-r4c2") } }
                                td { { t!("tr-s5-r4c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("tr-s5-p2") } }
            }

            // ── 6. Complete scene ───────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tr-s6-title") } }
                p { class: "p-lead", { t!("tr-s6-p1") } }
                // The same scene in four hosts: C, Java/JNI, Java/FFM and Rust.
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(TR_S6_SCENE_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(TR_S6_SCENE) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(TR_S6_SCENE_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(TR_S6_SCENE_RUST) } } }
                }
                p { class: "p-muted", { t!("tr-s6-p2") } }
                p { class: "p-muted", { t!("tr-s6-p3") } }
            }


        // ── 7. The solid experiments and the vertex renderer ─────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tr-s7-title") } }
            p { { t!("tr-s7-p1") } }
            p { class: "p-muted", { t!("tr-s7-p2") } }
            p { class: "p-muted", { t!("tr-s7-p3") } }
        }

        }
    }
}
