use dioxus::prelude::*;
use dioxus_i18n::t;

// The Java stays in module-level constants: a literal inside `rsx!` is parsed as
// a format string, so the braces of a class body would start an interpolation.
// Every C name below is in the generated header; every Java name is a JNI entry
// in crates/mps-jni.

const CL_S1_GRID: &str = r##"private static final int    COLS = 12;
private static final int    ROWS = 10;
private static final double SPACING = 0.25;
private static final double MASS = 0.1;
private static final double TOP_Y = 3.0;

private static int build(long world) {
    long created = softBodyCreate(world, 0, -9.81, 0);     // ⟦从 MassSpring 开始|starts on MassSpring⟧
    if (created < 0) throw new IllegalStateException("softBodyCreate: " + abiLastErrorCode());
    int id = (int) created;                                // ⟦基于 id 的调用使用 int|the id-based calls take an int⟧

    // ⟦XPBD 模式：下面的边是距离约束，而不是弹簧。|XPBD mode: the edges below are distance constraints, not springs.⟧
    if (!softBodyConfigureSolver(world, id, 1, 8, 0.0))
        throw new IllegalStateException("configureSolver: " + abiLastErrorCode());

    // ⟦XY 平面中的行优先网格，从 TOP_Y 向下悬挂。|Row-major grid in the XY plane, hanging down from TOP_Y.⟧
    for (int row = 0; row < ROWS; row++) {
        for (int col = 0; col < COLS; col++) {
            boolean pin = row == 0 && (col == 0 || col == COLS - 1);   // ⟦顶部两个角|two top corners⟧
            long particle = softBodyAddParticle(world, id,
                    col * SPACING, TOP_Y - row * SPACING, 0.0, MASS, pin ? 1 : 0);
            if (particle < 0)
                throw new IllegalStateException("addParticle: " + abiLastErrorCode());
        }
    }

    // ⟦结构边：右侧和下方相邻粒子，静止长度取自平面网格。|Structural edges: right and down neighbours, rest length from the flat grid.⟧
    for (int row = 0; row < ROWS; row++) {
        for (int col = 0; col < COLS; col++) {
            int i = row * COLS + col;
            if (col + 1 < COLS && !softBodyAddDistanceConstraint(world, id, i, i + 1, 0.0))
                throw new IllegalStateException("right edge: " + abiLastErrorCode());
            if (row + 1 < ROWS && !softBodyAddDistanceConstraint(world, id, i, i + COLS, 0.0))
                throw new IllegalStateException("down edge: " + abiLastErrorCode());
        }
    }
    return id;
}"##;

const CL_S2_STEP: &str = r##"// ⟦该体已经处于 XPBD 模式；一次世界步进求解所有软体。|The body is already in XPBD mode; one world step solves every soft body.⟧
for (int frame = 0; frame < 240; frame++) {
    worldStep(world, 1.0 / 60.0);                   // ⟦dt 必须位于 (0, 1]|dt must be in (0, 1]⟧
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
}

// ⟦保留的兼容入口从不推进该体：|Reserved compatibility entries never advance the body:⟧
// ⟦softBodyStepMassSpring(world, cloth, 1.0 / 60.0) 返回 ERR_UNSUPPORTED (5)。|softBodyStepMassSpring(world, cloth, 1.0 / 60.0) returns ERR_UNSUPPORTED (5).⟧"##;

const CL_S3_BENDING: &str = r##"// ⟦弯曲：每个单元的两条对角线，每条都是硬距离约束。|Bending: both diagonals of every cell, each a hard distance constraint.⟧
for (int row = 0; row + 1 < ROWS; row++) {
    for (int col = 0; col + 1 < COLS; col++) {
        int i = row * COLS + col;
        if (!softBodyAddBending(world, cloth, i, i + COLS + 1))
            throw new IllegalStateException("bend: " + abiLastErrorCode());
        if (!softBodyAddBending(world, cloth, i + 1, i + COLS))
            throw new IllegalStateException("bend: " + abiLastErrorCode());
    }
}

// ⟦设置函数按插入顺序对约束计数；添加调用返回布尔值。|The setters count constraints in insertion order; the add calls return a boolean.⟧
int structural = ROWS * (COLS - 1) + COLS * (ROWS - 1);
if (!softBodySetDistanceConstraintCompliance(world, cloth, structural, 1.0e-4))   // ⟦第一条弯曲边|first bend edge⟧
    throw new IllegalStateException("compliance: " + abiLastErrorCode());

if (!softBodySetDamping(world, cloth, 0.02))                 // ⟦每步损失 2 % 速度|2 % velocity loss per step⟧
    throw new IllegalStateException("damping: " + abiLastErrorCode());
if (softBodySetSubsteps(world, cloth, 2) == 0)               // ⟦额外遍数，上限为 4|extra passes, capped at 4⟧
    throw new IllegalStateException("substeps: " + abiLastErrorCode());"##;

const CL_S4_ENV: &str = r##"// ⟦沿 +Z 的稳定风：8 m/s^2 的加速度，0.2 /s 的线性阻力。|A steady wind along +Z: 8 m/s^2 of acceleration, 0.2 /s of linear drag.⟧
if (!softBodyApplyWind(world, cloth, 0, 0, 8.0, 0.2))
    throw new IllegalStateException("wind: " + abiLastErrorCode());

// ⟦半径 0.1 m 的粒子球；刚度 0 是硬排斥。|Particle spheres of radius 0.1 m; 0 stiffness is a hard repulsion.⟧
if (!softBodySetSelfCollision(world, cloth, 0.1, 0.0))
    throw new IllegalStateException("selfCollision: " + abiLastErrorCode());"##;

const CL_S5_READ: &str = r##"// ⟦先探测总数：空输出且容量为 0 时不写入任何内容。|Probe the total first: a null output and capacity 0 write nothing.⟧
int n = softBodyReadParticles(world, cloth, 0L, 0L, 0);
if (n <= 0) throw new IllegalStateException("readParticles: " + abiLastErrorCode());

MemorySegment pos = arena.allocate(24L * n, 8);      // ⟦Vec3 = 3 x f64|Vec3 = 3 x f64⟧
MemorySegment inv = arena.allocate(8L * n, 8);       // ⟦0.0 = 已固定|0.0 = pinned⟧
int copied = softBodyReadParticles(world, cloth, pos.address(), inv.address(), n);
if (copied != n) throw new IllegalStateException("readParticles: " + abiLastErrorCode());

for (int i = 0; i < n; i++) {
    if (inv.get(ValueLayout.JAVA_DOUBLE, 8L * i) == 0.0) continue;   // ⟦锚点：不移动|anchor: no motion⟧
    double x = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i);
    double y = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8);
    double z = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 16);
    // ⟦把粒子 i 的 (x, y, z) 上传给渲染器|upload (x, y, z) for particle i to the renderer⟧
}"##;

const CL_S6_SCENE: &str = r##"// ⟦Flag.java — 一块 12 x 10 的布，由顶部两个角固定。|Flag.java — a 12 x 10 cloth pinned by its two top corners.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class Flag {
    private static final int    COLS = 12;
    private static final int    ROWS = 10;
    private static final double SPACING = 0.25;
    private static final double MASS = 0.1;
    private static final double TOP_Y = 3.0;

    public static void main(String[] args) {
        System.load(args[0]);                       // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧
        long world = worldCreate(0, -9.81, 0);
        int cloth = build(world);

        if (!softBodyApplyWind(world, cloth, 0, 0, 8.0, 0.2))
            throw new IllegalStateException("wind: " + abiLastErrorCode());
        if (!softBodySetSelfCollision(world, cloth, 0.1, 0.0))
            throw new IllegalStateException("selfCollision: " + abiLastErrorCode());
        if (!softBodySetDamping(world, cloth, 0.02))
            throw new IllegalStateException("damping: " + abiLastErrorCode());
        if (softBodySetSubsteps(world, cloth, 2) == 0)
            throw new IllegalStateException("substeps: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            for (int frame = 0; frame < 240; frame++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
            }

            int n = softBodyReadParticles(world, cloth, 0L, 0L, 0);
            MemorySegment pos = arena.allocate(24L * n, 8);
            MemorySegment inv = arena.allocate(8L * n, 8);
            if (softBodyReadParticles(world, cloth, pos.address(), inv.address(), n) != n)
                throw new IllegalStateException("readParticles: " + abiLastErrorCode());

            // ⟦粒子 0 是固定的左上角；最后一行是自由的。|Particle 0 is the pinned top-left corner; the last row is free.⟧
            MemorySegment anchor = arena.allocate(24);
            if (!softBodyGetParticle(world, cloth, 0, anchor.address(), 0L))
                throw new IllegalStateException("particle 0: " + abiLastErrorCode());
            int free = (ROWS - 1) * COLS + (COLS - 1);
            System.out.printf("pinned corner (%.3f, %.3f), inv mass %.1f%n",
                    anchor.get(ValueLayout.JAVA_DOUBLE, 0),
                    anchor.get(ValueLayout.JAVA_DOUBLE, 8),
                    inv.get(ValueLayout.JAVA_DOUBLE, 0));
            System.out.printf("free bottom corner z %.3f m%n",
                    pos.get(ValueLayout.JAVA_DOUBLE, 24L * free + 16));
        } finally {
            worldDestroy(world);
        }
    }

    private static int build(long world) {
        long created = softBodyCreate(world, 0, -9.81, 0);     // ⟦从 MassSpring 开始|starts on MassSpring⟧
        if (created < 0) throw new IllegalStateException("softBodyCreate: " + abiLastErrorCode());
        int id = (int) created;                                // ⟦基于 id 的调用使用 int|the id-based calls take an int⟧
        if (!softBodyConfigureSolver(world, id, 1, 8, 0.0))     // ⟦XPBD，刚性边|XPBD, rigid edges⟧
            throw new IllegalStateException("configureSolver: " + abiLastErrorCode());

        for (int row = 0; row < ROWS; row++) {
            for (int col = 0; col < COLS; col++) {
                boolean pin = row == 0 && (col == 0 || col == COLS - 1);
                long particle = softBodyAddParticle(world, id,
                        col * SPACING, TOP_Y - row * SPACING, 0.0, MASS, pin ? 1 : 0);
                if (particle < 0)
                    throw new IllegalStateException("addParticle: " + abiLastErrorCode());
            }
        }

        for (int row = 0; row < ROWS; row++) {
            for (int col = 0; col < COLS; col++) {
                int i = row * COLS + col;
                if (col + 1 < COLS && !softBodyAddDistanceConstraint(world, id, i, i + 1, 0.0))
                    throw new IllegalStateException("right edge: " + abiLastErrorCode());
                if (row + 1 < ROWS && !softBodyAddDistanceConstraint(world, id, i, i + COLS, 0.0))
                    throw new IllegalStateException("down edge: " + abiLastErrorCode());
            }
        }

        for (int row = 0; row + 1 < ROWS; row++) {
            for (int col = 0; col + 1 < COLS; col++) {
                int i = row * COLS + col;
                if (!softBodyAddBending(world, id, i, i + COLS + 1))
                    throw new IllegalStateException("bend: " + abiLastErrorCode());
                if (!softBodyAddBending(world, id, i + 1, i + COLS))
                    throw new IllegalStateException("bend: " + abiLastErrorCode());
                if (!softBodyAddTriangle(world, id, i, i + COLS + 1, i + 1))
                    throw new IllegalStateException("face: " + abiLastErrorCode());
                if (!softBodyAddTriangle(world, id, i, i + COLS, i + COLS + 1))
                    throw new IllegalStateException("face: " + abiLastErrorCode());
            }
        }
        return id;
    }
}"##;

const CL_S6_SCENE_FFM: &str = r##"// ⟦FlagFfm.java — 同一面旗，没有绑定层：每个入口都是 C 符号|FlagFfm.java — the same flag with no binding layer: every entry is a C symbol⟧
// ⟦在运行时查找，而 abi_supports_ffm 来自 mps_ffm 探测。|looked up at run time, and abi_supports_ffm comes from the mps_ffm probe.⟧
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class FlagFfm {
    private static final int    COLS = 12;
    private static final int    ROWS = 10;
    private static final double SPACING = 0.25;
    private static final double MASS = 0.1;
    private static final double TOP_Y = 3.0;

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            C_DOUBLE.withName("x"), C_DOUBLE.withName("y"), C_DOUBLE.withName("z"));
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);  // ⟦struct Bool|struct Bool⟧

    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    // ⟦结构体返回值通过分配器交回的段返回。|A struct return arrives in a segment the allocator hands back.⟧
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
            MethodHandle addBending = fn(lib, "soft_body_add_bending",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT));
            MethodHandle addTriangle = fn(lib, "soft_body_add_triangle",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_INT));
            MethodHandle applyWind = fn(lib, "soft_body_apply_wind",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, VEC3, C_DOUBLE));
            MethodHandle setSelfCollision = fn(lib, "soft_body_set_self_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE));
            MethodHandle setDamping = fn(lib, "soft_body_set_damping",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE));
            MethodHandle setSubsteps = fn(lib, "soft_body_set_substeps",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle readParticles = fn(lib, "soft_body_read_particles",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle getParticle = fn(lib, "soft_body_get_particle",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, ADDRESS, ADDRESS));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            try {
                int cloth = (int) bodyCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
                if (cloth < 0)
                    throw new IllegalStateException("softBodyCreate: " + (int) lastCode.invokeExact());
                if (!ok((MemorySegment) configure.invokeExact(
                        (SegmentAllocator) arena, world, cloth, 1, 8, 0.0)))
                    throw new IllegalStateException("configureSolver: " + (int) lastCode.invokeExact());

                MemorySegment free = arena.allocate(BOOL);
                free.set(JAVA_BYTE, 0L, (byte) 0);
                MemorySegment pinned = arena.allocate(BOOL);
                pinned.set(JAVA_BYTE, 0L, (byte) 1);

                for (int row = 0; row < ROWS; row++) {
                    for (int col = 0; col < COLS; col++) {
                        boolean pin = row == 0 && (col == 0 || col == COLS - 1);
                        int particle = (int) addParticle.invokeExact(world, cloth,
                                col * SPACING, TOP_Y - row * SPACING, 0.0, MASS,
                                pin ? pinned : free);
                        if (particle < 0)
                            throw new IllegalStateException("addParticle: " + (int) lastCode.invokeExact());
                    }
                }

                for (int row = 0; row < ROWS; row++) {
                    for (int col = 0; col < COLS; col++) {
                        int i = row * COLS + col;
                        if (col + 1 < COLS && !ok((MemorySegment) addDistance.invokeExact(
                                (SegmentAllocator) arena, world, cloth, i, i + 1, 0.0)))
                            throw new IllegalStateException("right edge: " + (int) lastCode.invokeExact());
                        if (row + 1 < ROWS && !ok((MemorySegment) addDistance.invokeExact(
                                (SegmentAllocator) arena, world, cloth, i, i + COLS, 0.0)))
                            throw new IllegalStateException("down edge: " + (int) lastCode.invokeExact());
                    }
                }

                for (int row = 0; row + 1 < ROWS; row++) {
                    for (int col = 0; col + 1 < COLS; col++) {
                        int i = row * COLS + col;
                        if (!ok((MemorySegment) addBending.invokeExact(
                                (SegmentAllocator) arena, world, cloth, i, i + COLS + 1)))
                            throw new IllegalStateException("bend: " + (int) lastCode.invokeExact());
                        if (!ok((MemorySegment) addBending.invokeExact(
                                (SegmentAllocator) arena, world, cloth, i + 1, i + COLS)))
                            throw new IllegalStateException("bend: " + (int) lastCode.invokeExact());
                        if (!ok((MemorySegment) addTriangle.invokeExact(
                                (SegmentAllocator) arena, world, cloth, i, i + COLS + 1, i + 1)))
                            throw new IllegalStateException("face: " + (int) lastCode.invokeExact());
                        if (!ok((MemorySegment) addTriangle.invokeExact(
                                (SegmentAllocator) arena, world, cloth, i, i + COLS, i + COLS + 1)))
                            throw new IllegalStateException("face: " + (int) lastCode.invokeExact());
                    }
                }

                if (!ok((MemorySegment) applyWind.invokeExact(
                        (SegmentAllocator) arena, world, cloth, vec(arena, 0.0, 0.0, 8.0), 0.2)))
                    throw new IllegalStateException("wind: " + (int) lastCode.invokeExact());
                if (!ok((MemorySegment) setSelfCollision.invokeExact(
                        (SegmentAllocator) arena, world, cloth, 0.1, 0.0)))
                    throw new IllegalStateException("selfCollision: " + (int) lastCode.invokeExact());
                if (!ok((MemorySegment) setDamping.invokeExact(
                        (SegmentAllocator) arena, world, cloth, 0.02)))
                    throw new IllegalStateException("damping: " + (int) lastCode.invokeExact());
                if ((int) setSubsteps.invokeExact(world, cloth, 2) == 0)
                    throw new IllegalStateException("substeps: " + (int) lastCode.invokeExact());

                for (int frame = 0; frame < 240; frame++) {
                    worldStep.invokeExact(world, 1.0 / 60.0);
                    int code = (int) lastCode.invokeExact();
                    if (code != 0)
                        throw new IllegalStateException("step " + frame + ": " + code);
                }

                int n = (int) readParticles.invokeExact(world, cloth,
                        MemorySegment.NULL, MemorySegment.NULL, 0);
                MemorySegment pos = arena.allocate(24L * n, 8);
                MemorySegment inv = arena.allocate(8L * n, 8);
                if ((int) readParticles.invokeExact(world, cloth, pos, inv, n) != n)
                    throw new IllegalStateException("readParticles: " + (int) lastCode.invokeExact());

                MemorySegment anchor = arena.allocate(24);
                if (!ok((MemorySegment) getParticle.invokeExact(
                        (SegmentAllocator) arena, world, cloth, 0, anchor, MemorySegment.NULL)))
                    throw new IllegalStateException("particle 0: " + (int) lastCode.invokeExact());
                int freeCorner = (ROWS - 1) * COLS + (COLS - 1);
                System.out.printf("pinned corner (%.3f, %.3f), inv mass %.1f%n",
                        anchor.get(C_DOUBLE, 0L), anchor.get(C_DOUBLE, 8L), inv.get(C_DOUBLE, 0L));
                System.out.printf("free bottom corner z %.3f m%n",
                        pos.get(C_DOUBLE, 24L * freeCorner + 16));
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const CL_S6_SCENE_C: &str = r##"/* ⟦完整场景，C 接口：一块 12 x 10 的布，由顶部两个角固定。|Complete scene, C surface: a 12 x 10 cloth pinned by its two top corners.⟧
   ⟦构建：cc cloth.c -I crates/mps-core/include -L target/release -lmps|build: cc cloth.c -I crates/mps-core/include -L target/release -lmps⟧ */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define COLS 12
#define ROWS 10
#define PARTICLES (COLS * ROWS)

static const double SPACING = 0.25;
static const double MASS = 0.1;
static const double TOP_Y = 3.0;

static int failed(const char *what) {
    fprintf(stderr, "%s: %s\n", what, last_error_message());
    return 1;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return failed("world");

    /* ⟦该体从 MassSpring 开始；切换开关后边才是 XPBD|The body starts in MassSpring; the switch is what makes the edges XPBD⟧
       ⟦距离约束，而不是弹簧。|distance constraints instead of springs.⟧ */
    uint32_t cloth = soft_body_create(world, (struct Vec3){ 0.0, -9.81, 0.0 });
    if (cloth == UINT32_MAX) return failed("soft_body_create");
    if (!soft_body_configure_solver(world, cloth, 1, 8, 0.0)._0) return failed("solver");

    /* ⟦XY 平面中的行优先网格，从 TOP_Y 向下悬挂。|Row-major grid in the XY plane, hanging down from TOP_Y.⟧ */
    for (uint32_t row = 0; row < ROWS; row++) {
        for (uint32_t col = 0; col < COLS; col++) {
            int pin = row == 0 && (col == 0 || col == COLS - 1);   /* ⟦顶部两个角|two top corners⟧ */
            if (soft_body_add_particle(world, cloth,
                    col * SPACING, TOP_Y - row * SPACING, 0.0, MASS,
                    pin ? Bool_TRUE : Bool_FALSE) == UINT32_MAX)
                return failed("add_particle");
        }
    }

    /* ⟦结构边：右侧和下方相邻粒子，静止长度取自平面网格。|Structural edges: right and down neighbours, rest length from the flat grid.⟧ */
    for (uint32_t row = 0; row < ROWS; row++) {
        for (uint32_t col = 0; col < COLS; col++) {
            uint32_t i = row * COLS + col;
            if (col + 1 < COLS &&
                !soft_body_add_distance_constraint(world, cloth, i, i + 1, 0.0)._0)
                return failed("right edge");
            if (row + 1 < ROWS &&
                !soft_body_add_distance_constraint(world, cloth, i, i + COLS, 0.0)._0)
                return failed("down edge");
        }
    }

    /* ⟦弯曲：每个单元的两条对角线；两个三角形封闭表面。|Bending: both diagonals of every cell; the two triangles close the surface.⟧ */
    for (uint32_t row = 0; row + 1 < ROWS; row++) {
        for (uint32_t col = 0; col + 1 < COLS; col++) {
            uint32_t i = row * COLS + col;
            if (!soft_body_add_bending(world, cloth, i, i + COLS + 1)._0) return failed("bend");
            if (!soft_body_add_bending(world, cloth, i + 1, i + COLS)._0) return failed("bend");
            if (!soft_body_add_triangle(world, cloth, i, i + COLS + 1, i + 1)._0)
                return failed("face");
            if (!soft_body_add_triangle(world, cloth, i, i + COLS, i + COLS + 1)._0)
                return failed("face");
        }
    }

    /* ⟦沿 +Z 的稳定风：8 m/s^2 的加速度，0.2 /s 的线性阻力。|A steady wind along +Z: 8 m/s^2 of acceleration, 0.2 /s of linear drag.⟧ */
    if (!soft_body_apply_wind(world, cloth, (struct Vec3){ 0.0, 0.0, 8.0 }, 0.2)._0)
        return failed("wind");
    /* ⟦半径 0.1 m 的粒子球；刚度 0 是硬排斥。|Particle spheres of radius 0.1 m; 0 stiffness is a hard repulsion.⟧ */
    if (!soft_body_set_self_collision(world, cloth, 0.1, 0.0)._0)
        return failed("self_collision");
    if (!soft_body_set_damping(world, cloth, 0.02)._0) return failed("damping");
    if (soft_body_set_substeps(world, cloth, 2) == 0) return failed("substeps");

    for (uint32_t frame = 0; frame < 240; frame++) {
        world_step(world, 1.0 / 60.0);                 /* ⟦dt 必须位于 (0, 1]|dt must be in (0, 1]⟧ */
        if (last_error_code() != ERR_OK) return failed("step");
    }

    /* ⟦先探测总数：空输出且容量为 0 时不写入任何内容。|Probe the total first: a null output and capacity 0 write nothing.⟧ */
    uint32_t n = soft_body_read_particles(world, cloth, NULL, NULL, 0);
    if (n != PARTICLES) return failed("read_particles");

    struct Vec3 pos[PARTICLES];
    double inv[PARTICLES];
    if (soft_body_read_particles(world, cloth, pos, inv, n) != n)
        return failed("read_particles");

    /* ⟦粒子 0 是固定的左上角；最后一行是自由的。|Particle 0 is the pinned top-left corner; the last row is free.⟧ */
    struct Vec3 anchor;
    if (!soft_body_get_particle(world, cloth, 0, &anchor, NULL)._0)
        return failed("particle 0");
    uint32_t free_corner = (ROWS - 1) * COLS + (COLS - 1);
    printf("pinned corner (%.3f, %.3f), inv mass %.1f\n", anchor.x, anchor.y, inv[0]);
    printf("free bottom corner z %.3f m\n", pos[free_corner].z);

    world_destroy(world);
    return 0;
}"##;

const CL_S6_SCENE_RUST: &str = r##"// ⟦来自 Rust 宿主的同一面旗：网格、XPBD 约束和|The same flag from a Rust host: the grid, the XPBD constraints and the⟧
// ⟦读回，世界 cdylib 已链接，结构体为手动声明。|read-back, with the world cdylib linked and the structs declared by hand.⟧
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
    fn soft_body_add_bending(world: *mut WorldHandle, id: u32, p: u32, q: u32) -> Bool;
    fn soft_body_add_triangle(world: *mut WorldHandle, id: u32, a: u32, b: u32, c: u32) -> Bool;
    fn soft_body_apply_wind(world: *mut WorldHandle, id: u32, accel: Vec3, drag: f64) -> Bool;
    fn soft_body_set_self_collision(world: *mut WorldHandle, id: u32, radius: f64,
                                    stiffness: f64) -> Bool;
    fn soft_body_set_damping(world: *mut WorldHandle, id: u32, damping: f64) -> Bool;
    fn soft_body_set_substeps(world: *mut WorldHandle, id: u32, n: u32) -> u32;
    fn soft_body_read_particles(world: *const WorldHandle, id: u32, out_pos: *mut Vec3,
                                out_inv_mass: *mut f64, capacity: u32) -> u32;
    fn soft_body_get_particle(world: *const WorldHandle, id: u32, index: u32,
                              out_pos: *mut Vec3, out_vel: *mut Vec3) -> Bool;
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

        // ⟦该体从 MassSpring 开始；这个开关使边成为 XPBD|The body starts in MassSpring; this switch makes the edges XPBD⟧
        // ⟦距离约束，而不是弹簧。|distance constraints instead of springs.⟧
        let cloth = soft_body_create(world, Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if cloth == u32::MAX {
            eprintln!("soft_body_create: {}", last_error());
            world_destroy(world);
            return;
        }
        if soft_body_configure_solver(world, cloth, 1, 8, 0.0)._0 == 0 {
            eprintln!("solver: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦XY 平面中的行优先网格，从 TOP_Y 向下悬挂。|Row-major grid in the XY plane, hanging down from TOP_Y.⟧
        for row in 0..ROWS {
            for col in 0..COLS {
                let pin = row == 0 && (col == 0 || col == COLS - 1);   // ⟦顶部两个角|two top corners⟧
                let particle = soft_body_add_particle(
                    world, cloth,
                    col as f64 * SPACING, TOP_Y - row as f64 * SPACING, 0.0, MASS,
                    if pin { BOOL_TRUE } else { BOOL_FALSE },
                );
                if particle == u32::MAX {
                    eprintln!("add_particle: {}", last_error());
                    world_destroy(world);
                    return;
                }
            }
        }

        // ⟦结构边：右侧和下方相邻粒子，静止长度取自平面网格。|Structural edges: right and down neighbours, rest length from the flat grid.⟧
        for row in 0..ROWS {
            for col in 0..COLS {
                let i = row * COLS + col;
                if col + 1 < COLS
                    && soft_body_add_distance_constraint(world, cloth, i, i + 1, 0.0)._0 == 0
                {
                    eprintln!("right edge: {}", last_error());
                    world_destroy(world);
                    return;
                }
                if row + 1 < ROWS
                    && soft_body_add_distance_constraint(world, cloth, i, i + COLS, 0.0)._0 == 0
                {
                    eprintln!("down edge: {}", last_error());
                    world_destroy(world);
                    return;
                }
            }
        }

        // ⟦弯曲：每个单元的两条对角线；两个三角形封闭表面。|Bending: both diagonals of every cell; the two triangles close the surface.⟧
        for row in 0..ROWS - 1 {
            for col in 0..COLS - 1 {
                let i = row * COLS + col;
                if soft_body_add_bending(world, cloth, i, i + COLS + 1)._0 == 0
                    || soft_body_add_bending(world, cloth, i + 1, i + COLS)._0 == 0
                {
                    eprintln!("bend: {}", last_error());
                    world_destroy(world);
                    return;
                }
                if soft_body_add_triangle(world, cloth, i, i + COLS + 1, i + 1)._0 == 0
                    || soft_body_add_triangle(world, cloth, i, i + COLS, i + COLS + 1)._0 == 0
                {
                    eprintln!("face: {}", last_error());
                    world_destroy(world);
                    return;
                }
            }
        }

        // ⟦沿 +Z 的稳定风：8 m/s^2 的加速度，0.2 /s 的线性阻力。|A steady wind along +Z: 8 m/s^2 of acceleration, 0.2 /s of linear drag.⟧
        if soft_body_apply_wind(world, cloth, Vec3 { x: 0.0, y: 0.0, z: 8.0 }, 0.2)._0 == 0 {
            eprintln!("wind: {}", last_error());
            world_destroy(world);
            return;
        }
        // ⟦半径 0.1 m 的粒子球；刚度 0 是硬排斥。|Particle spheres of radius 0.1 m; 0 stiffness is a hard repulsion.⟧
        if soft_body_set_self_collision(world, cloth, 0.1, 0.0)._0 == 0 {
            eprintln!("self_collision: {}", last_error());
            world_destroy(world);
            return;
        }
        if soft_body_set_damping(world, cloth, 0.02)._0 == 0 {
            eprintln!("damping: {}", last_error());
            world_destroy(world);
            return;
        }
        if soft_body_set_substeps(world, cloth, 2) == 0 {
            eprintln!("substeps: {}", last_error());
            world_destroy(world);
            return;
        }

        for frame in 0..240 {
            world_step(world, 1.0 / 60.0);                 // ⟦dt 必须位于 (0, 1]|dt must be in (0, 1]⟧
            if last_error_code() != 0 {
                eprintln!("step {}: {}", frame, last_error());
                world_destroy(world);
                return;
            }
        }

        // ⟦先探测总数：空输出且容量为 0 时不写入任何内容。|Probe the total first: a null output and capacity 0 write nothing.⟧
        let n = soft_body_read_particles(world, cloth, core::ptr::null_mut(),
                                         core::ptr::null_mut(), 0);
        if n as usize != PARTICLES {
            eprintln!("read_particles: {}", last_error());
            world_destroy(world);
            return;
        }

        let mut pos = vec![Vec3 { x: 0.0, y: 0.0, z: 0.0 }; PARTICLES];
        let mut inv = vec![0.0f64; PARTICLES];
        if soft_body_read_particles(world, cloth, pos.as_mut_ptr(), inv.as_mut_ptr(), n) != n {
            eprintln!("read_particles: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦粒子 0 是固定的左上角；最后一行是自由的。|Particle 0 is the pinned top-left corner; the last row is free.⟧
        let mut anchor = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        if soft_body_get_particle(world, cloth, 0, &mut anchor, core::ptr::null_mut())._0 == 0 {
            eprintln!("particle 0: {}", last_error());
            world_destroy(world);
            return;
        }
        let free_corner = ((ROWS - 1) * COLS + (COLS - 1)) as usize;
        println!("pinned corner ({:.3}, {:.3}), inv mass {:.1}", anchor.x, anchor.y, inv[0]);
        println!("free bottom corner z {:.3} m", pos[free_corner].z);

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc cloth.rs --edition 2024 -L target/release -lmps                    （Linux、macOS）|rustc cloth.rs --edition 2024 -L target/release -lmps                    (Linux, macOS)⟧
//        ⟦rustc cloth.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  （Windows）|rustc cloth.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  (Windows)⟧"##;

/// Cloth tutorial — a particle grid, XPBD distance constraints, wind, read-back.
///
/// Prose lives in `i18n/locales/*.ftl` (`cl-*`); the Java snippets live in the
/// constants above so the site's i18n pipeline can never mangle a brace.
pub fn ClothTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-cloth", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("cl-tag") } }
                    h1 { class: "page-title", { t!("cl-title") } }
                    p { class: "page-desc", { t!("cl-desc") } }
                }
                div { class: "page-index", "T·16" }
            }

            // ── Opening ─────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("cl-intro") } }
            }

            // ── 1. Particles and edges ──────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s1-title") } }
                p { class: "p-lead", { t!("cl-s1-p1") } }
                p { class: "p-muted", { t!("cl-s1-p2") } }
                p { class: "p-muted", { t!("cl-s1-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(CL_S1_GRID) } } }
                }
                p { class: "p-muted", { t!("cl-s1-p4") } }
            }

            // ── 2. Solver choice and the step ───────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s2-title") } }
                p { class: "p-lead", { t!("cl-s2-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("cl-s2-th1") } }
                            th { { t!("cl-s2-th2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("cl-s2-r1c1") } }
                                td { { t!("cl-s2-r1c2") } }
                            }
                            tr {
                                td { { t!("cl-s2-r2c1") } }
                                td { { t!("cl-s2-r2c2") } }
                            }
                            tr {
                                td { { t!("cl-s2-r3c1") } }
                                td { { t!("cl-s2-r3c2") } }
                            }
                            tr {
                                td { { t!("cl-s2-r4c1") } }
                                td { { t!("cl-s2-r4c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("cl-s2-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(CL_S2_STEP) } } }
                }
            }

            // ── 3. Compliance, bending, damping ─────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s3-title") } }
                p { class: "p-lead", { t!("cl-s3-p1") } }
                p { class: "p-muted", { t!("cl-s3-p2") } }
                p { class: "p-muted", { t!("cl-s3-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(CL_S3_BENDING) } } }
                }
                p { class: "p-muted", { t!("cl-s3-p4") } }
            }

            // ── 4. Wind and self-collision ──────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s4-title") } }
                p { class: "p-lead", { t!("cl-s4-p1") } }
                p { class: "p-muted", { t!("cl-s4-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(CL_S4_ENV) } } }
                }
                p { class: "p-muted", { t!("cl-s4-p3") } }
            }

            // ── 5. Read-back ────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s5-title") } }
                p { class: "p-lead", { t!("cl-s5-p1") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(CL_S5_READ) } } }
                }
                p { class: "p-muted", { t!("cl-s5-p2") } }
                p { class: "p-muted", { t!("cl-s5-p3") } }
            }

            // ── 6. Complete scene ───────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s6-title") } }
                p { class: "p-lead", { t!("cl-s6-p1") } }
                p { class: "p-muted", { t!("cl-s6-p2") } }
                // The same scene in four hosts: C, Java/JNI, Java/FFM and Rust.
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(CL_S6_SCENE_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(CL_S6_SCENE) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(CL_S6_SCENE_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(CL_S6_SCENE_RUST) } } }
                }
                p { class: "p-muted", { t!("cl-s6-p3") } }
            }

        }
    }
}
