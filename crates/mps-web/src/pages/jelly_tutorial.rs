use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of the JNI surface.

const JL_S1_C1: &str = r##"// ⟦果冻立方体：每轴 n 个粒子组成的晶格，每个单元六个四面体。|Jelly cube: n particles per axis on a lattice, six tetrahedra per cell.⟧
// ⟦（世界和受限 arena 来自配方章节 T·1。）|(The world and the confined arena come from the recipe chapter, T·1.)⟧
final int n = 3, cells = (n - 1) * (n - 1) * (n - 1);
final double cell = 0.2;                        // ⟦相邻粒子间距（米）|metres between neighbours⟧
MemorySegment pos = arena.allocate(24L * n * n * n, 8);      // ⟦Vec3 = 3 个 f64|Vec3 = 3 x f64⟧
for (int z = 0; z < n; z++)
    for (int y = 0; y < n; y++)
        for (int x = 0; x < n; x++) {
            long o = 24L * ((long) z * n * n + (long) y * n + x);
            pos.set(ValueLayout.JAVA_DOUBLE, o,      x * cell);
            pos.set(ValueLayout.JAVA_DOUBLE, o + 8,  2.0 + y * cell);
            pos.set(ValueLayout.JAVA_DOUBLE, o + 16, z * cell);
        }

// ⟦立方体的 Kuhn 剖分：六个四面体，全部共享单元 0-7 对角线。|Kuhn split of a cube: six tetrahedra, all sharing the cell's 0-7 diagonal.⟧
// ⟦角点索引的各个位依次表示 +x、+y 和 +z。|The bits of a corner index are +x, +y and +z, in that order.⟧
final int[][] kuhn = { {0,1,3,7}, {0,1,5,7}, {0,2,3,7}, {0,2,6,7}, {0,4,5,7}, {0,4,6,7} };
MemorySegment tets = arena.allocate(16L * 6 * cells, 4);     // ⟦每个四面体 4 个 u32|4 u32 per tetrahedron⟧
int t = 0;
for (int z = 0; z < n - 1; z++)
    for (int y = 0; y < n - 1; y++)
        for (int x = 0; x < n - 1; x++) {
            int base = x + n * (y + n * z), plane = n * n;
            int[] corner = { base, base + 1, base + n, base + n + 1,
                             base + plane, base + plane + 1,
                             base + plane + n, base + plane + n + 1 };
            for (int[] cellTets : kuhn)
                for (int c : cellTets)
                    tets.set(ValueLayout.JAVA_INT, 4L * (t++), corner[c]);
        }

// ⟦一次调用：粒子、四面体、其边作为距离约束，同时启用 XPBD|One call: particles, tetrahedra, their edges as distance constraints, XPBD on⟧
long jelly = softBodyBuildTetraMesh(world, 0, -9.81, 0,
        pos.address(), n * n * n, tets.address(), 6 * cells,
        0.05, 1.0e-4, 8);                       // ⟦每粒子 50 g，柔量，迭代次数|50 g a particle, compliance, iterations⟧
if (jelly < 0) throw new IllegalStateException("tetra mesh: " + abiLastErrorCode());"##;

const JL_S2_C1: &str = r##"// ⟦体积约束有自己的柔量；0 表示刚性且不可压缩|The volume constraint gets its own compliance; 0 is hard and incompressible⟧
if (!softBodySetVolumeConservation(world, jelly, 0.0))
    throw new IllegalStateException("volume: " + abiLastErrorCode());

for (int frame = 0; frame < 120; frame++)
    worldStep(world, 1.0 / 60.0);

// ⟦所有四面体的 /V/ / /V_rest/ 之和：静止时等于四面体数量，被压扁时更小|Sum of /V/ / /V_rest/ over the tetrahedra: the tet count at rest, less when squashed⟧
int capacity = 6 * cells * 4;                   // ⟦读取容量按 u32 计数，而不是按单元计数|the read capacity counts u32, not cells⟧
int tetCount = softBodyReadTetrahedra(world, jelly, tets.address(), capacity);
double volume = softBodyTotalVolume(world, jelly);
System.out.printf("%d tetrahedra, normalized volume %.4f%n", tetCount, volume);"##;

const JL_S3_C1: &str = r##"// ⟦气球是闭合壳：softBodyCreate 为空，然后是粒子、|A balloon is a closed shell: softBodyCreate is empty, then come particles,⟧
// ⟦面和单元，各一次调用。|faces and cells, one call each.⟧
long balloon = softBodyCreate(world, 0, -9.81, 0);
if (balloon < 0) throw new IllegalStateException("create: " + abiLastErrorCode());

// ⟦距离和四面体约束属于 XPBD 工作：添加它们之前先选择该求解器|Distance and tetra constraints are XPBD work: choose that solver before adding them⟧
if (!softBodyConfigureSolver(world, balloon, 1, 8, 1.0e-4))
    throw new IllegalStateException("solver: " + abiLastErrorCode());

// ⟦粒子 0 是中心；1 到 6 是八面体的六个轴点|Particle 0 is the centre; 1 to 6 are the six axis points of an octahedron⟧
final double r = 0.5, y0 = 1.6;
final double[][] axis = { {0,0,0}, {r,0,0}, {-r,0,0}, {0,r,0}, {0,-r,0}, {0,0,r}, {0,0,-r} };
for (double[] a : axis)
    if (softBodyAddParticle(world, balloon, a[0], y0 + a[1], a[2], 0.02, 0) < 0)
        throw new IllegalStateException("particle: " + abiLastErrorCode());

// ⟦八个面：每次调用还会将其三条边注册为距离约束|Eight faces: each call also registers its three edges as distance constraints⟧
final int[][] faces = { {1,3,5}, {2,3,5}, {1,4,5}, {2,4,5}, {1,3,6}, {2,3,6}, {1,4,6}, {2,4,6} };
for (int[] f : faces)
    if (!softBodyAddTriangle(world, balloon, f[0], f[1], f[2]))
        throw new IllegalStateException("face: " + abiLastErrorCode());

// ⟦同样的八个面在中心闭合：压力推挤的是其中的空气|The same eight faces closed on the centre: the air the pressure pushes against⟧
for (int[] f : faces)
    if (!softBodyAddTetrahedron(world, balloon, 0, f[0], f[1], f[2]))
        throw new IllegalStateException("cell: " + abiLastErrorCode());

// ⟦单位面积力，每步沿面法线向外施加|Force per area, applied outward along the face normals on every step⟧
if (!softBodySetPressure(world, balloon, 1200.0))
    throw new IllegalStateException("pressure: " + abiLastErrorCode());"##;

const JL_S4_C1: &str = r##"// ⟦正交各向异性刚度：边的有效柔量变为|Orthotropic stiffness: the effective compliance of an edge becomes⟧
// ⟦base / (x*nx^2 + y*ny^2 + z*nz^2)，其中 n 是单位边方向。|base / (x*nx^2 + y*ny^2 + z*nz^2), with n the unit edge direction.⟧
if (!softBodySetAnisotropy(world, jelly, 4.0, 1.0, 1.0, 1))
    throw new IllegalStateException("anisotropy: " + abiLastErrorCode());

// ⟦阻尼只耗散速度；它不是柔量，也不改变静止长度|Damping only bleeds velocity; it is not a compliance and moves no rest length⟧
if (!softBodySetDamping(world, jelly, 0.02))
    throw new IllegalStateException("damping: " + abiLastErrorCode());

// ⟦粘合：两个刚体都必须启用。距离小于半径的配对会被拉向该|Glue: both bodies must enable it. Pairs within radius are pulled to that⟧
// ⟦距离；被拉过 breakDistance 的配对会断开。Infinity 是合法的。|distance; a pair pulled past breakDistance lets go. Infinity is legal.⟧
if (!softBodySetCohesion(world, jelly, 0.15, 8.0, 0.5))
    throw new IllegalStateException("glue jelly: " + abiLastErrorCode());
if (!softBodySetCohesion(world, balloon, 0.15, 8.0, Double.POSITIVE_INFINITY))
    throw new IllegalStateException("glue balloon: " + abiLastErrorCode());

softBodyClearCohesion(world, jelly);            // ⟦单侧就足以断开|one side is enough to let go⟧"##;

const JL_S5_C1: &str = r##"// ⟦一个刚体，一个求解器。0 = MassSpring（胡克弹簧，半隐式欧拉），|One body, one solver. 0 = MassSpring (Hookean springs, semi-implicit Euler),⟧
// ⟦1 = Xpbd { iterations, compliance }：让距离和四面体|1 = Xpbd { iterations, compliance }: the switch that makes distance and tetra⟧
// ⟦约束真正参与求解的开关。|constraints part of the solve at all.⟧
if (!softBodyConfigureSolver(world, jelly, 1, 8, 1.0e-4))
    throw new IllegalStateException("solver: " + abiLastErrorCode());

// ⟦求解属于世界；这个调用会移动每个软体|The solve belongs to the world; this is the call that moves every soft body⟧
worldStep(world, 1.0 / 60.0);

// ⟦逐刚体入口为 ABI 稳定性而公开并保留：它们|The per-body entries are published for ABI stability and are reserved: they⟧
// ⟦会以 5 = ERR_UNSUPPORTED 拒绝，而不会在世界之外移动单个刚体。|refuse with 5 = ERR_UNSUPPORTED instead of moving one body behind the world.⟧
int refused = softBodyStepMassSpring(world, jelly, 1.0 / 60.0);
if (refused != 5)
    throw new IllegalStateException("per-body stepping must refuse: " + refused);"##;

const JL_S6_C1: &str = r##"// ⟦JellyScene.java — 一个果冻立方体落在固定地板上，一个粘合的气球骑在它上面。|JellyScene.java — a jelly cube drops on a fixed floor, a glued balloon rides it.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class JellyScene {
    private static final int FIXED = 1;                     // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧

    public static void main(String[] args) {
        System.load(args[0]);                               // ⟦libmps.so / mps.dll|libmps.so / mps.dll⟧
        long world = worldCreate(0, -9.81, 0);
        try (Arena arena = Arena.ofConfined()) {
            // ⟦y = 0 处的固定半空间：果冻落下的地板|A fixed half-space at y = 0: the floor the jelly lands on⟧
            long floor = worldInsertRigidBody(world,
                    rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
            worldInsertColliderWithParent(world,
                    colliderBuilderBuild(colliderBuilderCreateHalfSpace(0, 1, 0)), floor);

            final int n = 3;                                // ⟦27 个粒子，48 个四面体|27 particles, 48 tetrahedra⟧
            long jelly = jellyCube(world, arena, n, 0.2, 0.05);
            long balloon = balloon(world, 1.6, 0.5, 0.02);

            // ⟦每个自由粒子一个动态球：地板推挤的就是它|One dynamic ball per free particle: that is what the floor pushes⟧
            if (!softBodyEnableCollision(world, jelly, 0.05, 1)) fail("jelly collision");
            if (!softBodyEnableCollision(world, balloon, 0.03, 1)) fail("balloon collision");

            // ⟦粘合需要两侧，因此两个刚体都启用|Glue needs both sides, so both bodies opt in⟧
            if (!softBodySetDamping(world, jelly, 0.02)) fail("jelly damping");
            if (!softBodySetCohesion(world, jelly, 0.15, 8.0, 0.5)) fail("jelly glue");
            if (!softBodySetCohesion(world, balloon, 0.15, 8.0, 0.5)) fail("balloon glue");

            for (int frame = 0; frame < 240; frame++)
                worldStep(world, 1.0 / 60.0);               // ⟦唯一的一步|the only step there is⟧

            System.out.printf("jelly: %.3f of %d tetrahedra%n",
                    softBodyTotalVolume(world, jelly), 6 * (n - 1) * (n - 1) * (n - 1));
            System.out.printf("balloon: %.3f of %d tetrahedra%n",
                    softBodyTotalVolume(world, balloon), 8);
        } finally {
            worldDestroy(world);
        }
    }

    // ⟦每轴 n 个粒子组成的晶格，每个单元六个四面体，一次 ABI 调用。|n particles per axis on a lattice, six tetrahedra per cell, one ABI call.⟧
    private static long jellyCube(long world, Arena arena, int n, double spacing, double mass) {
        int cells = (n - 1) * (n - 1) * (n - 1);
        MemorySegment pos = arena.allocate(24L * n * n * n, 8);
        for (int z = 0; z < n; z++)
            for (int y = 0; y < n; y++)
                for (int x = 0; x < n; x++) {
                    long o = 24L * ((long) z * n * n + (long) y * n + x);
                    pos.set(ValueLayout.JAVA_DOUBLE, o,      x * spacing);
                    pos.set(ValueLayout.JAVA_DOUBLE, o + 8,  0.1 + y * spacing);
                    pos.set(ValueLayout.JAVA_DOUBLE, o + 16, z * spacing);
                }

        final int[][] kuhn = { {0,1,3,7}, {0,1,5,7}, {0,2,3,7}, {0,2,6,7}, {0,4,5,7}, {0,4,6,7} };
        MemorySegment tets = arena.allocate(16L * 6 * cells, 4);
        int t = 0;
        for (int z = 0; z < n - 1; z++)
            for (int y = 0; y < n - 1; y++)
                for (int x = 0; x < n - 1; x++) {
                    int base = x + n * (y + n * z), plane = n * n;
                    int[] corner = { base, base + 1, base + n, base + n + 1,
                                     base + plane, base + plane + 1,
                                     base + plane + n, base + plane + n + 1 };
                    for (int[] cellTets : kuhn)
                        for (int c : cellTets)
                            tets.set(ValueLayout.JAVA_INT, 4L * (t++), corner[c]);
                }

        long id = softBodyBuildTetraMesh(world, 0, -9.81, 0,
                pos.address(), n * n * n, tets.address(), 6 * cells, mass, 1.0e-4, 8);
        if (id < 0) fail("tetra mesh");
        return id;
    }

    // ⟦一个闭合八面体：七个粒子、八个面、八个内部四面体。|A closed octahedron: seven particles, eight faces, eight interior tetrahedra.⟧
    private static long balloon(long world, double height, double r, double mass) {
        long id = softBodyCreate(world, 0, -9.81, 0);
        if (id < 0) fail("balloon");
        if (!softBodyConfigureSolver(world, id, 1, 8, 1.0e-4)) fail("balloon solver");

        double[][] axis = { {0,0,0}, {r,0,0}, {-r,0,0}, {0,r,0}, {0,-r,0}, {0,0,r}, {0,0,-r} };
        for (double[] a : axis)
            if (softBodyAddParticle(world, id, a[0], height + a[1], a[2], mass, 0) < 0)
                fail("balloon particle");

        final int[][] faces = { {1,3,5}, {2,3,5}, {1,4,5}, {2,4,5}, {1,3,6}, {2,3,6}, {1,4,6}, {2,4,6} };
        for (int[] f : faces) {
            if (!softBodyAddTriangle(world, id, f[0], f[1], f[2])) fail("balloon face");
            if (!softBodyAddTetrahedron(world, id, 0, f[0], f[1], f[2])) fail("balloon cell");
        }

        if (!softBodySetPressure(world, id, 1200.0)) fail("balloon pressure");
        return id;
    }

    private static void fail(String what) {
        throw new IllegalStateException(what + ": " + abiLastErrorCode());
    }
}"##;

const JL_S6_C1_FFM: &str = r##"// ⟦JellySceneFfm.java — 通过 C 符号实现的同一果冻立方体和气球：|JellySceneFfm.java — the same jelly cube and balloon through C symbols:⟧
// ⟦Linker.downcallHandle、手写布局，以及 mps_ffm 探测。|Linker.downcallHandle, hand-written layouts, and the mps_ffm probe.⟧
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class JellySceneFfm {
    private static final int FIXED = 1;                     // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧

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

    private static void fail(String what, MethodHandle lastCode) throws Throwable {
        throw new IllegalStateException(what + ": " + (int) lastCode.invokeExact());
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

            MethodHandle builderCreate = fn(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle builderBuild = fn(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertBody = fn(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle halfSpace = fn(lib, "collider_builder_create_halfspace",
                    FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle colliderBuild = fn(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertCollider = fn(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));

            MethodHandle bodyCreate = fn(lib, "soft_body_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3));
            MethodHandle configure = fn(lib, "soft_body_configure_solver",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle addParticle = fn(lib, "soft_body_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, BOOL));
            MethodHandle addTriangle = fn(lib, "soft_body_add_triangle",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_INT));
            MethodHandle addTetrahedron = fn(lib, "soft_body_add_tetrahedron",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_INT, JAVA_INT));
            MethodHandle tetraMesh = fn(lib, "soft_body_build_tetra_mesh",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3, ADDRESS, JAVA_INT,
                            ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE, JAVA_INT));
            MethodHandle setPressure = fn(lib, "soft_body_set_pressure",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE));
            MethodHandle setDamping = fn(lib, "soft_body_set_damping",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE));
            MethodHandle setCohesion = fn(lib, "soft_body_set_cohesion",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle enableCollision = fn(lib, "soft_body_enable_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, BOOL));
            MethodHandle totalVolume = fn(lib, "soft_body_total_volume",
                    FunctionDescriptor.of(C_DOUBLE, ADDRESS, JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            try {
                // ⟦y = 0 处的固定半空间：果冻落下的地板。|A fixed half-space at y = 0: the floor the jelly lands on.⟧
                MemorySegment floorBuilder = (MemorySegment) builderCreate.invokeExact(FIXED);
                long floor = (long) insertBody.invokeExact(
                        world, (MemorySegment) builderBuild.invokeExact(floorBuilder));
                MemorySegment floorMem = (MemorySegment) colliderBuild.invokeExact(
                        (MemorySegment) halfSpace.invokeExact(vec(arena, 0.0, 1.0, 0.0)));
                long floorCollider = (long) insertCollider.invokeExact(world, floorMem, floor);

                MemorySegment free = arena.allocate(BOOL);
                free.set(JAVA_BYTE, 0L, (byte) 0);

                // ⟦27 个粒子，48 个四面体：一次 ABI 调用构建晶格。|27 particles, 48 tetrahedra: one ABI call builds the lattice.⟧
                final int n = 3;
                int cells = (n - 1) * (n - 1) * (n - 1);
                MemorySegment pos = arena.allocate(24L * n * n * n, 8);
                for (int z = 0; z < n; z++)
                    for (int y = 0; y < n; y++)
                        for (int x = 0; x < n; x++) {
                            long o = 24L * ((long) z * n * n + (long) y * n + x);
                            pos.set(C_DOUBLE, o,      x * 0.2);
                            pos.set(C_DOUBLE, o + 8,  0.1 + y * 0.2);
                            pos.set(C_DOUBLE, o + 16, z * 0.2);
                        }

                final int[][] kuhn = { {0,1,3,7}, {0,1,5,7}, {0,2,3,7}, {0,2,6,7}, {0,4,5,7}, {0,4,6,7} };
                MemorySegment tets = arena.allocate(16L * 6 * cells, 4);
                int t = 0;
                for (int z = 0; z < n - 1; z++)
                    for (int y = 0; y < n - 1; y++)
                        for (int x = 0; x < n - 1; x++) {
                            int base = x + n * (y + n * z), plane = n * n;
                            int[] corner = { base, base + 1, base + n, base + n + 1,
                                             base + plane, base + plane + 1,
                                             base + plane + n, base + plane + n + 1 };
                            for (int[] cellTets : kuhn)
                                for (int c : cellTets)
                                    tets.set(JAVA_INT, 4L * (t++), corner[c]);
                        }

                int jelly = (int) tetraMesh.invokeExact(world, vec(arena, 0.0, -9.81, 0.0),
                        pos, n * n * n, tets, 6 * cells, 0.05, 1.0e-4, 8);
                if (jelly < 0) fail("tetra mesh", lastCode);

                // ⟦一个闭合八面体：七个粒子、八个面、八个单元。|A closed octahedron: seven particles, eight faces, eight cells.⟧
                int balloon = (int) bodyCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
                if (balloon < 0) fail("balloon", lastCode);
                if (!ok((MemorySegment) configure.invokeExact(
                        (SegmentAllocator) arena, world, balloon, 1, 8, 1.0e-4)))
                    fail("balloon solver", lastCode);

                final double r = 0.5, height = 1.6, mass = 0.02;
                final double[][] axis = { {0,0,0}, {r,0,0}, {-r,0,0}, {0,r,0}, {0,-r,0}, {0,0,r}, {0,0,-r} };
                for (double[] a : axis)
                    if ((int) addParticle.invokeExact(world, balloon,
                            a[0], height + a[1], a[2], mass, free) < 0)
                        fail("balloon particle", lastCode);

                final int[][] faces = { {1,3,5}, {2,3,5}, {1,4,5}, {2,4,5},
                                        {1,3,6}, {2,3,6}, {1,4,6}, {2,4,6} };
                for (int[] f : faces) {
                    if (!ok((MemorySegment) addTriangle.invokeExact(
                            (SegmentAllocator) arena, world, balloon, f[0], f[1], f[2])))
                        fail("balloon face", lastCode);
                    if (!ok((MemorySegment) addTetrahedron.invokeExact(
                            (SegmentAllocator) arena, world, balloon, 0, f[0], f[1], f[2])))
                        fail("balloon cell", lastCode);
                }
                if (!ok((MemorySegment) setPressure.invokeExact(
                        (SegmentAllocator) arena, world, balloon, 1200.0)))
                    fail("balloon pressure", lastCode);

                MemorySegment on = arena.allocate(BOOL);
                on.set(JAVA_BYTE, 0L, (byte) 1);

                // ⟦每个自由粒子一个动态球：地板推挤的就是它。|One dynamic ball per free particle: that is what the floor pushes.⟧
                if (!ok((MemorySegment) enableCollision.invokeExact(
                        (SegmentAllocator) arena, world, jelly, 0.05, on)))
                    fail("jelly collision", lastCode);
                if (!ok((MemorySegment) enableCollision.invokeExact(
                        (SegmentAllocator) arena, world, balloon, 0.03, on)))
                    fail("balloon collision", lastCode);

                if (!ok((MemorySegment) setDamping.invokeExact(
                        (SegmentAllocator) arena, world, jelly, 0.02)))
                    fail("jelly damping", lastCode);
                if (!ok((MemorySegment) setCohesion.invokeExact(
                        (SegmentAllocator) arena, world, jelly, 0.15, 8.0, 0.5)))
                    fail("jelly glue", lastCode);
                if (!ok((MemorySegment) setCohesion.invokeExact(
                        (SegmentAllocator) arena, world, balloon, 0.15, 8.0, 0.5)))
                    fail("balloon glue", lastCode);

                for (int frame = 0; frame < 240; frame++)
                    worldStep.invokeExact(world, 1.0 / 60.0);

                System.out.printf("jelly: %.3f of %d tetrahedra%n",
                        (double) totalVolume.invokeExact(world, jelly), 6 * cells);
                System.out.printf("balloon: %.3f of %d tetrahedra%n",
                        (double) totalVolume.invokeExact(world, balloon), 8);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const JL_S6_C1_C: &str = r##"/* ⟦完整场景，C 接口：一个果冻立方体落在固定地板上，一个粘合的|Complete scene, C surface: a jelly cube drops on a fixed floor and a glued⟧
   ⟦气球骑在它上面。构建：cc jelly.c -I crates/mps-core/include -L target/release -lmps|balloon rides it. build: cc jelly.c -I crates/mps-core/include -L target/release -lmps⟧ */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define N 3
#define PARTICLES (N * N * N)
#define CELLS ((N - 1) * (N - 1) * (N - 1))

static int failed(const char *what) {
    fprintf(stderr, "%s: %s\n", what, last_error_message());
    return 1;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return failed("world");

    /* ⟦y = 0 处的固定半空间：果冻落下的地板。|A fixed half-space at y = 0: the floor the jelly lands on.⟧ */
    RigidBodyHandleRaw floor = world_insert_rigid_body(world,
            rigid_body_builder_build(rigid_body_builder_create(BodyStatus_Fixed)));
    if (floor == 0) return failed("floor");
    if (world_insert_collider_with_parent(world,
            collider_builder_build(collider_builder_create_halfspace(
                (struct Vec3){ 0.0, 1.0, 0.0 })), floor) == 0)
        return failed("floor collider");

    /* ⟦3 x 3 x 3 晶格上的 27 个粒子：一次 ABI 调用构建四面体网格。|27 particles on a 3 x 3 x 3 lattice: one ABI call builds the tetra mesh.⟧ */
    const double spacing = 0.2;
    struct Vec3 pos[PARTICLES];
    for (int z = 0; z < N; z++)
        for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++)
                pos[x + N * (y + N * z)] = (struct Vec3){
                    x * spacing, 0.1 + y * spacing, z * spacing };

    /* ⟦晶格每个单元六个 Kuhn 四面体。|Six Kuhn tetrahedra per cell of the lattice.⟧ */
    static const uint32_t kuhn[6][4] = {
        { 0, 1, 3, 7 }, { 0, 1, 5, 7 }, { 0, 2, 3, 7 },
        { 0, 2, 6, 7 }, { 0, 4, 5, 7 }, { 0, 4, 6, 7 },
    };
    uint32_t tets[6 * CELLS * 4];
    uint32_t t = 0;
    for (int z = 0; z < N - 1; z++)
        for (int y = 0; y < N - 1; y++)
            for (int x = 0; x < N - 1; x++) {
                uint32_t base = x + N * (y + N * z), plane = N * N;
                uint32_t corner[8] = { base, base + 1, base + N, base + N + 1,
                                       base + plane, base + plane + 1,
                                       base + plane + N, base + plane + N + 1 };
                for (int c = 0; c < 6; c++)
                    for (int k = 0; k < 4; k++)
                        tets[t++] = corner[kuhn[c][k]];
            }

    uint32_t jelly = soft_body_build_tetra_mesh(world, (struct Vec3){ 0.0, -9.81, 0.0 },
            pos, PARTICLES, tets, 6 * CELLS, 0.05, 1.0e-4, 8);
    if (jelly == UINT32_MAX) return failed("tetra mesh");

    /* ⟦气球：一个闭合八面体，七个粒子和八个单元。|The balloon: a closed octahedron, seven particles and eight cells.⟧ */
    uint32_t balloon = soft_body_create(world, (struct Vec3){ 0.0, -9.81, 0.0 });
    if (balloon == UINT32_MAX) return failed("balloon");
    if (!soft_body_configure_solver(world, balloon, 1, 8, 1.0e-4)._0) return failed("balloon solver");

    const double r = 0.5, height = 1.6, mass = 0.02;
    static const struct Vec3 axis[7] = {
        { 0.0, 0.0, 0.0 }, { 0.5, 0.0, 0.0 }, { -0.5, 0.0, 0.0 },
        { 0.0, 0.5, 0.0 }, { 0.0, -0.5, 0.0 }, { 0.0, 0.0, 0.5 }, { 0.0, 0.0, -0.5 },
    };
    for (int a = 0; a < 7; a++)
        if (soft_body_add_particle(world, balloon, axis[a].x, height + axis[a].y, axis[a].z,
                                   mass, Bool_FALSE) == UINT32_MAX)
            return failed("balloon particle");

    static const uint32_t faces[8][3] = {
        { 1, 3, 5 }, { 2, 3, 5 }, { 1, 4, 5 }, { 2, 4, 5 },
        { 1, 3, 6 }, { 2, 3, 6 }, { 1, 4, 6 }, { 2, 4, 6 },
    };
    for (int f = 0; f < 8; f++) {
        if (!soft_body_add_triangle(world, balloon,
                faces[f][0], faces[f][1], faces[f][2])._0)
            return failed("balloon face");
        if (!soft_body_add_tetrahedron(world, balloon,
                0, faces[f][0], faces[f][1], faces[f][2])._0)
            return failed("balloon cell");
    }
    if (!soft_body_set_pressure(world, balloon, 1200.0)._0) return failed("balloon pressure");

    /* ⟦每个自由粒子一个动态球：地板推挤的就是它。|One dynamic ball per free particle: that is what the floor pushes.⟧ */
    if (!soft_body_enable_collision(world, jelly, 0.05, Bool_TRUE)._0)
        return failed("jelly collision");
    if (!soft_body_enable_collision(world, balloon, 0.03, Bool_TRUE)._0)
        return failed("balloon collision");

    /* ⟦粘合需要两侧，因此两个刚体都启用。|Glue needs both sides, so both bodies opt in.⟧ */
    if (!soft_body_set_damping(world, jelly, 0.02)._0) return failed("jelly damping");
    if (!soft_body_set_cohesion(world, jelly, 0.15, 8.0, 0.5)._0) return failed("jelly glue");
    if (!soft_body_set_cohesion(world, balloon, 0.15, 8.0, 0.5)._0)
        return failed("balloon glue");

    /* ⟦求解属于世界：这是唯一的一步。|The solve belongs to the world: this is the only step there is.⟧ */
    for (int frame = 0; frame < 240; frame++) world_step(world, 1.0 / 60.0);

    printf("jelly: %.3f of %d tetrahedra\n", soft_body_total_volume(world, jelly), 6 * CELLS);
    printf("balloon: %.3f of %d tetrahedra\n", soft_body_total_volume(world, balloon), 8);

    world_destroy(world);
    return 0;
}"##;

const JL_S6_C1_RUST: &str = r##"// ⟦Rust 宿主的同一果冻立方体和气球：四面体晶格、|The same jelly cube and balloon from a Rust host: the tetra lattice, the⟧
// ⟦压力壳和粘合，基于手声明的 C 符号。|pressure shell and the glue, over hand-declared C symbols.⟧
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
struct RigidBodyBuilderHandle {
    _private: [u8; 0],
}
struct RigidBodyMemHandle {
    _private: [u8; 0],
}
struct ColliderBuilderHandle {
    _private: [u8; 0],
}
struct ColliderMemHandle {
    _private: [u8; 0],
}

const N: usize = 3;
const PARTICLES: usize = N * N * N;
const CELLS: usize = (N - 1) * (N - 1) * (N - 1);
const FIXED: u32 = 1;                                  // ⟦BodyStatus_Fixed|BodyStatus_Fixed⟧

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn last_error_message() -> *const core::ffi::c_char;

    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn world_insert_rigid_body(world: *mut WorldHandle, built: *mut RigidBodyMemHandle) -> u64;
    fn collider_builder_create_halfspace(normal: Vec3) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(world: *mut WorldHandle,
                                         memory_handle: *mut ColliderMemHandle,
                                         parent: u64) -> u64;

    fn soft_body_build_tetra_mesh(world: *mut WorldHandle, gravity: Vec3,
                                  particles: *const Vec3, particles_len: u32,
                                  tets: *const u32, tets_len: u32,
                                  particle_mass: f64, compliance: f64,
                                  iterations: u32) -> u32;
    fn soft_body_create(world: *mut WorldHandle, gravity: Vec3) -> u32;
    fn soft_body_configure_solver(world: *mut WorldHandle, id: u32, solver_mode: u32,
                                  iterations: u32, compliance: f64) -> Bool;
    fn soft_body_add_particle(world: *mut WorldHandle, id: u32, x: f64, y: f64, z: f64,
                              mass: f64, pinned: Bool) -> u32;
    fn soft_body_add_triangle(world: *mut WorldHandle, id: u32, a: u32, b: u32, c: u32) -> Bool;
    fn soft_body_add_tetrahedron(world: *mut WorldHandle, id: u32,
                                 a: u32, b: u32, c: u32, d: u32) -> Bool;
    fn soft_body_set_pressure(world: *mut WorldHandle, id: u32, pressure: f64) -> Bool;
    fn soft_body_set_damping(world: *mut WorldHandle, id: u32, damping: f64) -> Bool;
    fn soft_body_set_cohesion(world: *mut WorldHandle, id: u32, radius: f64,
                              stiffness: f64, break_distance: f64) -> Bool;
    fn soft_body_enable_collision(world: *mut WorldHandle, id: u32,
                                  particle_radius: f64, enabled: Bool) -> Bool;
    fn soft_body_total_volume(world: *const WorldHandle, id: u32) -> f64;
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

        // ⟦y = 0 处的固定半空间：果冻落下的地板。|A fixed half-space at y = 0: the floor the jelly lands on.⟧
        let floor = world_insert_rigid_body(
            world,
            rigid_body_builder_build(rigid_body_builder_create(FIXED)),
        );
        if floor == 0 {
            eprintln!("floor: {}", last_error());
            world_destroy(world);
            return;
        }
        let floor_collider = world_insert_collider_with_parent(
            world,
            collider_builder_build(collider_builder_create_halfspace(Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            })),
            floor,
        );
        if floor_collider == 0 {
            eprintln!("floor collider: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦3 x 3 x 3 晶格上的 27 个粒子：一次 ABI 调用构建四面体网格。|27 particles on a 3 x 3 x 3 lattice: one ABI call builds the tetra mesh.⟧
        const SPACING: f64 = 0.2;
        let mut pos = vec![Vec3 { x: 0.0, y: 0.0, z: 0.0 }; PARTICLES];
        for z in 0..N {
            for y in 0..N {
                for x in 0..N {
                    pos[x + N * (y + N * z)] = Vec3 {
                        x: x as f64 * SPACING,
                        y: 0.1 + y as f64 * SPACING,
                        z: z as f64 * SPACING,
                    };
                }
            }
        }

        // ⟦晶格每个单元六个 Kuhn 四面体。|Six Kuhn tetrahedra per cell of the lattice.⟧
        let kuhn: [[usize; 4]; 6] = [
            [0, 1, 3, 7],
            [0, 1, 5, 7],
            [0, 2, 3, 7],
            [0, 2, 6, 7],
            [0, 4, 5, 7],
            [0, 4, 6, 7],
        ];
        let mut tets: Vec<u32> = Vec::with_capacity(6 * CELLS * 4);
        for z in 0..N - 1 {
            for y in 0..N - 1 {
                for x in 0..N - 1 {
                    let base = x + N * (y + N * z);
                    let plane = N * N;
                    let corner = [
                        base,
                        base + 1,
                        base + N,
                        base + N + 1,
                        base + plane,
                        base + plane + 1,
                        base + plane + N,
                        base + plane + N + 1,
                    ];
                    for cell in kuhn {
                        for c in cell {
                            tets.push(corner[c] as u32);
                        }
                    }
                }
            }
        }

        let jelly = soft_body_build_tetra_mesh(
            world,
            Vec3 { x: 0.0, y: -9.81, z: 0.0 },
            pos.as_ptr(),
            PARTICLES as u32,
            tets.as_ptr(),
            (6 * CELLS) as u32,
            0.05,
            1.0e-4,
            8,
        );
        if jelly == u32::MAX {
            eprintln!("tetra mesh: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦气球：一个闭合八面体，七个粒子和八个单元。|The balloon: a closed octahedron, seven particles and eight cells.⟧
        let balloon = soft_body_create(world, Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if balloon == u32::MAX {
            eprintln!("balloon: {}", last_error());
            world_destroy(world);
            return;
        }
        if soft_body_configure_solver(world, balloon, 1, 8, 1.0e-4)._0 == 0 {
            eprintln!("balloon solver: {}", last_error());
            world_destroy(world);
            return;
        }

        const R: f64 = 0.5;
        const HEIGHT: f64 = 1.6;
        const MASS: f64 = 0.02;
        let axis = [
            Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            Vec3 { x: R, y: 0.0, z: 0.0 },
            Vec3 { x: -R, y: 0.0, z: 0.0 },
            Vec3 { x: 0.0, y: R, z: 0.0 },
            Vec3 { x: 0.0, y: -R, z: 0.0 },
            Vec3 { x: 0.0, y: 0.0, z: R },
            Vec3 { x: 0.0, y: 0.0, z: -R },
        ];
        for a in axis {
            if soft_body_add_particle(world, balloon, a.x, HEIGHT + a.y, a.z,
                                      MASS, BOOL_FALSE) == u32::MAX
            {
                eprintln!("balloon particle: {}", last_error());
                world_destroy(world);
                return;
            }
        }

        let faces: [[u32; 3]; 8] = [
            [1, 3, 5],
            [2, 3, 5],
            [1, 4, 5],
            [2, 4, 5],
            [1, 3, 6],
            [2, 3, 6],
            [1, 4, 6],
            [2, 4, 6],
        ];
        for f in faces {
            if soft_body_add_triangle(world, balloon, f[0], f[1], f[2])._0 == 0 {
                eprintln!("balloon face: {}", last_error());
                world_destroy(world);
                return;
            }
            if soft_body_add_tetrahedron(world, balloon, 0, f[0], f[1], f[2])._0 == 0 {
                eprintln!("balloon cell: {}", last_error());
                world_destroy(world);
                return;
            }
        }
        if soft_body_set_pressure(world, balloon, 1200.0)._0 == 0 {
            eprintln!("balloon pressure: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦每个自由粒子一个动态球：地板推挤的就是它。|One dynamic ball per free particle: that is what the floor pushes.⟧
        if soft_body_enable_collision(world, jelly, 0.05, BOOL_TRUE)._0 == 0
            || soft_body_enable_collision(world, balloon, 0.03, BOOL_TRUE)._0 == 0
        {
            eprintln!("collision: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦粘合需要两侧，因此两个刚体都启用。|Glue needs both sides, so both bodies opt in.⟧
        if soft_body_set_damping(world, jelly, 0.02)._0 == 0
            || soft_body_set_cohesion(world, jelly, 0.15, 8.0, 0.5)._0 == 0
            || soft_body_set_cohesion(world, balloon, 0.15, 8.0, 0.5)._0 == 0
        {
            eprintln!("glue: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦求解属于世界：这是唯一的一步。|The solve belongs to the world: this is the only step there is.⟧
        for _ in 0..240 {
            world_step(world, 1.0 / 60.0);
        }

        println!("jelly: {:.3} of {} tetrahedra", soft_body_total_volume(world, jelly),
                 6 * CELLS);
        println!("balloon: {:.3} of 8 tetrahedra", soft_body_total_volume(world, balloon));

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc jelly.rs --edition 2024 -L target/release -lmps                    （Linux、macOS）|rustc jelly.rs --edition 2024 -L target/release -lmps                    (Linux, macOS)⟧
//        ⟦rustc jelly.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  （Windows）|rustc jelly.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  (Windows)⟧"##;

/// Volumetric soft bodies — a tetrahedral jelly cube and a pressure-inflated balloon.
///
/// Prose lives in `i18n/locales/*.ftl` (`jl-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline. Every Java name
/// is the published JNI surface (`MPSNative`) and every C name is the generated
/// header's.
pub fn JellyTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-jelly", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("jl-tag") } }
                h1 { class: "page-title", { t!("jl-title") } }
                p { class: "page-desc", { t!("jl-desc") } }
            }
            div { class: "page-index", "T·17" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("jl-intro") } }
        }

        // ── 1. The tetrahedral mesh ─────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s1-title") } }
            p { class: "p-lead", { t!("jl-s1-p1") } }
            p { class: "p-muted", { t!("jl-s1-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(JL_S1_C1) } } }
            }
            p { class: "p-muted", { t!("jl-s1-p3") } }
        }

        // ── 2. Rest volume and the volume constraint ────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s2-title") } }
            p { class: "p-lead", { t!("jl-s2-p1") } }
            p { class: "p-muted", { t!("jl-s2-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(JL_S2_C1) } } }
            }
            p { class: "p-muted", { t!("jl-s2-p3") } }
        }

        // ── 3. Pressure on a closed shell ───────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s3-title") } }
            p { class: "p-lead", { t!("jl-s3-p1") } }
            p { class: "p-muted", { t!("jl-s3-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(JL_S3_C1) } } }
            }
            p { class: "p-muted", { t!("jl-s3-p3") } }
        }

        // ── 4. Anisotropy and cohesion ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s4-title") } }
            p { class: "p-lead", { t!("jl-s4-p1") } }
            p { class: "p-muted", { t!("jl-s4-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(JL_S4_C1) } } }
            }
            p { class: "p-muted", { t!("jl-s4-p3") } }
        }

        // ── 5. The XPBD switch, against cloth ───────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s5-title") } }
            p { class: "p-lead", { t!("jl-s5-p1") } }
            p { class: "p-muted", { t!("jl-s5-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(JL_S5_C1) } } }
            }
            p { class: "p-muted", { t!("jl-s5-p3") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("jl-s5-t-h1") } }
                        th { { t!("jl-s5-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("jl-s5-t-r1c1") } }
                            td { { t!("jl-s5-t-r1c2") } }
                        }
                        tr {
                            td { { t!("jl-s5-t-r2c1") } }
                            td { { t!("jl-s5-t-r2c2") } }
                        }
                        tr {
                            td { { t!("jl-s5-t-r3c1") } }
                            td { { t!("jl-s5-t-r3c2") } }
                        }
                        tr {
                            td { { t!("jl-s5-t-r4c1") } }
                            td { { t!("jl-s5-t-r4c2") } }
                        }
                    }
                }
            }
        }

        // ── 6. The complete scene ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s6-title") } }
            p { class: "p-lead", { t!("jl-s6-p1") } }
            // The same scene in four hosts: C, Java/JNI, Java/FFM and Rust.
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(JL_S6_C1_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(JL_S6_C1) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(JL_S6_C1_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(JL_S6_C1_RUST) } } }
            }
            p { class: "p-muted", { t!("jl-s6-p2") } }
            p { class: "p-muted", { t!("jl-s6-p3") } }
        }

        }
    }
}
