use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of the JNI surface.

const GR_S1_C1: &str = r##"// ⟦一个颗粒体：重力、颗粒半径，然后是四个接触参数|One granular body: gravity, grain radius, then the four contact parameters⟧
long id = softGranularCreate(world,
        0, -9.81, 0,          // ⟦体加速度，作用于每个颗粒|body acceleration, applied to every grain⟧
        0.03,                 // ⟦particle_radius，只检查而不存储|particle_radius, checked and not stored⟧
        900.0,                // ⟦normal_stiffness k_n (N/m)|normal_stiffness k_n (N/m)⟧
        0.6,                  // ⟦normal_damping c_n (N*s/m)|normal_damping c_n (N*s/m)⟧
        0.65,                 // ⟦摩擦系数 mu，库仑上限|friction mu, the Coulomb cap⟧
        0.35);                // ⟦tangential_damping，0..1|tangential_damping, 0..1⟧
if (id < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
int pile = (int) id;      // ⟦其他所有颗粒入口都接收 int 类型的 ID|every other granular entry takes an int id⟧

// ⟦颗粒逐个追加，并保留分配给它们的索引|Grains are appended one at a time and keep the index they were given⟧
for (int ix = 0; ix < 32; ix++)
    for (int iz = 0; iz < 32; iz++)
        for (int iy = 0; iy < 3; iy++)
            if (softGranularAddParticle(world, pile,
                    -1.0 + ix * 0.065, 0.05 + iy * 0.065, -1.0 + iz * 0.065,
                    0, 0, 0,              // ⟦静止|at rest⟧
                    0.0005,               // ⟦质量（kg）|mass (kg)⟧
                    0.03)                 // ⟦radius (m)，每个颗粒一个|radius (m), one per grain⟧
                    < 0)
                throw new IllegalStateException("addParticle: " + abiLastErrorCode());"##;

const GR_S3_C1: &str = r##"// ⟦沙床的地面：没有父体的体素碰撞体是静态的|A floor for the bed: a voxel collider with no parent body is static⟧
long ground = worldInsertCollider(world, colliderBuilderBuild(
        colliderBuilderCreateVoxelAabb(-4, -0.5, -4, 4, 0, 4,
                0.5, 0.5, 0.5,        // ⟦单元尺寸（m）|cell size (m)⟧
                0,                    // ⟦模式|mode⟧
                0,                    // ⟦dynamic_body|dynamic_body⟧
                0, 0)));              // ⟦small_voxel_limit, mesh_voxel_limit|small_voxel_limit, mesh_voxel_limit⟧
if (ground < 0) throw new IllegalStateException("ground: " + abiLastErrorCode());

// ⟦碰撞耦合：每个颗粒一个代理球，按当前数量构建|Collision coupling: one proxy ball per grain, built for the current count⟧
if (!softGranularEnableCollision(world, pile, 0.03, 1))
    throw new IllegalStateException("coupling: " + abiLastErrorCode());

for (int f = 0; f < 240; f++)
    worldStep(world, 1.0 / 60.0);
    // ⟦同步代理、刚体步进、读回接触位姿、DEM 积分|sync the proxies, rigid step, read the contacted poses back, DEM integrate⟧

// ⟦手动钩子：一个体、一个 dt。不要把它与 worldStep 用在|The manual hook: one body, one dt. Do not combine it with worldStep for the⟧
// ⟦同一个体在同一帧中，否则那份粒子云会推进两次。|same body in the same frame, or that cloud advances twice.⟧
if (!softGranularStep(world, pile, 1.0 / 120.0))
    throw new IllegalStateException("granularStep: " + abiLastErrorCode());"##;

const GR_S4_C1: &str = r##"// ⟦pane 是 fractureMeshBodyCreateWithVoronoi 为预切壳返回的 id|pane is the id fractureMeshBodyCreateWithVoronoi returned for the pre-cut shell⟧
// ⟦（下面的场景构建了它）：一个断裂网格体，其碎片现在有了去处|(the scene below builds it): a fracture mesh body whose pieces now have a home⟧
if (!fractureMeshBodyLinkGranularDebris(world, pane, pile,
        0.12,      // ⟦size_threshold：最大半尺寸，单位米|size_threshold: largest half-extent, metres⟧
        0.0005,    // ⟦grain_mass，由调用方选择，不从碎片推导|grain_mass, caller-chosen, not derived from the piece⟧
        0.03))     // ⟦grain_radius，与沙床相同的半径|grain_radius, the same radius as the bed⟧
    throw new IllegalStateException("debris link: " + abiLastErrorCode());

// ⟦每条触发路径都经过该链接：手动、应力、疲劳、接触力|Every trigger path routes through the link: manual, stress, fatigue, contact force⟧
fractureMeshBodySetTrigger(world, pane, 1 /* ⟦应力强度|stress intensity⟧ */, 1.0e6);
fractureMeshBodyTrigger(world, pane);        // ⟦或手动将其断裂|or break it by hand⟧

// ⟦解除链接：颗粒 id 槽中传 -1，其余参数被忽略|Unlink: -1 in the granular id slot, and the remaining arguments are ignored⟧
// ⟦fractureMeshBodyLinkGranularDebris(world, pane, -1, 0.0, 0.0, 0.0);|fractureMeshBodyLinkGranularDebris(world, pane, -1, 0.0, 0.0, 0.0);⟧"##;

const GR_S5_C1: &str = r##"// ⟦逐体计数：无符号，未知 id 返回 0xFFFFFFFF，且不映射为 -1|Per-body count: unsigned, 0xFFFFFFFF for an unknown id, and not mapped to -1⟧
long grains = softGranularParticleCount(world, pile);
System.out.printf("grains in the pile: %d%n", grains);

// ⟦定容探测：容量 0 不写入任何内容，但仍返回真实总数|Sizing probe: capacity 0 writes nothing and still answers the real total⟧
int total = softGranularReadParticles(world, pile, 0, 0, 0);
MemorySegment pos = arena.allocate(24L * total, 8);        // ⟦每个颗粒 3 个 double|3 doubles per grain⟧
MemorySegment vel = arena.allocate(24L * total, 8);
softGranularReadParticles(world, pile, pos.address(), vel.address(), total);
// ⟦返回值仍然是总数，而不是复制进缓冲区的数量|The return value is the total again, not the number copied into the buffers⟧

// ⟦断裂计数器：本次调用中发生断裂的体数量，并且队列被消费|The break counter: bodies fractured by this call, and the queue is consumed⟧
MemorySegment ids = arena.allocate(4L * 64);             // ⟦u32 id，64 个槽位|u32 ids, 64 slots⟧
int broken = worldAutoFractureFromContactForces(world, 1.0, ids.address(), 64);
System.out.printf("%d bodies broken, %d grains%n", broken, total);"##;

const GR_S6_C1: &str = r##"// ⟦完整场景：一个沙床、一个脆性壳，以及填充沙床的小碎片|Complete scene: a sand bed, a brittle shell, and the small pieces feeding the bed⟧
long world = worldCreate(0, -9.81, 0);

try (Arena arena = Arena.ofConfined()) {
    // ⟦1. 料堆：一个 DEM 体、颗粒半径和四个接触参数|1. The pile: one DEM body, grain radius and the four contact parameters⟧
    long id = softGranularCreate(world, 0, -9.81, 0, 0.03, 900.0, 0.6, 0.65, 0.35);
    if (id < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
    int pile = (int) id;

    // ⟦2. 沙床：三层 32 x 32 的颗粒，静止|2. The bed: three layers of 32 by 32 grains, at rest⟧
    for (int ix = 0; ix < 32; ix++)
        for (int iz = 0; iz < 32; iz++)
            for (int iy = 0; iy < 3; iy++)
                if (softGranularAddParticle(world, pile,
                        -1.0 + ix * 0.065, 0.05 + iy * 0.065, -1.0 + iz * 0.065,
                        0, 0, 0, 0.0005, 0.03) < 0)
                    throw new IllegalStateException("grain: " + abiLastErrorCode());

    // ⟦3. 地面，然后耦合：每个颗粒一个代理球，现在构建|3. Ground, then the coupling: one proxy ball per grain, built now⟧
    long ground = worldInsertCollider(world, colliderBuilderBuild(
            colliderBuilderCreateVoxelAabb(-4, -0.5, -4, 4, 0, 4,
                    0.5, 0.5, 0.5, 0, 0, 0, 0)));
    if (ground < 0) throw new IllegalStateException("ground: " + abiLastErrorCode());
    if (!softGranularEnableCollision(world, pile, 0.03, 1))
        throw new IllegalStateException("coupling: " + abiLastErrorCode());

    // ⟦4. 壳：一块玻璃板，64 个 Voronoi 单元，FractureMaterial 为 5 个 double|4. The shell: a pane of glass, 64 Voronoi cells, FractureMaterial is 5 doubles⟧
    MemorySegment material = arena.allocate(40);
    material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);        // ⟦youngs_modulus|youngs_modulus⟧
    material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);        // ⟦poisson_ratio|poisson_ratio⟧
    material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);      // ⟦fracture_toughness|fracture_toughness⟧
    material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);      // ⟦surface_energy|surface_energy⟧
    material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);     // ⟦密度|density⟧
    MemorySegment seeds = arena.allocate(24L * 64);        // ⟦64 个 Vec3 种子|64 Vec3 seeds⟧
    for (int i = 0; i < 64; i++) {                         // ⟦确定性，无随机数生成|deterministic, no RNG⟧
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * i,      -0.4 + 0.1 * (i % 8));
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * i + 8,  -0.9 + 0.225 * (i / 8));
        seeds.set(ValueLayout.JAVA_DOUBLE, 24L * i + 16, 0.0);
    }
    long paneId = fractureMeshBodyCreateWithVoronoi(world,
            1 /* ⟦Cuboid|Cuboid⟧ */, 0.5, 1.0, 0.02, 0, 0, 1.5, 0,
            -0.5, -1.0, -0.02, 0.5, 1.0, 0.02,             // ⟦断裂边界|fracture bounds⟧
            seeds.address(), 64, material.address(),
            1 /* ⟦connect_fragments|connect_fragments⟧ */, 0.0 /* ⟦edge_shrink|edge_shrink⟧ */);
    if (paneId < 0) throw new IllegalStateException("pane: " + abiLastErrorCode());
    int pane = (int) paneId;

    // ⟦5. 路由：小碎片变成颗粒，其余保持刚体碎片|5. The routing: small pieces become grains, the rest stay rigid fragments⟧
    if (!fractureMeshBodyLinkGranularDebris(world, pane, pile, 0.12, 0.0005, 0.03))
        throw new IllegalStateException("debris link: " + abiLastErrorCode());
    fractureMeshBodySetTrigger(world, pane, 1 /* ⟦应力强度|stress intensity⟧ */, 1.0e6);

    // ⟦6. 每帧：一次步进，然后读取该步的断裂计数器|6. Every frame: one step, then that step's break counter⟧
    MemorySegment ids = arena.allocate(4L * 64);           // ⟦u32 id，最多 64 个|u32 ids, at most 64⟧
    for (int f = 0; f < 240; f++) {
        worldStep(world, 1.0 / 60.0);
        int broken = worldAutoFractureFromContactForces(world, 1.0, ids.address(), 64);
        if (broken > 0)
            System.out.printf("frame %d: %d broken, %d grains%n",
                    f, broken, softGranularParticleCount(world, pile));
    }

    // ⟦7. 料堆最终的位置：先探测总数，再读取位置|7. Where the pile ended up: probe the total, then read the positions⟧
    int total = softGranularReadParticles(world, pile, 0, 0, 0);
    MemorySegment pos = arena.allocate(24L * total, 8);
    softGranularReadParticles(world, pile, pos.address(), 0, total);
    System.out.printf("pile: %d grains%n", total);
} finally {
    worldDestroy(world);
}"##;

const GR_S6_C1_FFM: &str = r##"// ⟦GranularSceneFfm.java — 同一个沙床、壳和碎片路由，通过|GranularSceneFfm.java — the same sand bed, shell and debris routing through⟧
// ⟦C 符号；结构布局和 abi_supports_ffm 探测是唯一的契约。|C symbols; the struct layouts and abi_supports_ffm probe are the only contract.⟧
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class GranularSceneFfm {
    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            C_DOUBLE.withName("x"), C_DOUBLE.withName("y"), C_DOUBLE.withName("z"));
    private static final MemoryLayout AABB = MemoryLayout.structLayout(
            VEC3.withName("mins"), VEC3.withName("maxs"));
    // ⟦VoxelColliderOptions：u32 mode、单字节 Bool、三个填充字节、两个 u32。|VoxelColliderOptions: u32 mode, one-byte Bool, three pad bytes, two u32.⟧
    private static final MemoryLayout VOXELS = MemoryLayout.structLayout(
            JAVA_INT.withName("mode"), JAVA_BYTE.withName("dynamic_body"),
            MemoryLayout.paddingLayout(3),
            JAVA_INT.withName("small_voxel_limit"), JAVA_INT.withName("mesh_voxel_limit"));
    // ⟦ShapeDesc：u32 shape_type、四个填充字节、四个 f64。|ShapeDesc: u32 shape_type, four pad bytes, four f64.⟧
    private static final MemoryLayout SHAPE = MemoryLayout.structLayout(
            JAVA_INT.withName("shape_type"), MemoryLayout.paddingLayout(4),
            C_DOUBLE.withName("a"), C_DOUBLE.withName("b"),
            C_DOUBLE.withName("c"), C_DOUBLE.withName("d"));
    // ⟦FractureMaterial：五个 f64，按值传递。|FractureMaterial: five f64 passed by value.⟧
    private static final MemoryLayout MATERIAL = MemoryLayout.structLayout(
            C_DOUBLE.withName("youngs_modulus"), C_DOUBLE.withName("poisson_ratio"),
            C_DOUBLE.withName("fracture_toughness"), C_DOUBLE.withName("surface_energy"),
            C_DOUBLE.withName("density"));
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

            MethodHandle granularCreate = fn(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle granularAdd = fn(lib, "granular_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle granularCount = fn(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle granularRead = fn(lib, "granular_read_particles",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle enableCollision = fn(lib, "granular_enable_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, BOOL));
            MethodHandle voxelAabb = fn(lib, "collider_builder_create_voxel_aabb",
                    FunctionDescriptor.of(ADDRESS, AABB, C_DOUBLE, C_DOUBLE, C_DOUBLE, VOXELS));
            MethodHandle colliderBuild = fn(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertCollider = fn(lib, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle voronoi = fn(lib, "fracture_mesh_body_create_with_voronoi",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3, VEC3, VEC3,
                            ADDRESS, JAVA_INT, MATERIAL, BOOL, C_DOUBLE));
            MethodHandle linkDebris = fn(lib, "fracture_mesh_body_link_granular_debris",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle setTrigger = fn(lib, "fracture_mesh_body_set_trigger",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle autoFracture = fn(lib, "world_auto_fracture_from_contact_forces",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, C_DOUBLE, ADDRESS, JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            try {
                // ⟦1. 料堆：一个 DEM 体、颗粒半径和四个接触参数。|1. The pile: one DEM body, grain radius and the four contact parameters.⟧
                int pile = (int) granularCreate.invokeExact(world, vec(arena, 0.0, -9.81, 0.0),
                        0.03, 900.0, 0.6, 0.65, 0.35);
                if (pile < 0)
                    throw new IllegalStateException("granularCreate: " + (int) lastCode.invokeExact());

                // ⟦2. 沙床：三层 32 x 32 的颗粒，静止。|2. The bed: three layers of 32 by 32 grains, at rest.⟧
                for (int ix = 0; ix < 32; ix++)
                    for (int iz = 0; iz < 32; iz++)
                        for (int iy = 0; iy < 3; iy++)
                            if ((int) granularAdd.invokeExact(world, pile,
                                    -1.0 + ix * 0.065, 0.05 + iy * 0.065, -1.0 + iz * 0.065,
                                    0.0, 0.0, 0.0, 0.0005, 0.03) < 0)
                                throw new IllegalStateException("grain: " + (int) lastCode.invokeExact());

                // ⟦3. 地面，然后耦合：每个颗粒一个代理球，现在构建。|3. Ground, then the coupling: one proxy ball per grain, built now.⟧
                MemorySegment aabb = arena.allocate(AABB);
                aabb.set(C_DOUBLE, 0L, -4.0);          // ⟦mins|mins⟧
                aabb.set(C_DOUBLE, 8L, -0.5);
                aabb.set(C_DOUBLE, 16L, -4.0);
                aabb.set(C_DOUBLE, 24L, 4.0);          // ⟦maxs|maxs⟧
                aabb.set(C_DOUBLE, 32L, 0.0);
                aabb.set(C_DOUBLE, 40L, 4.0);
                MemorySegment options = arena.allocate(VOXELS);
                options.set(JAVA_INT, 0L, 0);          // ⟦模式|mode⟧
                options.set(JAVA_BYTE, 4L, (byte) 0);  // ⟦dynamic_body|dynamic_body⟧
                options.set(JAVA_INT, 8L, 0);          // ⟦small_voxel_limit|small_voxel_limit⟧
                options.set(JAVA_INT, 12L, 0);         // ⟦mesh_voxel_limit|mesh_voxel_limit⟧
                long ground = (long) insertCollider.invokeExact(world,
                        (MemorySegment) colliderBuild.invokeExact((MemorySegment) voxelAabb.invokeExact(
                                aabb, 0.5, 0.5, 0.5, options)));
                if (ground == 0L)
                    throw new IllegalStateException("ground: " + (int) lastCode.invokeExact());

                MemorySegment on = arena.allocate(BOOL);
                on.set(JAVA_BYTE, 0L, (byte) 1);
                if (!ok((MemorySegment) enableCollision.invokeExact(
                        (SegmentAllocator) arena, world, pile, 0.03, on)))
                    throw new IllegalStateException("coupling: " + (int) lastCode.invokeExact());

                // ⟦4. 壳：一块玻璃板，64 个 Voronoi 单元，FractureMaterial 为 5 个 double。|4. The shell: a pane of glass, 64 Voronoi cells, FractureMaterial 5 doubles.⟧
                MemorySegment material = arena.allocate(MATERIAL);
                material.set(C_DOUBLE, 0L, 50e9);      // ⟦youngs_modulus|youngs_modulus⟧
                material.set(C_DOUBLE, 8L, 0.25);      // ⟦poisson_ratio|poisson_ratio⟧
                material.set(C_DOUBLE, 16L, 1.2e6);    // ⟦fracture_toughness|fracture_toughness⟧
                material.set(C_DOUBLE, 24L, 120.0);    // ⟦surface_energy|surface_energy⟧
                material.set(C_DOUBLE, 32L, 2500.0);   // ⟦密度|density⟧
                MemorySegment seeds = arena.allocate(24L * 64);
                for (int i = 0; i < 64; i++) {         // ⟦确定性，无随机数生成|deterministic, no RNG⟧
                    seeds.set(C_DOUBLE, 24L * i,      -0.4 + 0.1 * (i % 8));
                    seeds.set(C_DOUBLE, 24L * i + 8,  -0.9 + 0.225 * (i / 8));
                    seeds.set(C_DOUBLE, 24L * i + 16, 0.0);
                }
                MemorySegment shape = arena.allocate(SHAPE);
                shape.set(JAVA_INT, 0L, 1);            // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧
                shape.set(C_DOUBLE, 8L, 0.5);
                shape.set(C_DOUBLE, 16L, 1.0);
                shape.set(C_DOUBLE, 24L, 0.02);
                shape.set(C_DOUBLE, 32L, 0.0);
                int pane = (int) voronoi.invokeExact(world, shape,
                        vec(arena, 0.0, 0.0, 1.5),
                        vec(arena, -0.5, -1.0, -0.02), vec(arena, 0.5, 1.0, 0.02),
                        seeds, 64, material, on, 0.0);
                if (pane < 0)
                    throw new IllegalStateException("pane: " + (int) lastCode.invokeExact());

                // ⟦5. 路由：小碎片变成颗粒，其余保持刚体碎片。|5. The routing: small pieces become grains, the rest stay rigid fragments.⟧
                if (!ok((MemorySegment) linkDebris.invokeExact(
                        (SegmentAllocator) arena, world, pane, pile, 0.12, 0.0005, 0.03)))
                    throw new IllegalStateException("debris link: " + (int) lastCode.invokeExact());
                if (!ok((MemorySegment) setTrigger.invokeExact(
                        (SegmentAllocator) arena, world, pane, 1, 1.0e6)))
                    throw new IllegalStateException("trigger: " + (int) lastCode.invokeExact());

                // ⟦6. 每帧：一次步进，然后读取该步的断裂计数器。|6. Every frame: one step, then that step's break counter.⟧
                MemorySegment ids = arena.allocate(4L * 64);
                for (int f = 0; f < 240; f++) {
                    worldStep.invokeExact(world, 1.0 / 60.0);
                    int broken = (int) autoFracture.invokeExact(world, 1.0, ids, 64);
                    if (broken > 0)
                        System.out.printf("frame %d: %d broken, %d grains%n",
                                f, broken, (int) granularCount.invokeExact(world, pile));
                }

                // ⟦7. 料堆最终的位置：先探测总数，再读取位置。|7. Where the pile ended up: probe the total, then read the positions.⟧
                int total = (int) granularRead.invokeExact(world, pile,
                        MemorySegment.NULL, MemorySegment.NULL, 0);
                MemorySegment pos = arena.allocate(24L * total, 8);
                int copied = (int) granularRead.invokeExact(world, pile, pos, MemorySegment.NULL, total);
                System.out.printf("pile: %d grains%n", total);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const GR_S6_C1_C: &str = r##"/* ⟦完整场景，C 接口：一个沙床、一个脆性壳，以及小碎片|Complete scene, C surface: a sand bed, a brittle shell, and the small pieces⟧
   ⟦填充沙床。|feeding the bed.⟧
   ⟦构建：cc granular.c -I crates/mps-core/include -L target/release -lmps|build: cc granular.c -I crates/mps-core/include -L target/release -lmps⟧ */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

#define SEEDS 64
#define BED_CELLS 32
#define MAX_GRAINS 4096

static int failed(const char *what) {
    fprintf(stderr, "%s: %s\n", what, last_error_message());
    return 1;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return failed("world");

    /* ⟦1. 料堆：一个 DEM 体、颗粒半径和四个接触参数。|1. The pile: one DEM body, grain radius and the four contact parameters.⟧ */
    uint32_t pile = granular_create(world, (struct Vec3){ 0.0, -9.81, 0.0 },
                                    0.03,    /* ⟦particle_radius，只检查不存储|particle_radius, checked not stored⟧ */
                                    900.0,   /* ⟦normal_stiffness|normal_stiffness⟧ */
                                    0.6,     /* ⟦normal_damping|normal_damping⟧ */
                                    0.65,    /* ⟦摩擦，库仑上限|friction, the Coulomb cap⟧ */
                                    0.35);   /* ⟦tangential_damping|tangential_damping⟧ */
    if (pile == UINT32_MAX) return failed("granular_create");

    /* ⟦2. 沙床：三层 32 x 32 的颗粒，静止。|2. The bed: three layers of 32 by 32 grains, at rest.⟧ */
    for (uint32_t ix = 0; ix < BED_CELLS; ix++)
        for (uint32_t iz = 0; iz < BED_CELLS; iz++)
            for (uint32_t iy = 0; iy < 3; iy++)
                if (granular_add_particle(world, pile,
                        -1.0 + ix * 0.065, 0.05 + iy * 0.065, -1.0 + iz * 0.065,
                        0.0, 0.0, 0.0, 0.0005, 0.03) == UINT32_MAX)
                    return failed("grain");

    /* ⟦3. 地面，然后耦合：每个颗粒一个代理球，现在构建。|3. Ground, then the coupling: one proxy ball per grain, built now.⟧ */
    struct ColliderBuilderHandle *ground = collider_builder_create_voxel_aabb(
        (struct AabbDesc){ { -4.0, -0.5, -4.0 }, { 4.0, 0.0, 4.0 } },
        0.5, 0.5, 0.5,
        (struct VoxelColliderOptions){ 0, Bool_FALSE, 0, 0 });
    if (ground == NULL) return failed("ground builder");
    if (world_insert_collider(world, collider_builder_build(ground)) == 0)
        return failed("ground");
    if (!granular_enable_collision(world, pile, 0.03, Bool_TRUE)._0)
        return failed("coupling");

    /* ⟦4. 壳：一块玻璃板，64 个 Voronoi 单元，FractureMaterial 为 5 个 double。|4. The shell: a pane of glass, 64 Voronoi cells, FractureMaterial is 5 doubles.⟧ */
    struct Vec3 seeds[SEEDS];
    for (uint32_t i = 0; i < SEEDS; i++)
        seeds[i] = (struct Vec3){ -0.4 + 0.1 * (i % 8), -0.9 + 0.225 * (i / 8), 0.0 };
    struct FractureMaterial material = { 50e9, 0.25, 1.2e6, 120.0, 2500.0 };
    uint32_t pane = fracture_mesh_body_create_with_voronoi(world,
        (struct ShapeDesc){ ShapeType_Cuboid, 0.5, 1.0, 0.02, 0.0 },
        (struct Vec3){ 0.0, 0.0, 1.5 },                 /* ⟦平移|translation⟧ */
        (struct Vec3){ -0.5, -1.0, -0.02 },             /* ⟦断裂边界，最小值|fracture bounds, min⟧ */
        (struct Vec3){ 0.5, 1.0, 0.02 },                /* ⟦断裂边界，最大值|fracture bounds, max⟧ */
        seeds, SEEDS, material, Bool_TRUE, 0.0);
    if (pane == UINT32_MAX) return failed("pane");

    /* ⟦5. 路由：小碎片变成颗粒，其余保持刚体碎片。|5. The routing: small pieces become grains, the rest stay rigid fragments.⟧ */
    if (!fracture_mesh_body_link_granular_debris(world, pane, pile, 0.12, 0.0005, 0.03)._0)
        return failed("debris link");
    if (!fracture_mesh_body_set_trigger(world, pane, 1, 1.0e6)._0)
        return failed("trigger");                      /* ⟦1 = 应力强度|1 = stress intensity⟧ */

    /* ⟦6. 每帧：一次步进，然后读取该步的断裂计数器。|6. Every frame: one step, then that step's break counter.⟧ */
    uint32_t ids[SEEDS];
    for (uint32_t f = 0; f < 240; f++) {
        world_step(world, 1.0 / 60.0);
        uint32_t broken = world_auto_fracture_from_contact_forces(world, 1.0, ids, SEEDS);
        if (broken > 0)
            printf("frame %u: %u broken, %u grains\n", f, broken,
                   granular_particle_count(world, pile));
    }

    /* ⟦7. 料堆最终的位置：先探测总数，再读取位置。|7. Where the pile ended up: probe the total, then read the positions.⟧ */
    uint32_t total = granular_read_particles(world, pile, NULL, NULL, 0);
    if (total > MAX_GRAINS) return failed("grain buffer");
    struct Vec3 pos[MAX_GRAINS];
    if (granular_read_particles(world, pile, pos, NULL, total) != total)
        return failed("read_particles");
    printf("pile: %u grains\n", total);

    world_destroy(world);
    return 0;
}"##;

const GR_S6_C1_RUST: &str = r##"// ⟦来自 Rust 宿主的同一个沙床、壳和碎片路由：DEM 体、|The same sand bed, shell and debris routing from a Rust host: the DEM body,⟧
// ⟦Voronoi 板和每步断裂计数器，通过 C 符号实现。|the Voronoi pane and the per-step break counter over C symbols.⟧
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

#[repr(C)]
#[derive(Clone, Copy)]
struct AabbDesc {
    mins: Vec3,
    maxs: Vec3,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct VoxelColliderOptions {
    mode: u32,
    dynamic_body: Bool,
    small_voxel_limit: u32,
    mesh_voxel_limit: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct ShapeDesc {
    shape_type: u32,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct FractureMaterial {
    youngs_modulus: f64,
    poisson_ratio: f64,
    fracture_toughness: f64,
    surface_energy: f64,
    density: f64,
}

struct WorldHandle {
    _private: [u8; 0],
}
struct ColliderBuilderHandle {
    _private: [u8; 0],
}
struct ColliderMemHandle {
    _private: [u8; 0],
}

const SEEDS: usize = 64;
const BED_CELLS: u32 = 32;
const CUBOID: u32 = 1;              // ⟦ShapeType_Cuboid|ShapeType_Cuboid⟧

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn last_error_message() -> *const core::ffi::c_char;

    fn granular_create(world: *mut WorldHandle, gravity: Vec3, particle_radius: f64,
                       normal_stiffness: f64, normal_damping: f64, friction: f64,
                       tangential_damping: f64) -> u32;
    fn granular_add_particle(world: *mut WorldHandle, id: u32, x: f64, y: f64, z: f64,
                             vx: f64, vy: f64, vz: f64, mass: f64, radius: f64) -> u32;
    fn granular_particle_count(world: *const WorldHandle, id: u32) -> u32;
    fn granular_read_particles(world: *const WorldHandle, id: u32, out_pos: *mut Vec3,
                               out_vel: *mut Vec3, capacity: u32) -> u32;
    fn granular_enable_collision(world: *mut WorldHandle, id: u32,
                                 particle_radius: f64, enabled: Bool) -> Bool;

    fn collider_builder_create_voxel_aabb(aabb: AabbDesc, voxel_size_x: f64,
                                          voxel_size_y: f64, voxel_size_z: f64,
                                          options: VoxelColliderOptions)
        -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider(world: *mut WorldHandle,
                             memory_handle: *mut ColliderMemHandle) -> u64;

    fn fracture_mesh_body_create_with_voronoi(world: *mut WorldHandle, shape: ShapeDesc,
                                              translation: Vec3, aabb_min: Vec3,
                                              aabb_max: Vec3, seeds: *const Vec3,
                                              seed_count: u32, material: FractureMaterial,
                                              connect_fragments: Bool,
                                              edge_shrink: f64) -> u32;
    fn fracture_mesh_body_link_granular_debris(world: *mut WorldHandle, id: u32, granular_id: u32,
                                               size_threshold: f64, grain_mass: f64,
                                               grain_radius: f64) -> Bool;
    fn fracture_mesh_body_set_trigger(world: *mut WorldHandle, id: u32, mode: u32,
                                      threshold: f64) -> Bool;
    fn world_auto_fracture_from_contact_forces(world: *mut WorldHandle, scale: f64,
                                               out_ids: *mut u32, out_cap: u32) -> u32;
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

        // ⟦1. 料堆：一个 DEM 体、颗粒半径和四个接触参数。|1. The pile: one DEM body, grain radius and the four contact parameters.⟧
        let pile = granular_create(world, Vec3 { x: 0.0, y: -9.81, z: 0.0 },
                                   0.03, 900.0, 0.6, 0.65, 0.35);
        if pile == u32::MAX {
            eprintln!("granular_create: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦2. 沙床：三层 32 x 32 的颗粒，静止。|2. The bed: three layers of 32 by 32 grains, at rest.⟧
        for ix in 0..BED_CELLS {
            for iz in 0..BED_CELLS {
                for iy in 0..3u32 {
                    let grain = granular_add_particle(
                        world, pile,
                        -1.0 + ix as f64 * 0.065,
                        0.05 + iy as f64 * 0.065,
                        -1.0 + iz as f64 * 0.065,
                        0.0, 0.0, 0.0, 0.0005, 0.03,
                    );
                    if grain == u32::MAX {
                        eprintln!("grain: {}", last_error());
                        world_destroy(world);
                        return;
                    }
                }
            }
        }

        // ⟦3. 地面，然后耦合：每个颗粒一个代理球，现在构建。|3. Ground, then the coupling: one proxy ball per grain, built now.⟧
        let ground = collider_builder_create_voxel_aabb(
            AabbDesc {
                mins: Vec3 { x: -4.0, y: -0.5, z: -4.0 },
                maxs: Vec3 { x: 4.0, y: 0.0, z: 4.0 },
            },
            0.5, 0.5, 0.5,
            VoxelColliderOptions {
                mode: 0,
                dynamic_body: BOOL_FALSE,
                small_voxel_limit: 0,
                mesh_voxel_limit: 0,
            },
        );
        if ground.is_null() {
            eprintln!("ground builder: {}", last_error());
            world_destroy(world);
            return;
        }
        if world_insert_collider(world, collider_builder_build(ground)) == 0 {
            eprintln!("ground: {}", last_error());
            world_destroy(world);
            return;
        }
        if granular_enable_collision(world, pile, 0.03, BOOL_TRUE)._0 == 0 {
            eprintln!("coupling: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦4. 壳：一块玻璃板，64 个 Voronoi 单元，FractureMaterial 为 5 个 double。|4. The shell: a pane of glass, 64 Voronoi cells, FractureMaterial 5 doubles.⟧
        let mut seeds = [Vec3 { x: 0.0, y: 0.0, z: 0.0 }; SEEDS];
        for (i, seed) in seeds.iter_mut().enumerate() {
            let i = i as u32;
            *seed = Vec3 {
                x: -0.4 + 0.1 * (i % 8) as f64,
                y: -0.9 + 0.225 * (i / 8) as f64,
                z: 0.0,
            };
        }
        let pane = fracture_mesh_body_create_with_voronoi(
            world,
            ShapeDesc { shape_type: CUBOID, a: 0.5, b: 1.0, c: 0.02, d: 0.0 },
            Vec3 { x: 0.0, y: 0.0, z: 1.5 },
            Vec3 { x: -0.5, y: -1.0, z: -0.02 },
            Vec3 { x: 0.5, y: 1.0, z: 0.02 },
            seeds.as_ptr(),
            SEEDS as u32,
            FractureMaterial {
                youngs_modulus: 50e9,
                poisson_ratio: 0.25,
                fracture_toughness: 1.2e6,
                surface_energy: 120.0,
                density: 2500.0,
            },
            BOOL_TRUE,
            0.0,
        );
        if pane == u32::MAX {
            eprintln!("pane: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦5. 路由：小碎片变成颗粒，其余保持刚体碎片。|5. The routing: small pieces become grains, the rest stay rigid fragments.⟧
        if fracture_mesh_body_link_granular_debris(world, pane, pile, 0.12, 0.0005, 0.03)._0 == 0 {
            eprintln!("debris link: {}", last_error());
            world_destroy(world);
            return;
        }
        if fracture_mesh_body_set_trigger(world, pane, 1, 1.0e6)._0 == 0 {
            eprintln!("trigger: {}", last_error());
            world_destroy(world);
            return;
        }

        // ⟦6. 每帧：一次步进，然后读取该步的断裂计数器。|6. Every frame: one step, then that step's break counter.⟧
        let mut ids = [0u32; SEEDS];
        for f in 0..240 {
            world_step(world, 1.0 / 60.0);
            let broken = world_auto_fracture_from_contact_forces(
                world, 1.0, ids.as_mut_ptr(), SEEDS as u32);
            if broken > 0 {
                println!("frame {}: {} broken, {} grains",
                         f, broken, granular_particle_count(world, pile));
            }
        }

        // ⟦7. 料堆最终的位置：先探测总数，再读取位置。|7. Where the pile ended up: probe the total, then read the positions.⟧
        let total = granular_read_particles(world, pile, core::ptr::null_mut(),
                                            core::ptr::null_mut(), 0);
        let mut pos = vec![Vec3 { x: 0.0, y: 0.0, z: 0.0 }; total as usize];
        if granular_read_particles(world, pile, pos.as_mut_ptr(), core::ptr::null_mut(),
                                   total) != total
        {
            eprintln!("read_particles: {}", last_error());
            world_destroy(world);
            return;
        }
        println!("pile: {} grains", total);

        world_destroy(world);
    }
}
// ⟦构建：cargo build --release -p mps-jni|build: cargo build --release -p mps-jni⟧
//        ⟦rustc granular.rs --edition 2024 -L target/release -lmps                    （Linux、macOS）|rustc granular.rs --edition 2024 -L target/release -lmps                    (Linux, macOS)⟧
//        ⟦rustc granular.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  （Windows）|rustc granular.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  (Windows)⟧"##;

/// Granular (DEM) debris — a sand pile that receives the small pieces of a fracture.
///
/// Prose lives in `i18n/locales/*.ftl` (`gr-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline.
pub fn GranularTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-granular", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("gr-tag") } }
                h1 { class: "page-title", { t!("gr-title") } }
                p { class: "page-desc", { t!("gr-desc") } }
            }
            div { class: "page-index", "T·19" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("gr-intro") } }
        }

        // ── 1. The body and its grains ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s1-title") } }
            p { class: "p-lead", { t!("gr-s1-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(GR_S1_C1) } } }
            }
            p { class: "p-muted", { t!("gr-s1-p2") } }
            p { class: "p-muted", { t!("gr-s1-p3") } }
        }

        // ── 2. The arguments ────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s2-title") } }
            p { class: "p-lead", { t!("gr-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("gr-s2-t-h1") } }
                        th { { t!("gr-s2-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("gr-s2-t-r1c1") } }
                            td { { t!("gr-s2-t-r1c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r2c1") } }
                            td { { t!("gr-s2-t-r2c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r3c1") } }
                            td { { t!("gr-s2-t-r3c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r4c1") } }
                            td { { t!("gr-s2-t-r4c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r5c1") } }
                            td { { t!("gr-s2-t-r5c2") } }
                        }
                        tr {
                            td { { t!("gr-s2-t-r6c1") } }
                            td { { t!("gr-s2-t-r6c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("gr-s2-p2") } }
            p { class: "p-muted", { t!("gr-s2-p3") } }
        }

        // ── 3. The step ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s3-title") } }
            p { class: "p-lead", { t!("gr-s3-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(GR_S3_C1) } } }
            }
            p { class: "p-muted", { t!("gr-s3-p2") } }
            p { class: "p-muted", { t!("gr-s3-p3") } }
            p { class: "p-muted", { t!("gr-s3-p4") } }
        }

        // ── 4. Debris routing ───────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s4-title") } }
            p { class: "p-lead", { t!("gr-s4-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(GR_S4_C1) } } }
            }
            p { class: "p-muted", { t!("gr-s4-p2") } }
            p { class: "p-muted", { t!("gr-s4-p3") } }
            p { class: "p-muted", { t!("gr-s4-p4") } }
        }

        // ── 5. Counters ─────────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s5-title") } }
            p { class: "p-lead", { t!("gr-s5-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(GR_S5_C1) } } }
            }
            p { class: "p-muted", { t!("gr-s5-p2") } }
            p { class: "p-muted", { t!("gr-s5-p3") } }
        }

        // ── 6. The complete scene ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("gr-s6-title") } }
            p { class: "p-lead", { t!("gr-s6-p1") } }
            // The same scene in four hosts: C, Java/JNI, Java/FFM and Rust.
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(GR_S6_C1_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(GR_S6_C1) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(GR_S6_C1_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(GR_S6_C1_RUST) } } }
            }
        }

        }
    }
}
