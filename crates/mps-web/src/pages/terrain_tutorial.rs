use dioxus::prelude::*;
use dioxus_i18n::t;

// The Java stays in module-level constants: a literal inside `rsx!` is parsed as
// a format string, so the braces of a class body would start an interpolation.
// Every C name below is in the generated header (crates/mps-core/include/
// rigid_body.h); every Java name is a JNI entry in crates/mps-jni.

const TN_S1_TERRAIN: &str = r##"private static final int    SIZE_XZ = 16;          // cells on x and on z
private static final int    SIZE_Y  = 8;           // cells on y
private static final int    SOLID_LAYERS = 2;      // only the bottom layers are solid
private static final double CELL = 0.25;           // one cell edge, metres
private static final double ORIGIN_X = -2.0;
private static final double ORIGIN_Y = 0.0;
private static final double ORIGIN_Z = -2.0;

private static long buildTerrain(long world) {
    // A chunk is a flat byte array: 0 = empty, non-zero = solid, indexed
    // x + size_x * (z + size_z * y).
    byte[] chunk = new byte[SIZE_XZ * SIZE_Y * SIZE_XZ];
    for (int y = 0; y < SIZE_Y; y++)
        for (int z = 0; z < SIZE_XZ; z++)
            for (int x = 0; x < SIZE_XZ; x++)
                if (y < SOLID_LAYERS) chunk[x + SIZE_XZ * (z + SIZE_XZ * y)] = 1;

    // The byte[] entry copies the grid and needs at least the grid volume in
    // bytes; a shorter array sets ERR_INVALID_ARGUMENT (2) and returns no builder.
    long builder = colliderBuilderCreateVoxelBytes(chunk,
            SIZE_XZ, SIZE_Y, SIZE_XZ,              // size_x, size_y, size_z
            CELL, CELL, CELL,                      // one cell edge per axis
            ORIGIN_X, ORIGIN_Y, ORIGIN_Z,          // world position of cell (0,0,0)
            2,                                     // mode 2: greedy cuboids, a solid volume
            0,                                     // dynamic_body: static chunk
            0, 0);                                 // small_voxel_limit, mesh_voxel_limit
    if (builder < 0) throw new IllegalStateException("terrain builder: " + abiLastErrorCode());
    colliderBuilderSetFriction(builder, 0.9);

    // No parent body: the collider stays where it was built, so it is terrain.
    long terrain = worldInsertCollider(world, colliderBuilderBuild(builder));
    if (terrain < 0) throw new IllegalStateException("terrain: " + abiLastErrorCode());
    return terrain;
}"##;

const TN_S2_BLOB: &str = r##"private static final int    BLOB = 4;              // soft-body cells on each axis
private static final double BLOB_Y = 1.5;          // build origin: above the surface
private static final double BLOB_RADIUS = 0.1;     // proxy ball radius, metres

private static int buildBlob(long world, Arena arena) {
    byte[] cells = new byte[BLOB * BLOB * BLOB];   // same layout, all solid
    Arrays.fill(cells, (byte) 1);

    // The FFI takes a native address, so the grid is copied into an arena segment
    // and the segment outlives the call.
    MemorySegment grid = arena.allocate(cells.length);
    MemorySegment.copy(cells, 0, grid, ValueLayout.JAVA_BYTE, 0, cells.length);

    long id = softBodyVoxelBuild(world, grid.address(), cells.length,
            BLOB, BLOB, BLOB,              // size_x, size_y, size_z
            CELL,                          // one cell edge, uniform here
            -0.5, BLOB_Y, -0.5,            // build origin: over the cells to be dug
            0.2,                           // particle mass (kg)
            100.0,                         // spring stiffness (N/m)
            2.0,                           // spring damping (N*s/m)
            0);                            // pin_boundary 0: every particle is free
    if (id < 0) throw new IllegalStateException("softBodyVoxelBuild: " + abiLastErrorCode());
    int blob = (int) id;

    // Coupling: one dynamic ball per free particle, carrying that particle's mass.
    if (!softBodyEnableCollision(world, blob, BLOB_RADIUS, 1))
        throw new IllegalStateException("blob coupling: " + abiLastErrorCode());
    return blob;
}"##;

const TN_S3_LAND: &str = r##"// The proxy ball is a normal dynamic body, so the blob falls and is stopped by
// the terrain collider instead of passing through it.
for (int frame = 0; frame < 180; frame++) {
    worldStep(world, 1.0 / 60.0);
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
}

// What holds it up: the net contact vector per particle, summed over the active
// contact pairs of the ball that carries it. A null pointer with capacity 0
// only reports the count, so probe first and allocate second.
int n = softBodyParticleCount(world, blob);
MemorySegment fx = arena.allocate(8L * n);
MemorySegment fy = arena.allocate(8L * n);
MemorySegment fz = arena.allocate(8L * n);
int reported = softBodyReadContactForce(world, blob, fx.address(), fy.address(), fz.address(), n);

// Extent and centroid in one call; any out-pointer may be null to skip it.
MemorySegment min = arena.allocate(24);            // Vec3 = 3 x f64
MemorySegment max = arena.allocate(24);
MemorySegment centre = arena.allocate(24);
if (!softBodyReadAabb(world, blob, min.address(), max.address(), centre.address()))
    throw new IllegalStateException("aabb: " + abiLastErrorCode());
System.out.printf("resting: centre y %.3f m, lowest y %.3f m, %d particles%n",
        centre.get(ValueLayout.JAVA_DOUBLE, 8),
        min.get(ValueLayout.JAVA_DOUBLE, 8), reported);"##;

const TN_S4_DIG: &str = r##"// The blob's build grid covers terrain cells 6..9 on x and on z: its origin is
// -0.5 and one cell is 0.25 wide. Remove the top solid layer there, one call per
// cell; the collider keeps its handle and only its shape is rebuilt.
for (int z = 6; z <= 9; z++)
    for (int x = 6; x <= 9; x++)
        if (!colliderVoxelEdit(world, terrain, x, SOLID_LAYERS - 1, z, 0))
            throw new IllegalStateException("dig: " + abiLastErrorCode());

// A cell can be read back, so the host needs no mirror of the grid.
MemorySegment solid = arena.allocate(1);           // one u8
if (!colliderVoxelGet(world, terrain, 6, SOLID_LAYERS - 1, 6, solid.address()))
    throw new IllegalStateException("cell read: " + abiLastErrorCode());
if (solid.get(ValueLayout.JAVA_BYTE, 0) != 0)
    throw new IllegalStateException("cell still solid");

// The blob keeps every particle here: the overlap test compares the dug world
// cell with the grid the body was built from, which sits above the crater. It
// slumps because its proxy balls lost their support, not because it lost mass.
for (int frame = 0; frame < 120; frame++) worldStep(world, 1.0 / 60.0);

// The other direction: dig one cell of the blob's own grid. That removes one
// particle and its springs; the survivors shift down by one index, and the
// coupling call rebuilds the proxy set for the new count.
if (!softBodyVoxelDig(world, blob, 1, BLOB - 1, 1))
    throw new IllegalStateException("soft dig: " + abiLastErrorCode());
if (!softBodyEnableCollision(world, blob, BLOB_RADIUS, 1))
    throw new IllegalStateException("proxy rebuild: " + abiLastErrorCode());"##;

const TN_S5_GRAINS: &str = r##"// One DEM body receives the dug cells. The gravity is the acceleration of every
// grain; the four contact arguments are stiffness, damping, the Coulomb cap and
// tangential damping. The radius here is only validated.
long gid = softGranularCreate(world, 0, -9.81, 0,
        0.05,        // particle_radius
        900.0,       // normal_stiffness (N/m)
        0.6,         // normal_damping (N*s/m)
        0.7,         // friction, inherited by the proxy balls
        0.3);        // tangential_damping, 0..1
if (gid < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
int grains = (int) gid;

// Couple before digging: every existing grain gets a ball proxy, so the pile
// lands on the voxel terrain instead of falling through it.
if (!softGranularEnableCollision(world, grains, 0.05, 1))
    throw new IllegalStateException("grain coupling: " + abiLastErrorCode());

// From now on one real solid-to-empty flip spawns one grain at the cell centre.
// The body must exist already; -1 in that slot unlinks and ignores the rest.
if (!softGranularLinkVoxelDig(world, grains, 0.02, 0.05))
    throw new IllegalStateException("dig link: " + abiLastErrorCode());

// ... dig the cells, as in the section above ...

// A spawned grain has no proxy yet, so coupling is called once more after the
// batch: it tears the old set down and rebuilds it for the current count.
if (!softGranularEnableCollision(world, grains, 0.05, 1))
    throw new IllegalStateException("grain re-sync: " + abiLastErrorCode());

System.out.printf("grains: %d%n", softGranularParticleCount(world, grains));"##;

const TN_S6_SCENE: &str = r##"// TerrainSlump.java — a voxel chunk, a soft blob, a dug crater, and its grains.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.util.Arrays;

import static org.polaris2023.mps.MPSNative.*;

public final class TerrainSlump {
    private static final int    SIZE_XZ = 16;
    private static final int    SIZE_Y  = 8;
    private static final int    SOLID_LAYERS = 2;
    private static final int    BLOB = 4;
    private static final double CELL = 0.25;
    private static final double ORIGIN_X = -2.0;
    private static final double ORIGIN_Y = 0.0;
    private static final double ORIGIN_Z = -2.0;
    private static final double BLOB_Y = 1.5;
    private static final double BLOB_RADIUS = 0.1;

    public static void main(String[] args) {
        System.load(args[0]);                       // libmps.so / mps.dll / libmps.dylib
        long world = worldCreate(0, -9.81, 0);

        try (Arena arena = Arena.ofConfined()) {
            long terrain = buildTerrain(world);
            int blob = buildBlob(world, arena);

            // The grains: created, coupled, then linked to the digging.
            long gid = softGranularCreate(world, 0, -9.81, 0, 0.05, 900.0, 0.6, 0.7, 0.3);
            if (gid < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
            int grains = (int) gid;
            if (!softGranularEnableCollision(world, grains, 0.05, 1))
                throw new IllegalStateException("grain coupling: " + abiLastErrorCode());
            if (!softGranularLinkVoxelDig(world, grains, 0.02, 0.05))
                throw new IllegalStateException("dig link: " + abiLastErrorCode());

            // Let the blob land on the terrain collider.
            for (int frame = 0; frame < 180; frame++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
            }

            // Dig the top solid layer under the blob, one cell per call.
            for (int z = 6; z <= 9; z++)
                for (int x = 6; x <= 9; x++)
                    if (!colliderVoxelEdit(world, terrain, x, SOLID_LAYERS - 1, z, 0))
                        throw new IllegalStateException("dig: " + abiLastErrorCode());

            // One grain was spawned per dug cell; re-sync the proxy set.
            if (!softGranularEnableCollision(world, grains, 0.05, 1))
                throw new IllegalStateException("grain re-sync: " + abiLastErrorCode());

            // The blob settles into the crater and the grains fall in with it.
            for (int frame = 0; frame < 120; frame++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
            }

            // Where the blob ended up, and how many particles each body has.
            MemorySegment min = arena.allocate(24);
            MemorySegment max = arena.allocate(24);
            MemorySegment centre = arena.allocate(24);
            if (!softBodyReadAabb(world, blob, min.address(), max.address(), centre.address()))
                throw new IllegalStateException("aabb: " + abiLastErrorCode());
            System.out.printf("blob centre y %.3f m, lowest y %.3f m%n",
                    centre.get(ValueLayout.JAVA_DOUBLE, 8),
                    min.get(ValueLayout.JAVA_DOUBLE, 8));
            System.out.printf("blob particles %d, grains %d%n",
                    softBodyParticleCount(world, blob),
                    softGranularParticleCount(world, grains));
        } finally {
            worldDestroy(world);
        }
    }

    private static long buildTerrain(long world) {
        byte[] chunk = new byte[SIZE_XZ * SIZE_Y * SIZE_XZ];
        for (int y = 0; y < SIZE_Y; y++)
            for (int z = 0; z < SIZE_XZ; z++)
                for (int x = 0; x < SIZE_XZ; x++)
                    if (y < SOLID_LAYERS) chunk[x + SIZE_XZ * (z + SIZE_XZ * y)] = 1;

        long builder = colliderBuilderCreateVoxelBytes(chunk,
                SIZE_XZ, SIZE_Y, SIZE_XZ,
                CELL, CELL, CELL,
                ORIGIN_X, ORIGIN_Y, ORIGIN_Z,
                2, 0, 0, 0);
        if (builder < 0) throw new IllegalStateException("terrain builder: " + abiLastErrorCode());
        colliderBuilderSetFriction(builder, 0.9);

        long terrain = worldInsertCollider(world, colliderBuilderBuild(builder));
        if (terrain < 0) throw new IllegalStateException("terrain: " + abiLastErrorCode());
        return terrain;
    }

    private static int buildBlob(long world, Arena arena) {
        byte[] cells = new byte[BLOB * BLOB * BLOB];
        Arrays.fill(cells, (byte) 1);
        MemorySegment grid = arena.allocate(cells.length);
        MemorySegment.copy(cells, 0, grid, ValueLayout.JAVA_BYTE, 0, cells.length);

        long id = softBodyVoxelBuild(world, grid.address(), cells.length,
                BLOB, BLOB, BLOB, CELL,
                -0.5, BLOB_Y, -0.5,
                0.2, 100.0, 2.0,
                0);
        if (id < 0) throw new IllegalStateException("softBodyVoxelBuild: " + abiLastErrorCode());
        int blob = (int) id;
        if (!softBodyEnableCollision(world, blob, BLOB_RADIUS, 1))
            throw new IllegalStateException("blob coupling: " + abiLastErrorCode());
        return blob;
    }
}"##;

const TN_S6_SCENE_FFM: &str = r##"// TerrainSlumpFfm.java -- the same scene through java.lang.foreign: every entry
// is a downcall to its C symbol, and every struct is a group layout.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class TerrainSlumpFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    // struct Vec3 { double x, y, z; } and struct Bool { uint8_t _0; }.
    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    // VoxelColliderOptions: u32 mode, one-byte dynamic_body, three pad bytes,
    // then the two u32 limits.
    private static final MemoryLayout VOXEL = MemoryLayout.structLayout(
            JAVA_INT, JAVA_BYTE, MemoryLayout.paddingLayout(3), JAVA_INT, JAVA_INT);

    private static final int    SIZE_XZ = 16, SIZE_Y = 8, SOLID_LAYERS = 2, BLOB = 4;
    private static final double CELL = 0.25;
    private static final double ORIGIN_X = -2.0, ORIGIN_Y = 0.0, ORIGIN_Z = -2.0;
    private static final double BLOB_Y = 1.5, BLOB_RADIUS = 0.1;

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
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // mps_ffm
            MethodHandle supports = down(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supports.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // libmps
            MethodHandle worldCreate  = down(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldStep    = down(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle worldDestroy = down(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            MethodHandle lastCode     = down(lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));

            // The C entry takes the grid as a byte pointer plus the three sizes,
            // and an options struct where Java passes four separate ints.
            MethodHandle createVoxels = down(lib, "collider_builder_create_voxels",
                    FunctionDescriptor.of(ADDRESS, ADDRESS,
                            JAVA_INT, JAVA_INT, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            VEC3, VOXEL));
            MethodHandle setFriction    = down(lib, "collider_builder_set_friction",
                    FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle colliderBuild  = down(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertCollider = down(lib, "world_insert_collider",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));

            MethodHandle softVoxelBuild = down(lib, "soft_body_voxel_build",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_INT, C_DOUBLE, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, BOOL));
            MethodHandle softCouple = down(lib, "soft_body_enable_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, BOOL));
            MethodHandle granularCreate = down(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle granularCouple = down(lib, "granular_enable_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, BOOL));
            MethodHandle linkDig = down(lib, "granular_link_voxel_dig",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, C_DOUBLE));
            // The cell coordinate is int64_t in the C ABI, not the Java int.
            MethodHandle voxelEdit = down(lib, "collider_voxel_edit",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG,
                            JAVA_LONG, JAVA_LONG, JAVA_LONG, JAVA_INT));
            MethodHandle readAabb = down(lib, "soft_body_read_aabb",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, ADDRESS, ADDRESS, ADDRESS));
            MethodHandle softCount = down(lib, "soft_body_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            MethodHandle grainCount = down(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");
            try {
                // ---- terrain: 16 x 8 x 16 cells, the bottom two layers solid ----
                MemorySegment chunk = arena.allocate(SIZE_XZ * SIZE_Y * SIZE_XZ);
                for (int y = 0; y < SIZE_Y; y++)
                    for (int z = 0; z < SIZE_XZ; z++)
                        for (int x = 0; x < SIZE_XZ; x++)
                            if (y < SOLID_LAYERS)
                                chunk.set(JAVA_BYTE, x + SIZE_XZ * (z + SIZE_XZ * y), (byte) 1);

                MemorySegment options = arena.allocate(VOXEL);
                options.set(JAVA_INT, 0, 2);           // mode 2: greedy cuboids
                options.set(JAVA_BYTE, 4, (byte) 0);   // dynamic_body: static chunk
                options.set(JAVA_INT, 8, 0);           // small_voxel_limit
                options.set(JAVA_INT, 12, 0);          // mesh_voxel_limit

                MemorySegment builder = (MemorySegment) createVoxels.invokeExact(
                        chunk, SIZE_XZ, SIZE_Y, SIZE_XZ, CELL, CELL, CELL,
                        vec(arena, ORIGIN_X, ORIGIN_Y, ORIGIN_Z), options);
                if (builder.address() == 0L)
                    throw new IllegalStateException("terrain builder: " + (int) lastCode.invokeExact());
                setFriction.invokeExact(builder, 0.9);
                long terrain = (long) insertCollider.invokeExact(
                        world, (MemorySegment) colliderBuild.invokeExact(builder));

                // ---- the soft blob: 4^3 solid cells, one particle each ----
                MemorySegment cells = arena.allocate(BLOB * BLOB * BLOB);
                cells.fill((byte) 1);
                MemorySegment pin = arena.allocate(BOOL);       // pin_boundary 0: free particles
                pin.set(JAVA_BYTE, 0, (byte) 0);
                int blob = (int) softVoxelBuild.invokeExact(world, cells, BLOB * BLOB * BLOB,
                        BLOB, BLOB, BLOB, CELL, vec(arena, -0.5, BLOB_Y, -0.5),
                        0.2, 100.0, 2.0, pin);                 // u32 id, -1 on refusal
                if (blob < 0)
                    throw new IllegalStateException("softBodyVoxelBuild: " + (int) lastCode.invokeExact());

                MemorySegment on = arena.allocate(BOOL);
                on.set(JAVA_BYTE, 0, (byte) 1);
                if (((MemorySegment) softCouple.invokeExact(arena, world, blob, BLOB_RADIUS, on))
                        .get(JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("blob coupling: " + (int) lastCode.invokeExact());

                // ---- the grains: created, coupled, then linked to the digging ----
                int grains = (int) granularCreate.invokeExact(world, vec(arena, 0.0, -9.81, 0.0),
                        0.05, 900.0, 0.6, 0.7, 0.3);
                if (grains < 0)
                    throw new IllegalStateException("granularCreate: " + (int) lastCode.invokeExact());
                if (((MemorySegment) granularCouple.invokeExact(arena, world, grains, 0.05, on))
                        .get(JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("grain coupling: " + (int) lastCode.invokeExact());
                if (((MemorySegment) linkDig.invokeExact(arena, world, grains, 0.02, 0.05))
                        .get(JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("dig link: " + (int) lastCode.invokeExact());

                // Let the blob land on the terrain collider.
                for (int frame = 0; frame < 180; frame++) {
                    worldStep.invokeExact(world, 1.0 / 60.0);
                    if ((int) lastCode.invokeExact() != 0)
                        throw new IllegalStateException("step " + frame + ": " + (int) lastCode.invokeExact());
                }

                // Dig the top solid layer under the blob, one cell per call.
                for (int z = 6; z <= 9; z++)
                    for (int x = 6; x <= 9; x++)
                        if (((MemorySegment) voxelEdit.invokeExact(arena, world, terrain,
                                (long) x, (long) (SOLID_LAYERS - 1), (long) z, 0)).get(JAVA_BYTE, 0) == 0)
                            throw new IllegalStateException("dig: " + (int) lastCode.invokeExact());

                // One grain was spawned per dug cell; re-sync the proxy set.
                if (((MemorySegment) granularCouple.invokeExact(arena, world, grains, 0.05, on))
                        .get(JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("grain re-sync: " + (int) lastCode.invokeExact());

                // The blob settles into the crater and the grains fall in with it.
                for (int frame = 0; frame < 120; frame++) {
                    worldStep.invokeExact(world, 1.0 / 60.0);
                    if ((int) lastCode.invokeExact() != 0)
                        throw new IllegalStateException("step " + frame + ": " + (int) lastCode.invokeExact());
                }

                // ---- where the blob ended up, and how many particles each body has ----
                MemorySegment min = arena.allocate(VEC3);
                MemorySegment max = arena.allocate(VEC3);
                MemorySegment centre = arena.allocate(VEC3);
                if (((MemorySegment) readAabb.invokeExact(arena, world, blob, min, max, centre))
                        .get(JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("aabb: " + (int) lastCode.invokeExact());
                System.out.printf("blob centre y %.3f m, lowest y %.3f m%n",
                        centre.get(C_DOUBLE, 8), min.get(C_DOUBLE, 8));
                System.out.printf("blob particles %d, grains %d%n",
                        (int) softCount.invokeExact(world, blob),
                        (int) grainCount.invokeExact(world, grains));
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const TN_S6_SCENE_C: &str = r##"/* Complete scene, C surface: a voxel chunk, a soft blob, a dug crater, and the
   grains it routes into.
   build: cc terrain.c -I crates/mps-core/include -L target/release -lmps */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "rigid_body.h"

#define SIZE_XZ 16
#define SIZE_Y 8
#define SOLID_LAYERS 2
#define BLOB 4

static const double CELL = 0.25;
static const double ORIGIN_X = -2.0;
static const double ORIGIN_Y = 0.0;
static const double ORIGIN_Z = -2.0;
static const double BLOB_Y = 1.5;
static const double BLOB_RADIUS = 0.1;

static int failed(const char *what) {
    fprintf(stderr, "%s: %s\n", what, last_error_message());
    return 1;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return failed("world");

    /* Terrain: 16 x 8 x 16 cells, the bottom two layers solid. */
    uint8_t chunk[SIZE_XZ * SIZE_Y * SIZE_XZ];
    memset(chunk, 0, sizeof chunk);
    for (uint32_t y = 0; y < SIZE_Y; y++)
        for (uint32_t z = 0; z < SIZE_XZ; z++)
            for (uint32_t x = 0; x < SIZE_XZ; x++)
                if (y < SOLID_LAYERS) chunk[x + SIZE_XZ * (z + SIZE_XZ * y)] = 1;

    /* mode 2 = greedy cuboids; dynamic_body 0 = a static chunk. */
    struct ColliderBuilderHandle *builder = collider_builder_create_voxels(
        chunk, SIZE_XZ, SIZE_Y, SIZE_XZ, CELL, CELL, CELL,
        (struct Vec3){ ORIGIN_X, ORIGIN_Y, ORIGIN_Z },
        (struct VoxelColliderOptions){ 2, Bool_FALSE, 0, 0 });
    if (builder == NULL) return failed("terrain builder");
    collider_builder_set_friction(builder, 0.9);
    ColliderHandleRaw terrain = world_insert_collider(world, collider_builder_build(builder));
    if (terrain == 0) return failed("terrain");

    /* The soft blob: 4^3 solid cells, one particle each, boundary free. */
    uint8_t cells[BLOB * BLOB * BLOB];
    memset(cells, 1, sizeof cells);
    uint32_t blob = soft_body_voxel_build(world, cells, BLOB * BLOB * BLOB,
        BLOB, BLOB, BLOB, CELL,
        (struct Vec3){ -0.5, BLOB_Y, -0.5 },
        0.2, 100.0, 2.0, Bool_FALSE);
    if (blob == UINT32_MAX) return failed("soft_body_voxel_build");
    if (!soft_body_enable_collision(world, blob, BLOB_RADIUS, Bool_TRUE)._0)
        return failed("blob coupling");

    /* The grains: created, coupled, then linked to the digging. */
    uint32_t grains = granular_create(world, (struct Vec3){ 0.0, -9.81, 0.0 },
                                      0.05, 900.0, 0.6, 0.7, 0.3);
    if (grains == UINT32_MAX) return failed("granular_create");
    if (!granular_enable_collision(world, grains, 0.05, Bool_TRUE)._0)
        return failed("grain coupling");
    if (!granular_link_voxel_dig(world, grains, 0.02, 0.05)._0)
        return failed("dig link");

    /* Let the blob land on the terrain collider. */
    for (uint32_t frame = 0; frame < 180; frame++) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) return failed("step");
    }

    /* Dig the top solid layer under the blob, one cell per call. */
    for (int64_t z = 6; z <= 9; z++)
        for (int64_t x = 6; x <= 9; x++)
            if (!collider_voxel_edit(world, terrain, x, SOLID_LAYERS - 1, z, 0)._0)
                return failed("dig");

    /* One grain was spawned per dug cell; re-sync the proxy set. */
    if (!granular_enable_collision(world, grains, 0.05, Bool_TRUE)._0)
        return failed("grain re-sync");

    /* The blob settles into the crater and the grains fall in with it. */
    for (uint32_t frame = 0; frame < 120; frame++) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) return failed("step");
    }

    /* Where the blob ended up, and how many particles each body has. */
    struct Vec3 min, max, centre;
    if (!soft_body_read_aabb(world, blob, &min, &max, &centre)._0)
        return failed("aabb");
    printf("blob centre y %.3f m, lowest y %.3f m\n", centre.y, min.y);
    printf("blob particles %u, grains %u\n",
           soft_body_particle_count(world, blob),
           granular_particle_count(world, grains));

    world_destroy(world);
    return 0;
}"##;

const TN_S6_SCENE_RUST: &str = r##"// The same slump from a Rust host: a voxel chunk built from a byte grid, a soft
// blob, the dig call, and the grains the crater feeds.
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
struct VoxelColliderOptions {
    mode: u32,
    dynamic_body: Bool,
    small_voxel_limit: u32,
    mesh_voxel_limit: u32,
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

const SIZE_XZ: u32 = 16;
const SIZE_Y: u32 = 8;
const SOLID_LAYERS: u32 = 2;
const BLOB: u32 = 4;
const CELL: f64 = 0.25;
const ORIGIN: Vec3 = Vec3 { x: -2.0, y: 0.0, z: -2.0 };
const BLOB_Y: f64 = 1.5;
const BLOB_RADIUS: f64 = 0.1;

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const core::ffi::c_char;

    fn collider_builder_create_voxels(voxels: *const u8, size_x: u32, size_y: u32,
                                      size_z: u32, voxel_size_x: f64, voxel_size_y: f64,
                                      voxel_size_z: f64, origin: Vec3,
                                      options: VoxelColliderOptions)
        -> *mut ColliderBuilderHandle;
    fn collider_builder_set_friction(builder: *mut ColliderBuilderHandle, friction: f64);
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider(world: *mut WorldHandle,
                             memory_handle: *mut ColliderMemHandle) -> u64;
    fn collider_voxel_edit(world: *mut WorldHandle, handle: u64, x: i64, y: i64, z: i64,
                           solid: i32) -> Bool;

    fn soft_body_voxel_build(world: *mut WorldHandle, voxels: *const u8, voxels_len: u32,
                             size_x: u32, size_y: u32, size_z: u32, voxel_size: f64,
                             origin: Vec3, particle_mass: f64, stiffness: f64,
                             damping: f64, pin_boundary: Bool) -> u32;
    fn soft_body_enable_collision(world: *mut WorldHandle, id: u32,
                                  particle_radius: f64, enabled: Bool) -> Bool;
    fn soft_body_read_aabb(world: *const WorldHandle, id: u32, out_min: *mut Vec3,
                           out_max: *mut Vec3, out_centroid: *mut Vec3) -> Bool;
    fn soft_body_particle_count(world: *const WorldHandle, id: u32) -> u32;

    fn granular_create(world: *mut WorldHandle, gravity: Vec3, particle_radius: f64,
                       normal_stiffness: f64, normal_damping: f64, friction: f64,
                       tangential_damping: f64) -> u32;
    fn granular_enable_collision(world: *mut WorldHandle, id: u32,
                                 particle_radius: f64, enabled: Bool) -> Bool;
    fn granular_link_voxel_dig(world: *mut WorldHandle, dig_grain_body: u32,
                               grain_mass: f64, grain_radius: f64) -> Bool;
    fn granular_particle_count(world: *const WorldHandle, id: u32) -> u32;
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

        // Terrain: 16 x 8 x 16 cells, the bottom two layers solid.
        let mut chunk = vec![0u8; (SIZE_XZ * SIZE_Y * SIZE_XZ) as usize];
        for y in 0..SIZE_Y {
            for z in 0..SIZE_XZ {
                for x in 0..SIZE_XZ {
                    if y < SOLID_LAYERS {
                        chunk[(x + SIZE_XZ * (z + SIZE_XZ * y)) as usize] = 1;
                    }
                }
            }
        }

        // mode 2 = greedy cuboids; dynamic_body 0 = a static chunk.
        let builder = collider_builder_create_voxels(
            chunk.as_ptr(), SIZE_XZ, SIZE_Y, SIZE_XZ, CELL, CELL, CELL, ORIGIN,
            VoxelColliderOptions {
                mode: 2,
                dynamic_body: BOOL_FALSE,
                small_voxel_limit: 0,
                mesh_voxel_limit: 0,
            },
        );
        if builder.is_null() {
            eprintln!("terrain builder: {}", last_error());
            world_destroy(world);
            return;
        }
        collider_builder_set_friction(builder, 0.9);
        let terrain = world_insert_collider(world, collider_builder_build(builder));
        if terrain == 0 {
            eprintln!("terrain: {}", last_error());
            world_destroy(world);
            return;
        }

        // The soft blob: 4^3 solid cells, one particle each, boundary free.
        let blob_cells = vec![1u8; (BLOB * BLOB * BLOB) as usize];
        let blob = soft_body_voxel_build(
            world,
            blob_cells.as_ptr(),
            (BLOB * BLOB * BLOB) as u32,
            BLOB, BLOB, BLOB, CELL,
            Vec3 { x: -0.5, y: BLOB_Y, z: -0.5 },
            0.2, 100.0, 2.0,
            BOOL_FALSE,
        );
        if blob == u32::MAX {
            eprintln!("soft_body_voxel_build: {}", last_error());
            world_destroy(world);
            return;
        }
        if soft_body_enable_collision(world, blob, BLOB_RADIUS, BOOL_TRUE)._0 == 0 {
            eprintln!("blob coupling: {}", last_error());
            world_destroy(world);
            return;
        }

        // The grains: created, coupled, then linked to the digging.
        let grains = granular_create(world, Vec3 { x: 0.0, y: -9.81, z: 0.0 },
                                     0.05, 900.0, 0.6, 0.7, 0.3);
        if grains == u32::MAX {
            eprintln!("granular_create: {}", last_error());
            world_destroy(world);
            return;
        }
        if granular_enable_collision(world, grains, 0.05, BOOL_TRUE)._0 == 0 {
            eprintln!("grain coupling: {}", last_error());
            world_destroy(world);
            return;
        }
        if granular_link_voxel_dig(world, grains, 0.02, 0.05)._0 == 0 {
            eprintln!("dig link: {}", last_error());
            world_destroy(world);
            return;
        }

        // Let the blob land on the terrain collider.
        for frame in 0..180 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                eprintln!("step {}: {}", frame, last_error());
                world_destroy(world);
                return;
            }
        }

        // Dig the top solid layer under the blob, one cell per call.
        for z in 6i64..=9 {
            for x in 6i64..=9 {
                if collider_voxel_edit(world, terrain, x, (SOLID_LAYERS - 1) as i64, z, 0)._0 == 0 {
                    eprintln!("dig: {}", last_error());
                    world_destroy(world);
                    return;
                }
            }
        }

        // One grain was spawned per dug cell; re-sync the proxy set.
        if granular_enable_collision(world, grains, 0.05, BOOL_TRUE)._0 == 0 {
            eprintln!("grain re-sync: {}", last_error());
            world_destroy(world);
            return;
        }

        // The blob settles into the crater and the grains fall in with it.
        for frame in 0..120 {
            world_step(world, 1.0 / 60.0);
            if last_error_code() != 0 {
                eprintln!("step {}: {}", frame, last_error());
                world_destroy(world);
                return;
            }
        }

        // Where the blob ended up, and how many particles each body has.
        let mut min = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        let mut max = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        let mut centre = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        if soft_body_read_aabb(world, blob, &mut min, &mut max, &mut centre)._0 == 0 {
            eprintln!("aabb: {}", last_error());
            world_destroy(world);
            return;
        }
        println!("blob centre y {:.3} m, lowest y {:.3} m", centre.y, min.y);
        println!("blob particles {}, grains {}",
                 soft_body_particle_count(world, blob),
                 granular_particle_count(world, grains));

        world_destroy(world);
    }
}
// build: cargo build --release -p mps-jni
//        rustc terrain.rs --edition 2024 -L target/release -lmps                    (Linux, macOS)
//        rustc terrain.rs --edition 2024 -L target/release -C link-arg=mps.dll.lib  (Windows)"##;

/// Terrain tutorial — a voxel chunk as terrain, a soft body dropped onto it, a
/// dug crater it slumps into, and the dug cells routed into a granular body.
///
/// Prose lives in `i18n/locales/*.ftl` (`tn-*`); the Java snippets live in the
/// constants above so the site's i18n pipeline can never mangle a brace.
pub fn TerrainTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-terrain", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("tn-tag") } }
                    h1 { class: "page-title", { t!("tn-title") } }
                    p { class: "page-desc", { t!("tn-desc") } }
                }
                div { class: "page-index", "T·21" }
            }

            // ── Opening ─────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("tn-intro") } }
            }

            // ── 1. The voxel chunk ──────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tn-s1-title") } }
                p { class: "p-lead", { t!("tn-s1-p1") } }
                p { class: "p-muted", { t!("tn-s1-p2") } }
                p { class: "p-muted", { t!("tn-s1-p3") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("tn-s1-th1") } }
                            th { { t!("tn-s1-th2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("tn-s1-r1c1") } }
                                td { { t!("tn-s1-r1c2") } }
                            }
                            tr {
                                td { { t!("tn-s1-r2c1") } }
                                td { { t!("tn-s1-r2c2") } }
                            }
                            tr {
                                td { { t!("tn-s1-r3c1") } }
                                td { { t!("tn-s1-r3c2") } }
                            }
                            tr {
                                td { { t!("tn-s1-r4c1") } }
                                td { { t!("tn-s1-r4c2") } }
                            }
                        }
                    }
                }
                div { class: "code-block",
                    pre { code { { TN_S1_TERRAIN } } }
                }
                p { class: "p-muted", { t!("tn-s1-p4") } }
            }

            // ── 2. The soft body ────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tn-s2-title") } }
                p { class: "p-lead", { t!("tn-s2-p1") } }
                p { class: "p-muted", { t!("tn-s2-p2") } }
                p { class: "p-muted", { t!("tn-s2-p3") } }
                div { class: "code-block",
                    pre { code { { TN_S2_BLOB } } }
                }
                p { class: "p-muted", { t!("tn-s2-p4") } }
            }

            // ── 3. Landing ──────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tn-s3-title") } }
                p { class: "p-lead", { t!("tn-s3-p1") } }
                p { class: "p-muted", { t!("tn-s3-p2") } }
                div { class: "code-block",
                    pre { code { { TN_S3_LAND } } }
                }
                p { class: "p-muted", { t!("tn-s3-p3") } }
            }

            // ── 4. Digging ──────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tn-s4-title") } }
                p { class: "p-lead", { t!("tn-s4-p1") } }
                p { class: "p-muted", { t!("tn-s4-p2") } }
                p { class: "p-muted", { t!("tn-s4-p3") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("tn-s4-th1") } }
                            th { { t!("tn-s4-th2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("tn-s4-r1c1") } }
                                td { { t!("tn-s4-r1c2") } }
                            }
                            tr {
                                td { { t!("tn-s4-r2c1") } }
                                td { { t!("tn-s4-r2c2") } }
                            }
                            tr {
                                td { { t!("tn-s4-r3c1") } }
                                td { { t!("tn-s4-r3c2") } }
                            }
                            tr {
                                td { { t!("tn-s4-r4c1") } }
                                td { { t!("tn-s4-r4c2") } }
                            }
                            tr {
                                td { { t!("tn-s4-r5c1") } }
                                td { { t!("tn-s4-r5c2") } }
                            }
                        }
                    }
                }
                div { class: "code-block",
                    pre { code { { TN_S4_DIG } } }
                }
                p { class: "p-muted", { t!("tn-s4-p4") } }
            }

            // ── 5. Grains ───────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tn-s5-title") } }
                p { class: "p-lead", { t!("tn-s5-p1") } }
                p { class: "p-muted", { t!("tn-s5-p2") } }
                p { class: "p-muted", { t!("tn-s5-p3") } }
                div { class: "code-block",
                    pre { code { { TN_S5_GRAINS } } }
                }
                p { class: "p-muted", { t!("tn-s5-p4") } }
            }

            // ── 6. Complete scene ───────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tn-s6-title") } }
                p { class: "p-lead", { t!("tn-s6-p1") } }
                p { class: "p-muted", { t!("tn-s6-p2") } }
                // The same scene in four hosts: C, Java/JNI, Java/FFM and Rust.
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { TN_S6_SCENE_C } } }
                    pre { "data-lang": "jni", code { { TN_S6_SCENE } } }
                    pre { "data-lang": "ffm", code { { TN_S6_SCENE_FFM } } }
                    pre { "data-lang": "rust", code { { TN_S6_SCENE_RUST } } }
                }
                p { class: "p-muted", { t!("tn-s6-p3") } }
            }

        }
    }
}
