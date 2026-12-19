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
                div { class: "code-block",
                    pre { code { { TN_S6_SCENE } } }
                }
                p { class: "p-muted", { t!("tn-s6-p3") } }
            }

        }
    }
}
