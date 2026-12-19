use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of the JNI surface.

const JL_S1_C1: &str = r##"// Jelly cube: n particles per axis on a lattice, six tetrahedra per cell.
// (The world and the confined arena come from the recipe chapter, T·1.)
final int n = 3, cells = (n - 1) * (n - 1) * (n - 1);
final double cell = 0.2;                        // metres between neighbours
MemorySegment pos = arena.allocate(24L * n * n * n, 8);      // Vec3 = 3 x f64
for (int z = 0; z < n; z++)
    for (int y = 0; y < n; y++)
        for (int x = 0; x < n; x++) {
            long o = 24L * ((long) z * n * n + (long) y * n + x);
            pos.set(ValueLayout.JAVA_DOUBLE, o,      x * cell);
            pos.set(ValueLayout.JAVA_DOUBLE, o + 8,  2.0 + y * cell);
            pos.set(ValueLayout.JAVA_DOUBLE, o + 16, z * cell);
        }

// Kuhn split of a cube: six tetrahedra, all sharing the cell's 0-7 diagonal.
// The bits of a corner index are +x, +y and +z, in that order.
final int[][] kuhn = { {0,1,3,7}, {0,1,5,7}, {0,2,3,7}, {0,2,6,7}, {0,4,5,7}, {0,4,6,7} };
MemorySegment tets = arena.allocate(16L * 6 * cells, 4);     // 4 u32 per tetrahedron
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

// One call: particles, tetrahedra, their edges as distance constraints, XPBD on
long jelly = softBodyBuildTetraMesh(world, 0, -9.81, 0,
        pos.address(), n * n * n, tets.address(), 6 * cells,
        0.05, 1.0e-4, 8);                       // 50 g a particle, compliance, iterations
if (jelly < 0) throw new IllegalStateException("tetra mesh: " + abiLastErrorCode());"##;

const JL_S2_C1: &str = r##"// The volume constraint gets its own compliance; 0 is hard and incompressible
if (!softBodySetVolumeConservation(world, jelly, 0.0))
    throw new IllegalStateException("volume: " + abiLastErrorCode());

for (int frame = 0; frame < 120; frame++)
    worldStep(world, 1.0 / 60.0);

// Sum of |V| / |V_rest| over the tetrahedra: the tet count at rest, less when squashed
int capacity = 6 * cells * 4;                   // the read capacity counts u32, not cells
int tetCount = softBodyReadTetrahedra(world, jelly, tets.address(), capacity);
double volume = softBodyTotalVolume(world, jelly);
System.out.printf("%d tetrahedra, normalized volume %.4f%n", tetCount, volume);"##;

const JL_S3_C1: &str = r##"// A balloon is a closed shell: softBodyCreate is empty, then come particles,
// faces and cells, one call each.
long balloon = softBodyCreate(world, 0, -9.81, 0);
if (balloon < 0) throw new IllegalStateException("create: " + abiLastErrorCode());

// Distance and tetra constraints are XPBD work: choose that solver before adding them
if (!softBodyConfigureSolver(world, balloon, 1, 8, 1.0e-4))
    throw new IllegalStateException("solver: " + abiLastErrorCode());

// Particle 0 is the centre; 1 to 6 are the six axis points of an octahedron
final double r = 0.5, y0 = 1.6;
final double[][] axis = { {0,0,0}, {r,0,0}, {-r,0,0}, {0,r,0}, {0,-r,0}, {0,0,r}, {0,0,-r} };
for (double[] a : axis)
    if (softBodyAddParticle(world, balloon, a[0], y0 + a[1], a[2], 0.02, 0) < 0)
        throw new IllegalStateException("particle: " + abiLastErrorCode());

// Eight faces: each call also registers its three edges as distance constraints
final int[][] faces = { {1,3,5}, {2,3,5}, {1,4,5}, {2,4,5}, {1,3,6}, {2,3,6}, {1,4,6}, {2,4,6} };
for (int[] f : faces)
    if (!softBodyAddTriangle(world, balloon, f[0], f[1], f[2]))
        throw new IllegalStateException("face: " + abiLastErrorCode());

// The same eight faces closed on the centre: the air the pressure pushes against
for (int[] f : faces)
    if (!softBodyAddTetrahedron(world, balloon, 0, f[0], f[1], f[2]))
        throw new IllegalStateException("cell: " + abiLastErrorCode());

// Force per area, applied outward along the face normals on every step
if (!softBodySetPressure(world, balloon, 1200.0))
    throw new IllegalStateException("pressure: " + abiLastErrorCode());"##;

const JL_S4_C1: &str = r##"// Orthotropic stiffness: the effective compliance of an edge becomes
// base / (x*nx^2 + y*ny^2 + z*nz^2), with n the unit edge direction.
if (!softBodySetAnisotropy(world, jelly, 4.0, 1.0, 1.0, 1))
    throw new IllegalStateException("anisotropy: " + abiLastErrorCode());

// Damping only bleeds velocity; it is not a compliance and moves no rest length
if (!softBodySetDamping(world, jelly, 0.02))
    throw new IllegalStateException("damping: " + abiLastErrorCode());

// Glue: both bodies must enable it. Pairs within radius are pulled to that
// distance; a pair pulled past breakDistance lets go. Infinity is legal.
if (!softBodySetCohesion(world, jelly, 0.15, 8.0, 0.5))
    throw new IllegalStateException("glue jelly: " + abiLastErrorCode());
if (!softBodySetCohesion(world, balloon, 0.15, 8.0, Double.POSITIVE_INFINITY))
    throw new IllegalStateException("glue balloon: " + abiLastErrorCode());

softBodyClearCohesion(world, jelly);            // one side is enough to let go"##;

const JL_S5_C1: &str = r##"// One body, one solver. 0 = MassSpring (Hookean springs, semi-implicit Euler),
// 1 = Xpbd { iterations, compliance }: the switch that makes distance and tetra
// constraints part of the solve at all.
if (!softBodyConfigureSolver(world, jelly, 1, 8, 1.0e-4))
    throw new IllegalStateException("solver: " + abiLastErrorCode());

// The solve belongs to the world; this is the call that moves every soft body
worldStep(world, 1.0 / 60.0);

// The per-body entries are published for ABI stability and are reserved: they
// refuse with 5 = ERR_UNSUPPORTED instead of moving one body behind the world.
int refused = softBodyStepMassSpring(world, jelly, 1.0 / 60.0);
if (refused != 5)
    throw new IllegalStateException("per-body stepping must refuse: " + refused);"##;

const JL_S6_C1: &str = r##"// JellyScene.java — a jelly cube drops on a fixed floor, a glued balloon rides it.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class JellyScene {
    private static final int FIXED = 1;                     // BodyStatus_Fixed

    public static void main(String[] args) {
        System.load(args[0]);                               // libmps.so / mps.dll
        long world = worldCreate(0, -9.81, 0);
        try (Arena arena = Arena.ofConfined()) {
            // A fixed half-space at y = 0: the floor the jelly lands on
            long floor = worldInsertRigidBody(world,
                    rigidBodyBuilderBuild(rigidBodyBuilderCreate(FIXED)));
            worldInsertColliderWithParent(world,
                    colliderBuilderBuild(colliderBuilderCreateHalfSpace(0, 1, 0)), floor);

            final int n = 3;                                // 27 particles, 48 tetrahedra
            long jelly = jellyCube(world, arena, n, 0.2, 0.05);
            long balloon = balloon(world, 1.6, 0.5, 0.02);

            // One dynamic ball per free particle: that is what the floor pushes
            if (!softBodyEnableCollision(world, jelly, 0.05, 1)) fail("jelly collision");
            if (!softBodyEnableCollision(world, balloon, 0.03, 1)) fail("balloon collision");

            // Glue needs both sides, so both bodies opt in
            if (!softBodySetDamping(world, jelly, 0.02)) fail("jelly damping");
            if (!softBodySetCohesion(world, jelly, 0.15, 8.0, 0.5)) fail("jelly glue");
            if (!softBodySetCohesion(world, balloon, 0.15, 8.0, 0.5)) fail("balloon glue");

            for (int frame = 0; frame < 240; frame++)
                worldStep(world, 1.0 / 60.0);               // the only step there is

            System.out.printf("jelly: %.3f of %d tetrahedra%n",
                    softBodyTotalVolume(world, jelly), 6 * (n - 1) * (n - 1) * (n - 1));
            System.out.printf("balloon: %.3f of %d tetrahedra%n",
                    softBodyTotalVolume(world, balloon), 8);
        } finally {
            worldDestroy(world);
        }
    }

    // n particles per axis on a lattice, six tetrahedra per cell, one ABI call.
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

    // A closed octahedron: seven particles, eight faces, eight interior tetrahedra.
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
            div { class: "page-index", "T·13" }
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
                pre { code { { JL_S1_C1 } } }
            }
            p { class: "p-muted", { t!("jl-s1-p3") } }
        }

        // ── 2. Rest volume and the volume constraint ────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s2-title") } }
            p { class: "p-lead", { t!("jl-s2-p1") } }
            p { class: "p-muted", { t!("jl-s2-p2") } }
            div { class: "code-block",
                pre { code { { JL_S2_C1 } } }
            }
            p { class: "p-muted", { t!("jl-s2-p3") } }
        }

        // ── 3. Pressure on a closed shell ───────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s3-title") } }
            p { class: "p-lead", { t!("jl-s3-p1") } }
            p { class: "p-muted", { t!("jl-s3-p2") } }
            div { class: "code-block",
                pre { code { { JL_S3_C1 } } }
            }
            p { class: "p-muted", { t!("jl-s3-p3") } }
        }

        // ── 4. Anisotropy and cohesion ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s4-title") } }
            p { class: "p-lead", { t!("jl-s4-p1") } }
            p { class: "p-muted", { t!("jl-s4-p2") } }
            div { class: "code-block",
                pre { code { { JL_S4_C1 } } }
            }
            p { class: "p-muted", { t!("jl-s4-p3") } }
        }

        // ── 5. The XPBD switch, against cloth ───────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("jl-s5-title") } }
            p { class: "p-lead", { t!("jl-s5-p1") } }
            p { class: "p-muted", { t!("jl-s5-p2") } }
            div { class: "code-block",
                pre { code { { JL_S5_C1 } } }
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
            div { class: "code-block",
                pre { code { { JL_S6_C1 } } }
            }
            p { class: "p-muted", { t!("jl-s6-p2") } }
            p { class: "p-muted", { t!("jl-s6-p3") } }
        }

        }
    }
}
