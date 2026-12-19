use dioxus::prelude::*;
use dioxus_i18n::t;

// The Java stays in module-level constants: a literal inside `rsx!` is parsed as
// a format string, so the braces of a class body would start an interpolation.
// Every C name below is in the generated header (crates/mps-core/include/
// rigid_body.h); every Java name is a JNI entry in crates/mps-jni.

const TR_S2_SET: &str = r##"// The number is a strain ratio, not a length: 0.25 means 25 % longer than rest.
if (!softBodySetTearStrain(world, sheet, 0.25, 1))
    throw new IllegalStateException("tearStrain: " + abiLastErrorCode());

// enabled = 0 switches tearing off; the threshold is ignored and the call still
// succeeds. A threshold <= 0 is treated the same way, never as "tear everything".
if (!softBodySetTearStrain(world, sheet, 0.25, 0))
    throw new IllegalStateException("tearStrain off: " + abiLastErrorCode());

// One criterion per body: the last call replaces the previous one.
if (!softBodySetTearStress(world, sheet, 40.0, 1))       // |k * (len - rest)| > 40
    throw new IllegalStateException("tearStress: " + abiLastErrorCode());
if (!softBodySetTearEnergy(world, sheet, 0.5, 1))        // 0.5 * k * (len - rest)^2 > 0.5
    throw new IllegalStateException("tearEnergy: " + abiLastErrorCode());
if (!softBodySetTearStrain(world, sheet, 0.25, 1))       // back to the strain criterion
    throw new IllegalStateException("tearStrain: " + abiLastErrorCode());

// A pass right now, without advancing time (a no-op when no criterion is set).
if (!softBodyTearNow(world, sheet))
    throw new IllegalStateException("tearNow: " + abiLastErrorCode());"##;

const TR_S3_PULL: &str = r##"private static final int    COLS = 12;
private static final int    ROWS = 10;
private static final double SPACING = 0.25;
private static final double MASS = 0.1;
private static final double TOP_Y = 3.0;
private static final double COMPLIANCE = 2.0e-3;   // soft edges: they can stretch

private static int build(long world) {
    long created = softBodyCreate(world, 0, -9.81, 0);         // starts on MassSpring
    if (created < 0) throw new IllegalStateException("create: " + abiLastErrorCode());
    int id = (int) created;
    if (!softBodyConfigureSolver(world, id, 1, 8, COMPLIANCE))  // XPBD, 8 passes
        throw new IllegalStateException("solver: " + abiLastErrorCode());

    // Particles first, still flat: an edge records its rest length from the
    // spacing at the moment it is added.
    for (int row = 0; row < ROWS; row++) {
        for (int col = 0; col < COLS; col++) {
            long p = softBodyAddParticle(world, id, col * SPACING, TOP_Y - row * SPACING, 0.0,
                    MASS, row == 0 ? 1 : 0);                        // whole top row pinned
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

// ── Pull until the strands break ────────────────────────────────────────────
int sheet = build(world);
if (!softBodySetTearStrain(world, sheet, 0.25, 1))
    throw new IllegalStateException("tearStrain: " + abiLastErrorCode());

// Body gravity is independent of the world's: pull with four times gravity.
if (!softBodySetGravity(world, sheet, 0.0, -39.24, 0.0))
    throw new IllegalStateException("gravity: " + abiLastErrorCode());

// One downward impulse per bottom-row particle: grab the bottom edge and yank.
for (int col = 0; col < COLS; col++) {
    int bottom = (ROWS - 1) * COLS + col;
    if (!softBodyApplyParticleImpulse(world, sheet, bottom, 0.0, -0.5, 0.0))
        throw new IllegalStateException("impulse: " + abiLastErrorCode());
}

int edges = softBodyReadEdges(world, sheet, 0L, 0);        // count only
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

const TR_S4_READ: &str = r##"// Probe the whole topology: a null output pointer with capacity 0 writes nothing
// and only returns the count.
int particles = softBodyReadParticles(world, sheet, 0L, 0L, 0);
int edges     = softBodyReadEdges(world, sheet, 0L, 0);
int faces     = softBodyReadTriangles(world, sheet, 0L, 0);
System.out.printf("%d particles, %d edges, %d faces%n", particles, edges, faces);

// Per-edge strain in read order: springs first, then distance constraints.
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

const TR_S6_SCENE: &str = r##"// TearSheet.java — a 12 x 10 XPBD sheet torn apart by its own weight.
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
    private static final double COMPLIANCE = 2.0e-3;   // soft edges: they can stretch
    private static final double TEAR_STRAIN = 0.25;     // break above 25 % stretch

    public static void main(String[] args) {
        System.load(args[0]);                           // libmps.so / mps.dll / libmps.dylib
        long world = worldCreate(0, -9.81, 0);
        int sheet = build(world);

        if (!softBodySetTearStrain(world, sheet, TEAR_STRAIN, 1))
            throw new IllegalStateException("tearStrain: " + abiLastErrorCode());
        if (!softBodySetSelfCollision(world, sheet, 0.1, 0.0))
            throw new IllegalStateException("selfCollision: " + abiLastErrorCode());
        if (!softBodySetGravity(world, sheet, 0.0, -39.24, 0.0))   // four times world gravity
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

            long particles = softBodyParticleCount(world, sheet);   // still 120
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
        long created = softBodyCreate(world, 0, -9.81, 0);         // starts on MassSpring
        if (created < 0) throw new IllegalStateException("create: " + abiLastErrorCode());
        int id = (int) created;
        if (!softBodyConfigureSolver(world, id, 1, 8, COMPLIANCE))  // XPBD, 8 passes
            throw new IllegalStateException("solver: " + abiLastErrorCode());

        for (int row = 0; row < ROWS; row++) {
            for (int col = 0; col < COLS; col++) {
                long p = softBodyAddParticle(world, id, col * SPACING, TOP_Y - row * SPACING, 0.0,
                        MASS, row == 0 ? 1 : 0);                    // whole top row pinned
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

const TR_S6_SCENE_FFM: &str = r##"// TearSheetFfm.java — the same sheet through C symbols: the layouts below and
// the mps_ffm probe are the whole binding, and every entry is a downcall.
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
    private static final double COMPLIANCE = 2.0e-3;   // soft edges: they can stretch
    private static final double TEAR_STRAIN = 0.25;     // break above 25 % stretch

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            C_DOUBLE.withName("x"), C_DOUBLE.withName("y"), C_DOUBLE.withName("z"));
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);  // struct Bool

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
        // args[0] = mps_ffm probe cdylib, args[1] = world cdylib (libmps / mps.dll).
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

                int particles = (int) particleCount.invokeExact(world, sheet);   // still 120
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
                    pre { code { { TR_S2_SET } } }
                }
                p { class: "p-muted", { t!("tr-s2-p3") } }
            }

            // ── 3. Pulling the sheet ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("tr-s3-title") } }
                p { class: "p-lead", { t!("tr-s3-p1") } }
                p { class: "p-muted", { t!("tr-s3-p2") } }
                div { class: "code-block",
                    pre { code { { TR_S3_PULL } } }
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
                    pre { code { { TR_S4_READ } } }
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
                // No C frame: the complete program is the Java JNI surface itself.
                div { class: "code-lang-group",
                    pre { "data-lang": "jni", code { { TR_S6_SCENE } } }
                    pre { "data-lang": "ffm", code { { TR_S6_SCENE_FFM } } }
                }
                p { class: "p-muted", { t!("tr-s6-p2") } }
                p { class: "p-muted", { t!("tr-s6-p3") } }
            }

        }
    }
}
