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
    long created = softBodyCreate(world, 0, -9.81, 0);     // starts on MassSpring
    if (created < 0) throw new IllegalStateException("softBodyCreate: " + abiLastErrorCode());
    int id = (int) created;                                // the id-based calls take an int

    // XPBD mode: the edges below are distance constraints, not springs.
    if (!softBodyConfigureSolver(world, id, 1, 8, 0.0))
        throw new IllegalStateException("configureSolver: " + abiLastErrorCode());

    // Row-major grid in the XY plane, hanging down from TOP_Y.
    for (int row = 0; row < ROWS; row++) {
        for (int col = 0; col < COLS; col++) {
            boolean pin = row == 0 && (col == 0 || col == COLS - 1);   // two top corners
            long particle = softBodyAddParticle(world, id,
                    col * SPACING, TOP_Y - row * SPACING, 0.0, MASS, pin ? 1 : 0);
            if (particle < 0)
                throw new IllegalStateException("addParticle: " + abiLastErrorCode());
        }
    }

    // Structural edges: right and down neighbours, rest length from the flat grid.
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

const CL_S2_STEP: &str = r##"// The body is already in XPBD mode; one world step solves every soft body.
for (int frame = 0; frame < 240; frame++) {
    worldStep(world, 1.0 / 60.0);                   // dt must be in (0, 1]
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
}

// Reserved compatibility entries never advance the body:
// softBodyStepMassSpring(world, cloth, 1.0 / 60.0) returns ERR_UNSUPPORTED (5)."##;

const CL_S3_BENDING: &str = r##"// Bending: both diagonals of every cell, each a hard distance constraint.
for (int row = 0; row + 1 < ROWS; row++) {
    for (int col = 0; col + 1 < COLS; col++) {
        int i = row * COLS + col;
        if (!softBodyAddBending(world, cloth, i, i + COLS + 1))
            throw new IllegalStateException("bend: " + abiLastErrorCode());
        if (!softBodyAddBending(world, cloth, i + 1, i + COLS))
            throw new IllegalStateException("bend: " + abiLastErrorCode());
    }
}

// The setters count constraints in insertion order; the add calls return a boolean.
int structural = ROWS * (COLS - 1) + COLS * (ROWS - 1);
if (!softBodySetDistanceConstraintCompliance(world, cloth, structural, 1.0e-4))   // first bend edge
    throw new IllegalStateException("compliance: " + abiLastErrorCode());

if (!softBodySetDamping(world, cloth, 0.02))                 // 2 % velocity loss per step
    throw new IllegalStateException("damping: " + abiLastErrorCode());
if (softBodySetSubsteps(world, cloth, 2) == 0)               // extra passes, capped at 4
    throw new IllegalStateException("substeps: " + abiLastErrorCode());"##;

const CL_S4_ENV: &str = r##"// A steady wind along +Z: 8 m/s^2 of acceleration, 0.2 /s of linear drag.
if (!softBodyApplyWind(world, cloth, 0, 0, 8.0, 0.2))
    throw new IllegalStateException("wind: " + abiLastErrorCode());

// Particle spheres of radius 0.1 m; 0 stiffness is a hard repulsion.
if (!softBodySetSelfCollision(world, cloth, 0.1, 0.0))
    throw new IllegalStateException("selfCollision: " + abiLastErrorCode());"##;

const CL_S5_READ: &str = r##"// Probe the total first: a null output and capacity 0 write nothing.
int n = softBodyReadParticles(world, cloth, 0L, 0L, 0);
if (n <= 0) throw new IllegalStateException("readParticles: " + abiLastErrorCode());

MemorySegment pos = arena.allocate(24L * n, 8);      // Vec3 = 3 x f64
MemorySegment inv = arena.allocate(8L * n, 8);       // 0.0 = pinned
int copied = softBodyReadParticles(world, cloth, pos.address(), inv.address(), n);
if (copied != n) throw new IllegalStateException("readParticles: " + abiLastErrorCode());

for (int i = 0; i < n; i++) {
    if (inv.get(ValueLayout.JAVA_DOUBLE, 8L * i) == 0.0) continue;   // anchor: no motion
    double x = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i);
    double y = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8);
    double z = pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 16);
    // upload (x, y, z) for particle i to the renderer
}"##;

const CL_S6_SCENE: &str = r##"// Flag.java — a 12 x 10 cloth pinned by its two top corners.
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
        System.load(args[0]);                       // libmps.so / mps.dll / libmps.dylib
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

            // Particle 0 is the pinned top-left corner; the last row is free.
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
        long created = softBodyCreate(world, 0, -9.81, 0);     // starts on MassSpring
        if (created < 0) throw new IllegalStateException("softBodyCreate: " + abiLastErrorCode());
        int id = (int) created;                                // the id-based calls take an int
        if (!softBodyConfigureSolver(world, id, 1, 8, 0.0))     // XPBD, rigid edges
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

const CL_S6_SCENE_FFM: &str = r##"// FlagFfm.java — the same flag with no binding layer: every entry is a C symbol
// looked up at run time, and abi_supports_ffm comes from the mps_ffm probe.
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
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);  // struct Bool

    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    // A struct return arrives in a segment the allocator hands back.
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
                    pre { code { { CL_S1_GRID } } }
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
                    pre { code { { CL_S2_STEP } } }
                }
            }

            // ── 3. Compliance, bending, damping ─────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s3-title") } }
                p { class: "p-lead", { t!("cl-s3-p1") } }
                p { class: "p-muted", { t!("cl-s3-p2") } }
                p { class: "p-muted", { t!("cl-s3-p3") } }
                div { class: "code-block",
                    pre { code { { CL_S3_BENDING } } }
                }
                p { class: "p-muted", { t!("cl-s3-p4") } }
            }

            // ── 4. Wind and self-collision ──────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s4-title") } }
                p { class: "p-lead", { t!("cl-s4-p1") } }
                p { class: "p-muted", { t!("cl-s4-p2") } }
                div { class: "code-block",
                    pre { code { { CL_S4_ENV } } }
                }
                p { class: "p-muted", { t!("cl-s4-p3") } }
            }

            // ── 5. Read-back ────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s5-title") } }
                p { class: "p-lead", { t!("cl-s5-p1") } }
                div { class: "code-block",
                    pre { code { { CL_S5_READ } } }
                }
                p { class: "p-muted", { t!("cl-s5-p2") } }
                p { class: "p-muted", { t!("cl-s5-p3") } }
            }

            // ── 6. Complete scene ───────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("cl-s6-title") } }
                p { class: "p-lead", { t!("cl-s6-p1") } }
                p { class: "p-muted", { t!("cl-s6-p2") } }
                // No C frame: the complete program is the Java JNI surface itself.
                div { class: "code-lang-group",
                    pre { "data-lang": "jni", code { { CL_S6_SCENE } } }
                    pre { "data-lang": "ffm", code { { CL_S6_SCENE_FFM } } }
                }
                p { class: "p-muted", { t!("cl-s6-p3") } }
            }

        }
    }
}
