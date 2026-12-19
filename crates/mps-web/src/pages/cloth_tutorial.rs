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
                div { class: "page-index", "T·12" }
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
                div { class: "code-block",
                    pre { code { { CL_S6_SCENE } } }
                }
                p { class: "p-muted", { t!("cl-s6-p3") } }
            }

        }
    }
}
