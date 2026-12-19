use dioxus::prelude::*;
use dioxus_i18n::t;

// The Java stays in module-level constants: a literal inside `rsx!` is parsed as a
// format string, so the braces of a class body would start an interpolation.
// Every C name below is in the generated header; every Java name is a JNI entry
// in crates/mps-jni.

const RP_S1_PARTICLES: &str = r##"private static final int    NODES = 17;          // 16 segments across the span
private static final double SPAN = 8.0;           // metres between the two pins
private static final double DECK_Y = 3.0;         // height of both pins
private static final double LINK_MASS = 0.5;      // one free rope particle

private static int build(long world) {
    // A soft body carries its own gravity: the world's uniform gravity is not
    // applied to soft bodies, so this vector is the one the rope falls under.
    long created = softBodyCreate(world, 0, -9.81, 0);
    if (created < 0) throw new IllegalStateException("softBodyCreate: " + abiLastErrorCode());
    int rope = (int) created;                     // the id-based calls take an int

    for (int i = 0; i < NODES; i++) {
        double x = SPAN * i / (NODES - 1);
        boolean pin = i == 0 || i == NODES - 1;   // both ends are anchors
        long p = softBodyAddParticle(world, rope, x, DECK_Y, 0, LINK_MASS, pin ? 1 : 0);
        if (p < 0) throw new IllegalStateException("addParticle: " + abiLastErrorCode());
    }
    return rope;
}"##;

const RP_S2_SOLVER: &str = r##"// Distance constraints belong to the XPBD path: mode 0 = MassSpring, 1 = XPBD.
// iterations is the projection count per step and must be greater than zero;
// compliance is the body default and must be finite and zero or more.
if (!softBodyConfigureSolver(world, rope, 1, 12, 0.0))
    throw new IllegalStateException("configureSolver: " + abiLastErrorCode());

// The solve runs inside world_step and covers every soft body at once.
for (int frame = 0; frame < 240; frame++) {
    worldStep(world, 1.0 / 60.0);                 // dt in (0, 1]
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
}"##;

const RP_S3_EDGES: &str = r##"// One distance constraint per segment. The rest length is the spacing at add
// time, so a straight layout is a straight rest shape.
for (int i = 0; i + 1 < NODES; i++)
    if (!softBodyAddDistanceConstraint(world, rope, i, i + 1, 1.0e-5))
        throw new IllegalStateException("segment " + i + ": " + abiLastErrorCode());

// Bending: an edge over the outer particles of each triple, added hard and then
// softened through its insertion index. Segment edges come first, so the first
// bending edge is at NODES minus 1.
for (int i = 0; i + 2 < NODES; i++) {
    if (!softBodyAddBending(world, rope, i, i + 2))
        throw new IllegalStateException("bend " + i + ": " + abiLastErrorCode());
    if (!softBodySetDistanceConstraintCompliance(world, rope, (NODES - 1) + i, 1.0e-4))
        throw new IllegalStateException("bend compliance " + i + ": " + abiLastErrorCode());
}"##;

const RP_S4_LOAD: &str = r##"// The load is mass at one node: mass is fixed at particle creation, and a
// pinned particle ignores it, so pick the mass when the node is added.
private static final int    LOAD_NODE = NODES / 2;
private static final double LOAD_MASS = 20.0;

double mass = (i == LOAD_NODE) ? LOAD_MASS : LINK_MASS;
long p = softBodyAddParticle(world, rope, x, DECK_Y, 0, mass, pin ? 1 : 0);

// ... after the edges exist and the body has been stepped:
try (Arena arena = Arena.ofConfined()) {
    int n = softBodyReadParticles(world, rope, 0L, 0L, 0);   // probe: total only
    MemorySegment pos = arena.allocate(24L * n, 8);          // Vec3 = 3 x f64
    MemorySegment inv = arena.allocate(8L * n, 8);           // 0.0 = pinned
    if (softBodyReadParticles(world, rope, pos.address(), inv.address(), n) != n)
        throw new IllegalStateException("readParticles: " + abiLastErrorCode());

    double lowest = Double.POSITIVE_INFINITY;
    for (int k = 0; k < n; k++)
        lowest = Math.min(lowest, pos.get(ValueLayout.JAVA_DOUBLE, 24L * k + 8));
    double sag = DECK_Y - lowest;                            // both pins sit at DECK_Y

    int edges = softBodyReadStress(world, rope, 0L, 0);      // total edges, nothing written
    MemorySegment strain = arena.allocate(8L * edges, 8);    // one f64 per edge
    if (softBodyReadStress(world, rope, strain.address(), edges) != edges)
        throw new IllegalStateException("readStress: " + abiLastErrorCode());

    double peak = 0.0;
    for (int e = 0; e < edges; e++)
        peak = Math.max(peak, strain.get(ValueLayout.JAVA_DOUBLE, 8L * e));
    System.out.printf("sag %.3f m, peak strain %.5f%n", sag, peak);
}"##;

const RP_S5_SELF: &str = r##"// Every free particle becomes a sphere of this radius. Pairs closer than twice
// the radius separate, except a pair already joined by a distance constraint.
if (!softBodySetSelfCollision(world, rope, 0.2, 0.0))
    throw new IllegalStateException("selfCollision: " + abiLastErrorCode());

// Friction follows self-collision; mu ranges from 0 to 1.
if (!softBodySetSelfCollisionFriction(world, rope, 0.4))
    throw new IllegalStateException("selfCollisionFriction: " + abiLastErrorCode());

// Coiling is the case that needs it; a taut span does not, and one call clears it.
if (!softBodyClearSelfCollision(world, rope))
    throw new IllegalStateException("clearSelfCollision: " + abiLastErrorCode());"##;

const RP_S6_BRIDGE: &str = r##"// RopeBridge.java — two sagging cables, eight planks, and a read-back that
// drives the walkable deck.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class RopeBridge {
    private static final int    NODES = 17;           // 16 segments, 0.5 m apart
    private static final double SPAN = 8.0;
    private static final double DECK_Y = 3.0;
    private static final double SAG = 0.5;            // laid into the rest shape
    private static final double HALF_WIDTH = 1.0;     // the deck is 2 m wide
    private static final double LINK_MASS = 0.5;
    private static final double DECK_MASS = 2.0;      // deck weight carried per node
    private static final double STRETCH = 1.0e-5;     // segment compliance
    private static final double BENDING = 1.0e-4;     // softer than the segments
    private static final int    PLANKS = 8;
    private static final double PLANK_HALF_X = 0.4;   // 1.0 m between plank centres
    private static final double PLANK_HALF_Y = 0.05;

    public static void main(String[] args) {
        System.load(args[0]);                         // libmps.so / mps.dll / libmps.dylib
        long world = worldCreate(0, -9.81, 0);
        int cableA = buildRope(world, -HALF_WIDTH);
        int cableB = buildRope(world, +HALF_WIDTH);
        long[] planks = buildPlanks(world);

        try (Arena arena = Arena.ofConfined()) {
            int n = softBodyReadParticles(world, cableA, 0L, 0L, 0);
            MemorySegment posA = arena.allocate(24L * n, 8);
            MemorySegment posB = arena.allocate(24L * n, 8);

            for (int frame = 0; frame < 300; frame++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step " + frame + ": " + abiLastErrorCode());
                softBodyReadParticles(world, cableA, posA.address(), 0L, n);
                softBodyReadParticles(world, cableB, posB.address(), 0L, n);
                updatePlanks(world, planks, posA, posB);
            }
            report(world, cableA, posA, n, arena);
        } finally {
            worldDestroy(world);
        }
    }

    private static int buildRope(long world, double z) {
        long created = softBodyCreate(world, 0, -9.81, 0);
        if (created < 0) throw new IllegalStateException("softBodyCreate: " + abiLastErrorCode());
        int rope = (int) created;

        if (!softBodyConfigureSolver(world, rope, 1, 12, 0.0))
            throw new IllegalStateException("configureSolver: " + abiLastErrorCode());

        // Lay the sag into the particles first: every edge takes its rest length
        // from the spacing it is added in, so the rest shape is already a curve.
        for (int i = 0; i < NODES; i++) {
            double t = (double) i / (NODES - 1);
            double x = SPAN * t;
            double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);
            boolean pin = i == 0 || i == NODES - 1;
            double mass = pin ? LINK_MASS : DECK_MASS;
            long p = softBodyAddParticle(world, rope, x, y, z, mass, pin ? 1 : 0);
            if (p < 0) throw new IllegalStateException("addParticle: " + abiLastErrorCode());
        }

        for (int i = 0; i + 1 < NODES; i++)
            if (!softBodyAddDistanceConstraint(world, rope, i, i + 1, STRETCH))
                throw new IllegalStateException("segment " + i + ": " + abiLastErrorCode());

        for (int i = 0; i + 2 < NODES; i++) {
            if (!softBodyAddBending(world, rope, i, i + 2))
                throw new IllegalStateException("bend " + i + ": " + abiLastErrorCode());
            if (!softBodySetDistanceConstraintCompliance(world, rope, (NODES - 1) + i, BENDING))
                throw new IllegalStateException("bend compliance " + i + ": " + abiLastErrorCode());
        }
        return rope;
    }

    private static long[] buildPlanks(long world) {
        long[] planks = new long[PLANKS];
        for (int k = 0; k < PLANKS; k++) {
            int i = 1 + 2 * k;                        // one plank every two nodes
            double t = (double) i / (NODES - 1);
            double x = SPAN * t;
            double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);

            long builder = rigidBodyBuilderCreate(2);            // kinematic, position based
            if (builder == 0) throw new IllegalStateException("body builder: " + abiLastErrorCode());
            rigidBodyBuilderSetTranslation(builder, x, y, 0);
            long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
            if (body == 0) throw new IllegalStateException("insert body: " + abiLastErrorCode());

            long collider = colliderBuilderCreateObb(0, 0, 0,
                    PLANK_HALF_X, PLANK_HALF_Y, HALF_WIDTH + 0.1,
                    0, 0, 0, 1);
            if (collider == 0) throw new IllegalStateException("collider: " + abiLastErrorCode());
            worldInsertColliderWithParent(world, colliderBuilderBuild(collider), body);
            planks[k] = body;
        }
        return planks;
    }

    private static void updatePlanks(long world, long[] planks,
                                     MemorySegment posA, MemorySegment posB) {
        for (int k = 0; k < planks.length; k++) {
            int i = 1 + 2 * k;
            double x = 0.5 * (posA.get(ValueLayout.JAVA_DOUBLE, 24L * i)
                    + posB.get(ValueLayout.JAVA_DOUBLE, 24L * i));
            double y = 0.5 * (posA.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8)
                    + posB.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8));
            double z = 0.5 * (posA.get(ValueLayout.JAVA_DOUBLE, 24L * i + 16)
                    + posB.get(ValueLayout.JAVA_DOUBLE, 24L * i + 16));

            // The deck follows the slope of the cable it hangs from.
            double dx = posA.get(ValueLayout.JAVA_DOUBLE, 24L * (i + 1))
                    - posA.get(ValueLayout.JAVA_DOUBLE, 24L * (i - 1));
            double dy = posA.get(ValueLayout.JAVA_DOUBLE, 24L * (i + 1) + 8)
                    - posA.get(ValueLayout.JAVA_DOUBLE, 24L * (i - 1) + 8);
            double pitch = Math.atan2(dy, dx);
            double qz = Math.sin(0.5 * pitch);
            double qw = Math.cos(0.5 * pitch);
            if (!rigidBodySetPose(world, planks[k], x, y, z, 0, 0, qz, qw, 1))
                throw new IllegalStateException("plank " + k + ": " + abiLastErrorCode());
        }
    }

    private static void report(long world, int cable, MemorySegment pos, int n, Arena arena) {
        double lowest = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++)
            lowest = Math.min(lowest, pos.get(ValueLayout.JAVA_DOUBLE, 24L * i + 8));

        int edges = softBodyReadStress(world, cable, 0L, 0);
        MemorySegment strain = arena.allocate(8L * edges, 8);
        if (softBodyReadStress(world, cable, strain.address(), edges) != edges)
            throw new IllegalStateException("readStress: " + abiLastErrorCode());
        int peakEdge = -1;
        double peak = 0.0;
        for (int e = 0; e < edges; e++) {
            double s = strain.get(ValueLayout.JAVA_DOUBLE, 8L * e);
            if (s > peak) {
                peak = s;
                peakEdge = e;
            }
        }
        System.out.printf("sag %.3f m, peak strain %.5f on edge %d%n",
                DECK_Y - lowest, peak, peakEdge);
    }
}"##;

/// Rope tutorial — particles, pinned ends, distance constraints and bending,
/// a hanging load measured through sag and strain, and a plank bridge built
/// from the same pieces.
///
/// Prose lives in `i18n/locales/*.ftl` (`rp-*`); the Java snippets live in the
/// constants above so the site's i18n pipeline can never mangle a brace.
pub fn RopeTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-rope", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("rp-tag") } }
                    h1 { class: "page-title", { t!("rp-title") } }
                    p { class: "page-desc", { t!("rp-desc") } }
                }
                div { class: "page-index", "T·18" }
            }

            // ── Opening ─────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("rp-intro") } }
            }

            // ── 1. Particles, mass and pinning ──────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s1-title") } }
                p { class: "p-lead", { t!("rp-s1-p1") } }
                p { class: "p-muted", { t!("rp-s1-p2") } }
                p { class: "p-muted", { t!("rp-s1-p3") } }
                div { class: "code-block",
                    pre { code { { RP_S1_PARTICLES } } }
                }
                p { class: "p-muted", { t!("rp-s1-p4") } }
            }

            // ── 2. The solver and the step ──────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s2-title") } }
                p { class: "p-lead", { t!("rp-s2-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("rp-s2-th1") } }
                            th { { t!("rp-s2-th2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("rp-s2-r1c1") } }
                                td { { t!("rp-s2-r1c2") } }
                            }
                            tr {
                                td { { t!("rp-s2-r2c1") } }
                                td { { t!("rp-s2-r2c2") } }
                            }
                            tr {
                                td { { t!("rp-s2-r3c1") } }
                                td { { t!("rp-s2-r3c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("rp-s2-p2") } }
                div { class: "code-block",
                    pre { code { { RP_S2_SOLVER } } }
                }
                p { class: "p-muted", { t!("rp-s2-p3") } }
            }

            // ── 3. Edges and bending ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s3-title") } }
                p { class: "p-lead", { t!("rp-s3-p1") } }
                p { class: "p-muted", { t!("rp-s3-p2") } }
                div { class: "code-block",
                    pre { code { { RP_S3_EDGES } } }
                }
                p { class: "p-muted", { t!("rp-s3-p3") } }
                p { class: "p-muted", { t!("rp-s3-p4") } }
            }

            // ── 4. A load, and the sag and tension read-back ─────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s4-title") } }
                p { class: "p-lead", { t!("rp-s4-p1") } }
                p { class: "p-muted", { t!("rp-s4-p2") } }
                div { class: "code-block",
                    pre { code { { RP_S4_LOAD } } }
                }
                p { class: "p-muted", { t!("rp-s4-p3") } }
                p { class: "p-muted", { t!("rp-s4-p4") } }
            }

            // ── 5. Self-collision ───────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s5-title") } }
                p { class: "p-lead", { t!("rp-s5-p1") } }
                p { class: "p-muted", { t!("rp-s5-p2") } }
                div { class: "code-block",
                    pre { code { { RP_S5_SELF } } }
                }
                p { class: "p-muted", { t!("rp-s5-p3") } }
            }

            // ── 6. The complete scene: a plank bridge ───────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rp-s6-title") } }
                p { class: "p-lead", { t!("rp-s6-p1") } }
                p { class: "p-muted", { t!("rp-s6-p2") } }
                div { class: "code-block",
                    pre { code { { RP_S6_BRIDGE } } }
                }
                p { class: "p-muted", { t!("rp-s6-p3") } }
            }

        }
    }
}
