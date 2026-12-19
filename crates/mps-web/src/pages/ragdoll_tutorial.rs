use dioxus::prelude::*;
use dioxus_i18n::t;

// Code lives in module constants, never in an `rsx!` literal: a literal is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Interpolating the constant as an expression renders the text verbatim.

const RD_S2_C1: &str = r##"// Five chains, one gain. softArticulationCreate has no stiffness argument pair:
// the spring stiffness is fixed here, and the C damping argument is checked and
// then not forwarded, so the Java entry does not offer it at all.
static long chain(long world, double bx, double by, double bz,
                  double dx, double dy, double dz,
                  double ax, double ay, double az,
                  int links, double radius, double mass, double[] pose) {
    try (Arena arena = Arena.ofConfined()) {
        MemorySegment t = arena.allocate(8L * Math.max(1, pose.length), 8);
        for (int i = 0; i < pose.length; i++) t.set(ValueLayout.JAVA_DOUBLE, 8L * i, pose[i]);
        long id = softArticulationCreate(world, bx, by, bz, dx, dy, dz, ax, ay, az,
                links, radius, mass, pose.length == 0 ? 0 : t.address(), pose.length, 2500.0);
        if (id == -1) throw new IllegalStateException("articulation: " + abiLastErrorCode());
        return id;
    }
}

long torso = chain(world, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0,
                   3, 0.18, 8.0, new double[] { 0.0, 0.0 });   // hinges about +x
long armR  = chain(world, 0.18, 1.36, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                   3, 0.12, 3.0, new double[] { -0.30, -0.20 });
long armL  = chain(world, -0.18, 1.36, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                   3, 0.12, 3.0, new double[] { 0.30, 0.20 });
long legR  = chain(world, 0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                   3, 0.13, 3.0, new double[] { 0.10, -0.05 });
long legL  = chain(world, -0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                   3, 0.13, 3.0, new double[] { -0.10, 0.05 });"##;

const RD_S2_C2: &str = r##"// One revolute joint per limb root. Both frames are unrotated, so the anchor is
// a plain offset, and contacts are switched off because the roots start touching.
static long stitch(long world, long parent, long root,
                   double ax, double ay, double az,
                   double lx, double ly, double lz) {
    long jb = jointBuilderCreate(1 /* Revolute */, ax, ay, az, 0.0, 0.0);
    jointBuilderSetContactsEnabled(jb, 0);
    jointBuilderSetLocalAnchor1(jb, lx, ly, lz);
    jointBuilderSetLocalAnchor2(jb, 0.0, 0.0, 0.0);
    long joint = worldInsertMultibodyJoint(world, parent, root, jb, 1);
    if (joint == -1) throw new IllegalStateException("stitch: " + abiLastErrorCode());
    return joint;
}

long pelvis = softArticulationLinkHandle(world, torso, 0);   // link 0 is the base
long chest  = softArticulationLinkHandle(world, torso, 1);

// The arms hinge about +z (up and down the side), the legs about +x (fore and aft).
long[] stitchJoints = {
    stitch(world, chest,  softArticulationLinkHandle(world, armR, 0), 0.0, 0.0, 1.0,
           0.18,  0.00, 0.0),
    stitch(world, chest,  softArticulationLinkHandle(world, armL, 0), 0.0, 0.0, 1.0,
           -0.18,  0.00, 0.0),
    stitch(world, pelvis, softArticulationLinkHandle(world, legR, 0), 1.0, 0.0, 0.0,
           0.16, -0.18, 0.0),
    stitch(world, pelvis, softArticulationLinkHandle(world, legL, 0), 1.0, 0.0, 0.0,
           -0.16, -0.18, 0.0),
};

// Every articulation fixed its root. A stitched root must be dynamic before the
// first step, or the merged tree cannot move it.
for (long root : new long[] {
        softArticulationLinkHandle(world, armR, 0), softArticulationLinkHandle(world, armL, 0),
        softArticulationLinkHandle(world, legR, 0), softArticulationLinkHandle(world, legL, 0) })
    if (!rigidBodySetStatus(world, root, 0 /* Dynamic */, 1))
        throw new IllegalStateException("root: " + abiLastErrorCode());"##;

const RD_S3_C1: &str = r##"// The array handed to the create call is the initial pose: a three link chain
// has two joints, so it takes two targets, indexed by joint.
long armR = chain(world, 0.18, 1.36, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                  3, 0.12, 3.0, new double[] { -0.30, -0.20 });   // joint 0, joint 1

// The mirrored side mirrors the sign, not the hinge.
long armL = chain(world, -0.18, 1.36, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                  3, 0.12, 3.0, new double[] { 0.30, 0.20 });

// Retargeting reuses the stiffness stored at creation and wakes the whole chain.
if (!softArticulationSetJointTarget(world, armR, 1, -0.55))
    throw new IllegalStateException("retarget: " + abiLastErrorCode());"##;

const RD_S4_C1: &str = r##"long links = softArticulationLinkCount(world, torso);
if (links != 3) throw new IllegalStateException("links: " + links);

long pelvis = softArticulationLinkHandle(world, torso, 0);
long chest  = softArticulationLinkHandle(world, torso, 1);
if (pelvis == -1 || chest == -1)                     // C returns 0, Java reports -1
    throw new IllegalStateException("link: " + abiLastErrorCode());

// A box on the pelvis. Density zero keeps the mass the articulation already set.
long box = colliderBuilderCreate(1 /* Cuboid */, 0.20, 0.14, 0.14);
colliderBuilderSetDensity(box, 0.0);
worldInsertColliderWithParent(world, colliderBuilderBuild(box), pelvis);

// A bone along the spine: from this link centre to the next link centre.
long spine = colliderBuilderCreateCapsule(0.0, 0.0, 0.0, 0.0, 0.36, 0.0, 0.18);
colliderBuilderSetDensity(spine, 0.0);
worldInsertColliderWithParent(world, colliderBuilderBuild(spine), chest);

// The pose readout: a link handle is an ordinary rigid-body handle.
try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24, 8);         // Vec3 = 3 doubles
    rigidBodyGetTranslationOut(world, chest, p.address());
    System.out.printf("chest y %.3f%n", p.get(ValueLayout.JAVA_DOUBLE, 8));
}"##;

const RD_S5_C1: &str = r##"// 1. Cut every servo. A multibody joint is keyed by its child body and both
// handle families pack index and generation the same way, so the packed handle
// of link i addresses the joint that drives it.
for (long id : new long[] { torso, armR, armL, legR, legL }) {
    long count = softArticulationLinkCount(world, id);
    for (int i = 1; i < count; i++)                  // link 0 has no parent joint
        if (!worldMultibodyJointSetMaxForce(
                world, softArticulationLinkHandle(world, id, i), 3 /* AngX */, 0.0))
            throw new IllegalStateException("cut: " + abiLastErrorCode());
}

// 2. The stitch joints are ordinary multibody joints: their handles came back
// from the insert, so the same cap applies.
for (long joint : stitchJoints)
    if (!worldMultibodyJointSetMaxForce(world, joint, 3 /* AngX */, 0.0))
        throw new IllegalStateException("cut stitch: " + abiLastErrorCode());

// 3. Release the stand and shove the doll toward the flight.
if (!rigidBodySetStatus(world, pelvis, 0 /* Dynamic */, 1))
    throw new IllegalStateException("release: " + abiLastErrorCode());
rigidBodyApplyImpulse(world, chest, 0.0, 0.0, 30.0, 1);"##;

const RD_S6_C1: &str = r##"import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class Ragdoll {
    private static final int DYNAMIC = 0, FIXED = 1;     // BodyStatus_Dynamic, BodyStatus_Fixed
    private static final int CUBOID = 1;                 // ShapeType_Cuboid
    private static final int REVOLUTE = 1, ANGX = 3;     // joint type tag, spring axis
    private static final double SERVO = 2500.0;          // the one gain every joint shares

    private static long chain(long world, double bx, double by, double bz,
                              double dx, double dy, double dz,
                              double ax, double ay, double az,
                              int links, double radius, double mass, double[] pose) {
        try (Arena arena = Arena.ofConfined()) {
            MemorySegment t = arena.allocate(8L * Math.max(1, pose.length), 8);
            for (int i = 0; i < pose.length; i++) t.set(ValueLayout.JAVA_DOUBLE, 8L * i, pose[i]);
            long id = softArticulationCreate(world, bx, by, bz, dx, dy, dz, ax, ay, az,
                    links, radius, mass, pose.length == 0 ? 0 : t.address(), pose.length, SERVO);
            if (id == -1) throw new IllegalStateException("articulation: " + abiLastErrorCode());
            return id;
        }
    }

    private static long stitch(long world, long parent, long root,
                               double ax, double ay, double az,
                               double lx, double ly, double lz) {
        long jb = jointBuilderCreate(REVOLUTE, ax, ay, az, 0.0, 0.0);
        jointBuilderSetContactsEnabled(jb, 0);
        jointBuilderSetLocalAnchor1(jb, lx, ly, lz);
        jointBuilderSetLocalAnchor2(jb, 0.0, 0.0, 0.0);
        long joint = worldInsertMultibodyJoint(world, parent, root, jb, 1);
        if (joint == -1) throw new IllegalStateException("stitch: " + abiLastErrorCode());
        return joint;
    }

    private static void box(long world, long body, double hx, double hy, double hz) {
        long cb = colliderBuilderCreate(CUBOID, hx, hy, hz);
        colliderBuilderSetDensity(cb, 0.0);          // the link's mass stays where it is
        worldInsertColliderWithParent(world, colliderBuilderBuild(cb), body);
    }

    private static void bone(long world, long body, double bx, double by, double bz, double radius) {
        long cb = colliderBuilderCreateCapsule(0.0, 0.0, 0.0, bx, by, bz, radius);
        colliderBuilderSetDensity(cb, 0.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(cb), body);
    }

    public static void main(String[] args) {
        System.load(args[0]);
        long world = worldCreate(0.0, -9.81, 0.0);

        // The flight: a landing at y 0 and five slabs, each 30 cm lower.
        long lb = rigidBodyBuilderCreate(FIXED);
        rigidBodyBuilderSetTranslation(lb, 0.0, -0.15, 0.0);
        long landing = worldInsertRigidBody(world, rigidBodyBuilderBuild(lb));
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreate(CUBOID, 1.0, 0.15, 0.6)), landing);
        for (int i = 0; i < 5; i++) {
            long sb = rigidBodyBuilderCreate(FIXED);
            rigidBodyBuilderSetTranslation(sb, 0.0, -0.45 - 0.3 * i, 0.85 + 0.5 * i);
            long step = worldInsertRigidBody(world, rigidBodyBuilderBuild(sb));
            worldInsertColliderWithParent(world,
                    colliderBuilderBuild(colliderBuilderCreate(CUBOID, 1.0, 0.15, 0.25)), step);
        }

        // The doll: torso plus two arms and two legs, all pinned at their roots.
        long torso = chain(world, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0,
                3, 0.18, 8.0, new double[] { 0.0, 0.0 });
        long armR = chain(world, 0.18, 1.36, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                3, 0.12, 3.0, new double[] { -0.30, -0.20 });
        long armL = chain(world, -0.18, 1.36, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
                3, 0.12, 3.0, new double[] { 0.30, 0.20 });
        long legR = chain(world, 0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                3, 0.13, 3.0, new double[] { 0.10, -0.05 });
        long legL = chain(world, -0.16, 0.82, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                3, 0.13, 3.0, new double[] { -0.10, 0.05 });

        long pelvis = softArticulationLinkHandle(world, torso, 0);
        long chest = softArticulationLinkHandle(world, torso, 1);

        // Arms hinge about +z at the chest, legs about +x under the pelvis.
        long[] stitchJoints = {
            stitch(world, chest, softArticulationLinkHandle(world, armR, 0), 0.0, 0.0, 1.0,
                    0.18, 0.0, 0.0),
            stitch(world, chest, softArticulationLinkHandle(world, armL, 0), 0.0, 0.0, 1.0,
                    -0.18, 0.0, 0.0),
            stitch(world, pelvis, softArticulationLinkHandle(world, legR, 0), 1.0, 0.0, 0.0,
                    0.16, -0.18, 0.0),
            stitch(world, pelvis, softArticulationLinkHandle(world, legL, 0), 1.0, 0.0, 0.0,
                    -0.16, -0.18, 0.0),
        };
        long[] roots = {
            softArticulationLinkHandle(world, armR, 0), softArticulationLinkHandle(world, armL, 0),
            softArticulationLinkHandle(world, legR, 0), softArticulationLinkHandle(world, legL, 0),
        };
        for (long root : roots)
            if (!rigidBodySetStatus(world, root, DYNAMIC, 1))
                throw new IllegalStateException("root: " + abiLastErrorCode());

        // Shapes: a box on the pelvis, one bone per limb link, one bone up the spine.
        box(world, pelvis, 0.20, 0.14, 0.14);
        bone(world, chest, 0.0, 0.36, 0.0, 0.18);
        for (int i = 0; i < 3; i++) {
            bone(world, softArticulationLinkHandle(world, armR, i), 0.24, 0.0, 0.0, 0.12);
            bone(world, softArticulationLinkHandle(world, armL, i), -0.24, 0.0, 0.0, 0.12);
            bone(world, softArticulationLinkHandle(world, legR, i), 0.0, -0.26, 0.0, 0.13);
            bone(world, softArticulationLinkHandle(world, legL, i), 0.0, -0.26, 0.0, 0.13);
        }

        // Three seconds of standing pose so the servos settle.
        for (int s = 0; s < 180; s++) worldStep(world, 1.0 / 60.0);

        // Go limp: cap every servo at zero force on the angular axis it lives on.
        for (long id : new long[] { torso, armR, armL, legR, legL }) {
            long count = softArticulationLinkCount(world, id);
            for (int i = 1; i < count; i++)
                if (!worldMultibodyJointSetMaxForce(
                        world, softArticulationLinkHandle(world, id, i), ANGX, 0.0))
                    throw new IllegalStateException("cut: " + abiLastErrorCode());
        }
        for (long joint : stitchJoints)
            if (!worldMultibodyJointSetMaxForce(world, joint, ANGX, 0.0))
                throw new IllegalStateException("cut stitch: " + abiLastErrorCode());

        // Unpin the pelvis: the multibody root turns into a free joint on the next
        // step, so the whole tree can translate and rotate.
        if (!rigidBodySetStatus(world, pelvis, DYNAMIC, 1))
            throw new IllegalStateException("release: " + abiLastErrorCode());
        rigidBodyApplyImpulse(world, chest, 0.0, 0.0, 30.0, 1);

        // Ten seconds down the flight, the pelvis printed every two.
        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24, 8);             // Vec3 = 3 doubles
            for (int s = 1; s <= 600; s++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step: " + abiLastErrorCode());
                if (s % 120 != 0) continue;
                rigidBodyGetTranslationOut(world, pelvis, p.address());
                System.out.printf("t %4.1f s  pelvis x %6.2f  y %6.2f  z %6.2f%n", s / 60.0,
                        p.get(ValueLayout.JAVA_DOUBLE, 0),
                        p.get(ValueLayout.JAVA_DOUBLE, 8),
                        p.get(ValueLayout.JAVA_DOUBLE, 16));
            }
        }
        worldDestroy(world);
    }
}"##;

/// Ragdoll tutorial — one articulation call per chain, joints stitched into a
/// tree, a balance pose driven by targets, then limp joints and a released root.
///
/// The prose lives in `i18n/locales/*.ftl` (`rd-*`); the code lives in the
/// constants above so the i18n pipeline can never mangle a snippet. Every C name
/// is one the generated header declares and every Java name is one the published
/// `MPSNative` class declares.
pub fn RagdollTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-ragdoll", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("rd-tag") } }
                h1 { class: "page-title", { t!("rd-title") } }
                p { class: "page-desc", { t!("rd-desc") } }
            }
            div { class: "page-index", "T·13" }
        }

            // ── Intro ────────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("rd-intro") } }
            }

            // ── 1. What one call creates ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s1-title") } }
                p { class: "p-lead", { t!("rd-s1-p1") } }
                p { class: "p-muted", { t!("rd-s1-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("rd-s1-tab1-h1") } }
                            th { { t!("rd-s1-tab1-h2") } }
                            th { { t!("rd-s1-tab1-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("rd-s1-tab1-r1c1") } }
                                td { { t!("rd-s1-tab1-r1c2") } }
                                td { { t!("rd-s1-tab1-r1c3") } }
                            }
                            tr {
                                td { { t!("rd-s1-tab1-r2c1") } }
                                td { { t!("rd-s1-tab1-r2c2") } }
                                td { { t!("rd-s1-tab1-r2c3") } }
                            }
                            tr {
                                td { { t!("rd-s1-tab1-r3c1") } }
                                td { { t!("rd-s1-tab1-r3c2") } }
                                td { { t!("rd-s1-tab1-r3c3") } }
                            }
                            tr {
                                td { { t!("rd-s1-tab1-r4c1") } }
                                td { { t!("rd-s1-tab1-r4c2") } }
                                td { { t!("rd-s1-tab1-r4c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("rd-s1-p3") } }
                p { class: "p-muted", { t!("rd-s1-p4") } }
            }

            // ── 2. Five chains, one tree ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s2-title") } }
                p { class: "p-lead", { t!("rd-s2-p1") } }
                p { class: "p-muted", { t!("rd-s2-p2") } }
                div { class: "code-block",
                    pre { code { { RD_S2_C1 } } }
                }
                p { class: "p-muted", { t!("rd-s2-p3") } }
                div { class: "code-block",
                    pre { code { { RD_S2_C2 } } }
                }
                p { class: "p-muted", { t!("rd-s2-p4") } }
                p { class: "p-muted", { t!("rd-s2-p5") } }
            }

            // ── 3. The balance pose ─────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s3-title") } }
                p { class: "p-lead", { t!("rd-s3-p1") } }
                p { class: "p-muted", { t!("rd-s3-p2") } }
                div { class: "code-block",
                    pre { code { { RD_S3_C1 } } }
                }
                p { class: "p-muted", { t!("rd-s3-p3") } }
                p { class: "p-muted", { t!("rd-s3-p4") } }
                p { class: "p-muted", { t!("rd-s3-p5") } }
            }

            // ── 4. Reading back and dressing the links ──────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s4-title") } }
                p { class: "p-lead", { t!("rd-s4-p1") } }
                p { class: "p-muted", { t!("rd-s4-p2") } }
                div { class: "code-block",
                    pre { code { { RD_S4_C1 } } }
                }
                p { class: "p-muted", { t!("rd-s4-p3") } }
                p { class: "p-muted", { t!("rd-s4-p4") } }
                p { class: "p-muted", { t!("rd-s4-p5") } }
            }

            // ── 5. Letting go ───────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s5-title") } }
                p { class: "p-lead", { t!("rd-s5-p1") } }
                p { class: "p-muted", { t!("rd-s5-p2") } }
                div { class: "code-block",
                    pre { code { { RD_S5_C1 } } }
                }
                p { class: "p-muted", { t!("rd-s5-p3") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("rd-s5-tab2-h1") } }
                            th { { t!("rd-s5-tab2-h2") } }
                            th { { t!("rd-s5-tab2-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("rd-s5-tab2-r1c1") } }
                                td { { t!("rd-s5-tab2-r1c2") } }
                                td { { t!("rd-s5-tab2-r1c3") } }
                            }
                            tr {
                                td { { t!("rd-s5-tab2-r2c1") } }
                                td { { t!("rd-s5-tab2-r2c2") } }
                                td { { t!("rd-s5-tab2-r2c3") } }
                            }
                            tr {
                                td { { t!("rd-s5-tab2-r3c1") } }
                                td { { t!("rd-s5-tab2-r3c2") } }
                                td { { t!("rd-s5-tab2-r3c3") } }
                            }
                            tr {
                                td { { t!("rd-s5-tab2-r4c1") } }
                                td { { t!("rd-s5-tab2-r4c2") } }
                                td { { t!("rd-s5-tab2-r4c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("rd-s5-p4") } }
                p { class: "p-muted", { t!("rd-s5-p5") } }
            }

            // ── 6. The complete scene ───────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rd-s6-title") } }
                p { class: "p-lead", { t!("rd-s6-p1") } }
                p { class: "p-muted", { t!("rd-s6-p2") } }
                div { class: "code-block",
                    pre { code { { RD_S6_C1 } } }
                }
                p { class: "p-muted", { t!("rd-s6-p3") } }
                p { class: "p-muted", { t!("rd-s6-p4") } }
            }

        }
    }
}
