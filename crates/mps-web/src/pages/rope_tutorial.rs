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

const RP_S6_BRIDGE_FFM: &str = r##"// RopeBridgeFfm.java — the same bridge through C symbols: Linker, SymbolLookup
// and the hand-written Vec3/Quat/Obb layouts; abi_supports_ffm comes from the probe.
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class RopeBridgeFfm {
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

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            C_DOUBLE.withName("x"), C_DOUBLE.withName("y"), C_DOUBLE.withName("z"));
    private static final MemoryLayout QUAT = MemoryLayout.structLayout(
            C_DOUBLE.withName("i"), C_DOUBLE.withName("j"),
            C_DOUBLE.withName("k"), C_DOUBLE.withName("w"));
    private static final MemoryLayout OBB = MemoryLayout.structLayout(
            VEC3.withName("center"), VEC3.withName("half_extents"), QUAT.withName("rotation"));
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

    private static MemorySegment quat(Arena arena, double i, double j, double k, double w) {
        MemorySegment q = arena.allocate(QUAT);
        q.set(C_DOUBLE, 0L, i);
        q.set(C_DOUBLE, 8L, j);
        q.set(C_DOUBLE, 16L, k);
        q.set(C_DOUBLE, 24L, w);
        return q;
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
            MethodHandle setCompliance = fn(lib, "soft_body_set_distance_constraint_compliance",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_INT, C_DOUBLE));
            MethodHandle readParticles = fn(lib, "soft_body_read_particles",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle readStress = fn(lib, "soft_body_read_stress",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, JAVA_INT));

            MethodHandle builderCreate = fn(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle setTranslation = fn(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle builderBuild = fn(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertBody = fn(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle obbCreate = fn(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            MethodHandle colliderBuild = fn(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle insertCollider = fn(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle setPose = fn(lib, "rigid_body_set_pose",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_LONG, VEC3, QUAT, BOOL));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            try {
                MemorySegment free = arena.allocate(BOOL);
                free.set(JAVA_BYTE, 0L, (byte) 0);
                MemorySegment wake = arena.allocate(BOOL);
                wake.set(JAVA_BYTE, 0L, (byte) 1);

                int cableA = buildRope(arena, world, -HALF_WIDTH, free, lastCode,
                        bodyCreate, configure, addParticle, addDistance, addBending, setCompliance);
                int cableB = buildRope(arena, world, +HALF_WIDTH, free, lastCode,
                        bodyCreate, configure, addParticle, addDistance, addBending, setCompliance);
                long[] planks = buildPlanks(arena, world, lastCode, builderCreate, setTranslation,
                        builderBuild, insertBody, obbCreate, colliderBuild, insertCollider);

                int n = (int) readParticles.invokeExact(cableA,
                        MemorySegment.NULL, MemorySegment.NULL, 0);
                MemorySegment posA = arena.allocate(24L * n, 8);
                MemorySegment posB = arena.allocate(24L * n, 8);

                for (int frame = 0; frame < 300; frame++) {
                    worldStep.invokeExact(world, 1.0 / 60.0);
                    int code = (int) lastCode.invokeExact();
                    if (code != 0)
                        throw new IllegalStateException("step " + frame + ": " + code);
                    int a = (int) readParticles.invokeExact(world, cableA, posA, MemorySegment.NULL, n);
                    int b = (int) readParticles.invokeExact(world, cableB, posB, MemorySegment.NULL, n);
                    updatePlanks(arena, world, planks, posA, posB, setPose, wake, lastCode);
                }
                report(arena, world, cableA, posA, n, readStress, lastCode);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }

    private static int buildRope(Arena arena, MemorySegment world, double z,
                                 MemorySegment free, MethodHandle lastCode,
                                 MethodHandle bodyCreate, MethodHandle configure,
                                 MethodHandle addParticle, MethodHandle addDistance,
                                 MethodHandle addBending, MethodHandle setCompliance) throws Throwable {
        int rope = (int) bodyCreate.invokeExact(world, vec(arena, 0.0, -9.81, 0.0));
        if (rope < 0) throw new IllegalStateException("softBodyCreate: " + (int) lastCode.invokeExact());

        if (!ok((MemorySegment) configure.invokeExact(
                (SegmentAllocator) arena, world, rope, 1, 12, 0.0)))
            throw new IllegalStateException("configureSolver: " + (int) lastCode.invokeExact());

        MemorySegment pinned = arena.allocate(BOOL);
        pinned.set(JAVA_BYTE, 0L, (byte) 1);

        // Lay the sag into the particles first: every edge takes its rest length
        // from the spacing it is added in, so the rest shape is already a curve.
        for (int i = 0; i < NODES; i++) {
            double t = (double) i / (NODES - 1);
            double x = SPAN * t;
            double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);
            boolean pin = i == 0 || i == NODES - 1;
            double mass = pin ? LINK_MASS : DECK_MASS;
            int p = (int) addParticle.invokeExact(world, rope, x, y, z, mass, pin ? pinned : free);
            if (p < 0) throw new IllegalStateException("addParticle: " + (int) lastCode.invokeExact());
        }

        for (int i = 0; i + 1 < NODES; i++)
            if (!ok((MemorySegment) addDistance.invokeExact(
                    (SegmentAllocator) arena, world, rope, i, i + 1, STRETCH)))
                throw new IllegalStateException("segment " + i + ": " + (int) lastCode.invokeExact());

        for (int i = 0; i + 2 < NODES; i++) {
            if (!ok((MemorySegment) addBending.invokeExact(
                    (SegmentAllocator) arena, world, rope, i, i + 2)))
                throw new IllegalStateException("bend " + i + ": " + (int) lastCode.invokeExact());
            if (!ok((MemorySegment) setCompliance.invokeExact(
                    (SegmentAllocator) arena, world, rope, (NODES - 1) + i, BENDING)))
                throw new IllegalStateException("bend compliance " + i + ": " + (int) lastCode.invokeExact());
        }
        return rope;
    }

    private static long[] buildPlanks(Arena arena, MemorySegment world, MethodHandle lastCode,
                                      MethodHandle builderCreate, MethodHandle setTranslation,
                                      MethodHandle builderBuild, MethodHandle insertBody,
                                      MethodHandle obbCreate, MethodHandle colliderBuild,
                                      MethodHandle insertCollider) throws Throwable {
        long[] planks = new long[PLANKS];
        for (int k = 0; k < PLANKS; k++) {
            int i = 1 + 2 * k;                        // one plank every two nodes
            double t = (double) i / (NODES - 1);
            double x = SPAN * t;
            double y = DECK_Y - SAG * 4.0 * t * (1.0 - t);

            MemorySegment builder = (MemorySegment) builderCreate.invokeExact(2);  // kinematic
            setTranslation.invokeExact(builder, vec(arena, x, y, 0.0));
            long body = (long) insertBody.invokeExact(
                    world, (MemorySegment) builderBuild.invokeExact(builder));
            if (body == 0L) throw new IllegalStateException("insert body: " + (int) lastCode.invokeExact());

            MemorySegment obb = arena.allocate(OBB);
            obb.set(C_DOUBLE, 0L, 0.0);               // centre
            obb.set(C_DOUBLE, 8L, 0.0);
            obb.set(C_DOUBLE, 16L, 0.0);
            obb.set(C_DOUBLE, 24L, PLANK_HALF_X);     // half extents
            obb.set(C_DOUBLE, 32L, PLANK_HALF_Y);
            obb.set(C_DOUBLE, 40L, HALF_WIDTH + 0.1);
            obb.set(C_DOUBLE, 48L, 0.0);              // identity rotation
            obb.set(C_DOUBLE, 56L, 0.0);
            obb.set(C_DOUBLE, 64L, 0.0);
            obb.set(C_DOUBLE, 72L, 1.0);

            MemorySegment collider = (MemorySegment) colliderBuild.invokeExact(
                    (MemorySegment) obbCreate.invokeExact(obb));
            long colliderHandle = (long) insertCollider.invokeExact(world, collider, body);
            planks[k] = body;
        }
        return planks;
    }

    private static void updatePlanks(Arena arena, MemorySegment world, long[] planks,
                                     MemorySegment posA, MemorySegment posB,
                                     MethodHandle setPose, MemorySegment wake,
                                     MethodHandle lastCode) throws Throwable {
        for (int k = 0; k < planks.length; k++) {
            int i = 1 + 2 * k;
            double x = 0.5 * (posA.get(C_DOUBLE, 24L * i) + posB.get(C_DOUBLE, 24L * i));
            double y = 0.5 * (posA.get(C_DOUBLE, 24L * i + 8) + posB.get(C_DOUBLE, 24L * i + 8));
            double z = 0.5 * (posA.get(C_DOUBLE, 24L * i + 16) + posB.get(C_DOUBLE, 24L * i + 16));

            // The deck follows the slope of the cable it hangs from.
            double dx = posA.get(C_DOUBLE, 24L * (i + 1)) - posA.get(C_DOUBLE, 24L * (i - 1));
            double dy = posA.get(C_DOUBLE, 24L * (i + 1) + 8) - posA.get(C_DOUBLE, 24L * (i - 1) + 8);
            double pitch = Math.atan2(dy, dx);
            double qz = Math.sin(0.5 * pitch);
            double qw = Math.cos(0.5 * pitch);
            if (!ok((MemorySegment) setPose.invokeExact(
                    (SegmentAllocator) arena, world, planks[k],
                    vec(arena, x, y, z), quat(arena, 0.0, 0.0, qz, qw), wake)))
                throw new IllegalStateException("plank " + k + ": " + (int) lastCode.invokeExact());
        }
    }

    private static void report(Arena arena, MemorySegment world, int cable, MemorySegment pos,
                               int n, MethodHandle readStress, MethodHandle lastCode) throws Throwable {
        double lowest = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++)
            lowest = Math.min(lowest, pos.get(C_DOUBLE, 24L * i + 8));

        int edges = (int) readStress.invokeExact(world, cable, MemorySegment.NULL, 0);
        MemorySegment strain = arena.allocate(8L * edges, 8);
        if ((int) readStress.invokeExact(world, cable, strain, edges) != edges)
            throw new IllegalStateException("readStress: " + (int) lastCode.invokeExact());
        int peakEdge = -1;
        double peak = 0.0;
        for (int e = 0; e < edges; e++) {
            double s = strain.get(C_DOUBLE, 8L * e);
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
                // No C frame: the complete program is the Java JNI surface itself.
                div { class: "code-lang-group",
                    pre { "data-lang": "jni", code { { RP_S6_BRIDGE } } }
                    pre { "data-lang": "ffm", code { { RP_S6_BRIDGE_FFM } } }
                }
                p { class: "p-muted", { t!("rp-s6-p3") } }
            }

        }
    }
}
