use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants, never in an `rsx!` string
// literal: a literal inside `rsx!` is parsed as a format string, so a brace in
// Java would start an interpolation. Every symbol below is a published entry of
// the C header and of the JNI surface, and every phase number was chosen to be
// a whole second at 60 frames per second.

const TL_CLOCK: &str = r##"// Java -- the whole timeline is a function of the frame number.
static final int FPS = 60;                 // 1/60 s is a legal worldStep step
static final double DT = 1.0 / FPS;
static final int END = 81 * FPS;           // the last frame; the report runs after it

static final int CLEAR_END    = 9 * FPS;   // 0.0 .. 9.0 s: clear weather
static final int TYPHOON_END  = 33 * FPS;  // 9.0 .. 33.0 s: typhoon
static final int STORM_END    = 57 * FPS;  // 33.0 .. 57.0 s: tornado and hail
static final int ERUPTION_END = 75 * FPS;  // 57.0 .. 75.0 s: eruption
                                           // 75.0 .. 81.0 s: cleanup

enum Phase { CLEAR, TYPHOON, STORM, ERUPTION, CLEANUP, REPORT }

static Phase phaseAt(int frame) {
    if (frame < CLEAR_END)    return Phase.CLEAR;
    if (frame < TYPHOON_END)  return Phase.TYPHOON;
    if (frame < STORM_END)    return Phase.STORM;
    if (frame < ERUPTION_END) return Phase.ERUPTION;
    if (frame < END)          return Phase.CLEANUP;
    return Phase.REPORT;
}"##;

const TL_SOURCES: &str = r##"// Java -- source ids: dense u32 ids start at 0, so -1 means "not registered".
static int typhoon = -1, tornado = -1, hail = -1, volcano = -1;
static MemorySegment outId;                                  // one u32, reused by every add

static long phaseWind, phaseHail, phaseBombs, phaseMelted;   // this phase only

// Add at the phase start. Each registration returns 0 for ERR_OK and writes
// the stable id to outId.
static void enter(Phase phase) {
    phaseWind = phaseHail = phaseBombs = phaseMelted = 0;
    switch (phase) {
        case TYPHOON:
            if (disasterAddTyphoon(world, 30_000, 0, 0,
                    45.0, 30_000.0,        // max_wind (m/s), radius_max_wind (m)
                    -8.0, 0, -3.0,         // the eye drifts west-southwest (m/s)
                    1.0, 0, 0, 0,          // spin, then the three model defaults
                    outId.address()) != 0)
                throw new IllegalStateException("typhoon: " + abiLastErrorCode());
            typhoon = outId.get(ValueLayout.JAVA_INT, 0);
            if (!fractureMeshBodyTrigger(world, huts[0]))
                throw new IllegalStateException("hut 0: " + abiLastErrorCode());
            break;

        case STORM:
            if (disasterAddTornado(world, -30, 0, 0,
                    80.0, 12.0, 600.0,     // max_wind, core_radius, top_height
                    3.0, 0, 0,             // it crosses the block at 3 m/s east
                    1.0, 0.35,             // spin, updraft fraction
                    outId.address()) != 0)
                throw new IllegalStateException("tornado: " + abiLastErrorCode());
            tornado = outId.get(ValueLayout.JAVA_INT, 0);
            if (disasterAddHail(world, 0, 0, 0,
                    200.0, 400.0, 0.01,    // radius (m), intensity, hail_radius (m)
                    outId.address()) != 0)
                throw new IllegalStateException("hail: " + abiLastErrorCode());
            hail = outId.get(ValueLayout.JAVA_INT, 0);
            if (!fractureMeshBodyTrigger(world, huts[1]))
                throw new IllegalStateException("hut 1: " + abiLastErrorCode());
            break;

        case ERUPTION:
            if (volcanoAdd(world, 0, 0, 0,
                    500.0, 5_000.0, 60.0,  // plume radius, height, updraft (m/s)
                    0.0,                   // 0 selects the basaltic 1473.15 K
                    3.0,                   // ejecta rate: bombs per second
                    outId.address()) != 0)
                throw new IllegalStateException("volcano: " + abiLastErrorCode());
            volcano = outId.get(ValueLayout.JAVA_INT, 0);
            if (!fractureMeshBodyTrigger(world, huts[2]))
                throw new IllegalStateException("hut 2: " + abiLastErrorCode());
            break;

        default:
            break;                         // CLEAR, CLEANUP and REPORT add nothing
    }
}

// Remove at the phase end, print the phase total, and clear the id so a second
// remove can never see a live id twice.
static void leave(Phase phase) {
    System.out.printf("phase %-8s wind=%d hail=%d bombs=%d melted=%d fractured=%d/%d grains=%d%n",
            phase, phaseWind, phaseHail, phaseBombs, phaseMelted,
            fracturedCount(), huts.length, grainCount());
    switch (phase) {
        case TYPHOON:
            typhoon = removeDisaster(typhoon);
            break;
        case STORM:
            tornado = removeDisaster(tornado);
            hail    = removeDisaster(hail);
            break;
        case ERUPTION:
            if (volcanoRemove(world, volcano) != 0)
                throw new IllegalStateException("volcano remove: " + abiLastErrorCode());
            volcano = -1;
            break;
        default:
            break;                         // nothing was registered
    }
}

static int removeDisaster(int id) {
    if (id < 0) return -1;                 // not registered in this phase
    if (disasterRemove(world, id) != 0)    // 0 = ERR_OK, 3 = stale id
        throw new IllegalStateException("disaster remove: " + abiLastErrorCode());
    return -1;
}"##;

const TL_WRECK: &str = r##"// Java -- the set: ground, pile, witness, three fracture huts.
static void buildScene(Arena arena) {
    long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
    worldInsertColliderWithParent(world,
            colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 100, 0.5, 100, 0, 0, 0, 1)),
            ground);

    // One DEM pile for every piece: gravity (0, -9.81, 0), 0.25 m grains.
    long pileRaw = softGranularCreate(world, 0, -9.81, 0, 0.25, 2.0e5, 40.0, 0.6, 0.2);
    if (pileRaw < 0) throw new IllegalStateException("pile: " + abiLastErrorCode());
    pile = (int) pileRaw;

    // The witness: a 1 m stone sphere 8 m from the vent, inside the plume.
    long wb = rigidBodyBuilderCreate(0);                   // 0 = BodyStatus_Dynamic
    rigidBodyBuilderSetTranslation(wb, 0, 1, 8);
    witness = worldInsertRigidBody(world, rigidBodyBuilderBuild(wb));
    long sphere = colliderBuilderCreateSphere(0, 0, 0, 1.0);
    colliderBuilderSetDensity(sphere, 2700.0);             // kg/m3
    worldInsertColliderWithParent(world, colliderBuilderBuild(sphere), witness);

    // FractureMaterial is five f64 slots, in this order.
    MemorySegment material = arena.allocate(40);
    material.set(ValueLayout.JAVA_DOUBLE, 0, 30e9);        // youngs_modulus (Pa)
    material.set(ValueLayout.JAVA_DOUBLE, 8, 0.2);         // poisson_ratio
    material.set(ValueLayout.JAVA_DOUBLE, 16, 1.0e6);      // fracture_toughness
    material.set(ValueLayout.JAVA_DOUBLE, 24, 100.0);      // surface_energy
    material.set(ValueLayout.JAVA_DOUBLE, 32, 2700.0);     // density (kg/m3)

    // Eight seeds on a 2 x 2 x 2 lattice inside the local box.
    MemorySegment seeds = arena.allocate(8 * 24L);
    int s = 0;
    for (int ix = 0; ix < 2; ix++)
        for (int iy = 0; iy < 2; iy++)
            for (int iz = 0; iz < 2; iz++) {
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L,      -0.25 + ix * 0.5);
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 8,  -0.3 + iy * 0.6);
                seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 16, -0.25 + iz * 0.5);
                s++;
            }

    for (int i = 0; i < huts.length; i++) {
        long raw = fractureMeshBodyCreateWithVoronoi(world,
                1 /* ShapeType_Cuboid */, 0.5, 0.6, 0.5, 0,    // half extents; d unused
                -3.0 + i * 3.0, 0.6, 0,                        // centre: base at y = 0
                -0.5, -0.6, -0.5, 0.5, 0.6, 0.5,               // fracture box, local space
                seeds.address(), 8, material.address(),
                0 /* connect_fragments */, 0.05 /* edge_shrink */);
        if (raw == 0xFFFF_FFFFL)                               // u32::MAX: rejected
            throw new IllegalStateException("hut " + i + ": " + abiLastErrorCode());
        huts[i] = (int) raw;

        // Every piece is below 1 m of largest half-extent, so it becomes a grain
        // in the pile instead of an independent rigid fragment body.
        if (!fractureMeshBodyLinkGranularDebris(world, huts[i], pile, 1.0, 50.0, 0.25))
            throw new IllegalStateException("debris link: " + abiLastErrorCode());
    }
}

// The report's two wreckage reads: the fracture flag is asked by mesh id, and
// the pile answers with a u32 particle count (0xFFFFFFFF for an unknown id).
static int fracturedCount() {
    int n = 0;
    for (int mesh : huts) {
        boolean broken = fractureMeshBodyIsFractured(world, mesh);
        if (abiLastErrorCode() != 0)              // false also answers for a stale id
            throw new IllegalStateException("mesh " + mesh + ": " + abiLastErrorCode());
        if (broken) n++;
    }
    return n;
}

static long grainCount() {
    return softGranularParticleCount(world, pile);
}"##;

const TL_STEP: &str = r##"// Java -- one frame: both families are ticked, then the world steps.
static void step() {
    if (disasterAdvance(world, DT) != 0)
        throw new IllegalStateException("advance: " + abiLastErrorCode());
    if (disasterApplyForces(world, 1.225, 1.0, 4.0, DT, 1,
            outBodies.address(), outImpacts.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());

    if (volcanoAdvance(world, DT) != 0)
        throw new IllegalStateException("volcano advance: " + abiLastErrorCode());
    if (volcanoApply(world, DT,
            1_200.0,                        // melt point (K)
            0.2,                            // melt rate at twice the superheat, per second
            0.8,                            // heat exchange rate (1/s)
            1,                              // wake up
            bombCount.address(), meltedOut.address(), 8, meltedOutCount.address()) != 0)
        throw new IllegalStateException("volcano apply: " + abiLastErrorCode());

    worldStep(world, DT);
    if (abiLastErrorCode() != 0)
        throw new IllegalStateException("step: " + abiLastErrorCode());

    // Read the counters after the step: state and counts describe the same frame.
    long wind  = Integer.toUnsignedLong(outBodies.get(ValueLayout.JAVA_INT, 0));
    long hail  = Integer.toUnsignedLong(outImpacts.get(ValueLayout.JAVA_INT, 0));
    long bombs = Integer.toUnsignedLong(bombCount.get(ValueLayout.JAVA_INT, 0));
    long melt  = Integer.toUnsignedLong(meltedOutCount.get(ValueLayout.JAVA_INT, 0));
    phaseWind  += wind;   allWind  += wind;
    phaseHail  += hail;   allHail  += hail;
    phaseBombs += bombs;  allBombs += bombs;
    phaseMelted += melt;  allMelted += melt;
}"##;

const TL_REPORT: &str = r##"// Java -- the report is read-only: it never registers, removes or steps.
static void report(Arena arena) {
    int fractured = fracturedCount();
    long grains = grainCount();

    MemorySegment pose = arena.allocate(24);   // Vec3 = 3 x f64
    MemorySegment vel  = arena.allocate(24);
    MemorySegment temp = arena.allocate(8);    // f64, kelvin

    rigidBodyGetTranslationOut(world, witness, pose.address());
    rigidBodyGetLinvelOut(world, witness, vel.address());
    double mass = rigidBodyGetMass(world, witness);

    // Read the status last: a live handle clears the error slot, a dead one
    // reports Fixed (1) and leaves ERR_NOT_FOUND (3) behind.
    int status = rigidBodyGetStatus(world, witness);   // 0 = BodyStatus_Dynamic
    int why = abiLastErrorCode();

    // The thermal state outlives the source: volcanoRemove keeps it, so this
    // still answers ERR_OK after the eruption phase ended.
    int thermal = volcanoBodyTemperature(world, witness, temp.address());

    System.out.printf("fractured %d/%d, grains %d, wind %d, hail %d, bombs %d, melted %d%n",
            fractured, huts.length, grains, allWind, allHail, allBombs, allMelted);
    System.out.printf("witness (%.2f, %.2f, %.2f) m, speed %.2f m/s, mass %.1f kg, status %d, err %d%n",
            pose.get(ValueLayout.JAVA_DOUBLE, 0),
            pose.get(ValueLayout.JAVA_DOUBLE, 8),
            pose.get(ValueLayout.JAVA_DOUBLE, 16),
            Math.hypot(Math.hypot(
                    vel.get(ValueLayout.JAVA_DOUBLE, 0),
                    vel.get(ValueLayout.JAVA_DOUBLE, 8)),
                    vel.get(ValueLayout.JAVA_DOUBLE, 16)),
            mass, status, why);
    if (thermal == 0)
        System.out.printf("witness temperature %.1f K%n",
                temp.get(ValueLayout.JAVA_DOUBLE, 0));
}"##;

const TL_ALL: &str = r##"// One program for the whole timeline: set, state machine, two modules per
// frame, cleanup and a read-only report.
package org.polaris2023.tutorial;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class Timeline {
    static final int FPS = 60;
    static final double DT = 1.0 / FPS;
    static final int END = 81 * FPS;

    static final int CLEAR_END    = 9 * FPS;
    static final int TYPHOON_END  = 33 * FPS;
    static final int STORM_END    = 57 * FPS;
    static final int ERUPTION_END = 75 * FPS;

    enum Phase { CLEAR, TYPHOON, STORM, ERUPTION, CLEANUP, REPORT }

    static long world;
    static int pile;
    static long witness;
    static final int[] huts = new int[3];

    static int typhoon = -1, tornado = -1, hail = -1, volcano = -1;

    static MemorySegment outId, outBodies, outImpacts, bombCount, meltedOut, meltedOutCount;
    static long phaseWind, phaseHail, phaseBombs, phaseMelted;
    static long allWind, allHail, allBombs, allMelted;

    public static void main(String[] args) {
        System.load(args[0]);                       // libmps.so / mps.dll / libmps.dylib
        world = worldCreate(0, -9.81, 0);
        if (world == 0)
            throw new IllegalStateException("worldCreate: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            outId          = arena.allocate(4);
            outBodies      = arena.allocate(4);
            outImpacts     = arena.allocate(4);
            bombCount      = arena.allocate(4);
            meltedOut      = arena.allocate(8 * 8L);   // up to 8 raw handles
            meltedOutCount = arena.allocate(4);

            buildScene(arena);

            Phase phase = Phase.CLEAR;
            enter(phase);
            for (int frame = 0; frame < END; frame++) {
                Phase next = phaseAt(frame);
                if (next != phase) {
                    leave(phase);                   // remove at the old phase's end
                    enter(next);                    // add at the new phase's start
                    phase = next;
                }
                step();
            }
            leave(phase);                           // the cleanup phase ends at END

            report(arena);
        } finally {
            for (int mesh : huts)
                fractureMeshBodyRemove(world, mesh);   // a no-op after a break
            worldDestroy(world);
        }
    }

    static Phase phaseAt(int frame) {
        if (frame < CLEAR_END)    return Phase.CLEAR;
        if (frame < TYPHOON_END)  return Phase.TYPHOON;
        if (frame < STORM_END)    return Phase.STORM;
        if (frame < ERUPTION_END) return Phase.ERUPTION;
        if (frame < END)          return Phase.CLEANUP;
        return Phase.REPORT;
    }

    static void buildScene(Arena arena) {
        long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 100, 0.5, 100, 0, 0, 0, 1)),
                ground);

        long pileRaw = softGranularCreate(world, 0, -9.81, 0, 0.25, 2.0e5, 40.0, 0.6, 0.2);
        if (pileRaw < 0) throw new IllegalStateException("pile: " + abiLastErrorCode());
        pile = (int) pileRaw;

        long wb = rigidBodyBuilderCreate(0);
        rigidBodyBuilderSetTranslation(wb, 0, 1, 8);
        witness = worldInsertRigidBody(world, rigidBodyBuilderBuild(wb));
        long sphere = colliderBuilderCreateSphere(0, 0, 0, 1.0);
        colliderBuilderSetDensity(sphere, 2700.0);
        worldInsertColliderWithParent(world, colliderBuilderBuild(sphere), witness);

        MemorySegment material = arena.allocate(40);
        material.set(ValueLayout.JAVA_DOUBLE, 0, 30e9);    // youngs_modulus (Pa)
        material.set(ValueLayout.JAVA_DOUBLE, 8, 0.2);     // poisson_ratio
        material.set(ValueLayout.JAVA_DOUBLE, 16, 1.0e6);  // fracture_toughness
        material.set(ValueLayout.JAVA_DOUBLE, 24, 100.0);  // surface_energy
        material.set(ValueLayout.JAVA_DOUBLE, 32, 2700.0); // density (kg/m3)

        MemorySegment seeds = arena.allocate(8 * 24L);
        int s = 0;
        for (int ix = 0; ix < 2; ix++)
            for (int iy = 0; iy < 2; iy++)
                for (int iz = 0; iz < 2; iz++) {
                    seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L,      -0.25 + ix * 0.5);
                    seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 8,  -0.3 + iy * 0.6);
                    seeds.set(ValueLayout.JAVA_DOUBLE, s * 24L + 16, -0.25 + iz * 0.5);
                    s++;
                }

        for (int i = 0; i < huts.length; i++) {
            long raw = fractureMeshBodyCreateWithVoronoi(world,
                    1 /* ShapeType_Cuboid */, 0.5, 0.6, 0.5, 0,
                    -3.0 + i * 3.0, 0.6, 0,
                    -0.5, -0.6, -0.5, 0.5, 0.6, 0.5,
                    seeds.address(), 8, material.address(),
                    0 /* connect_fragments */, 0.05 /* edge_shrink */);
            if (raw == 0xFFFF_FFFFL)
                throw new IllegalStateException("hut " + i + ": " + abiLastErrorCode());
            huts[i] = (int) raw;

            if (!fractureMeshBodyLinkGranularDebris(world, huts[i], pile, 1.0, 50.0, 0.25))
                throw new IllegalStateException("debris link: " + abiLastErrorCode());
        }
    }

    static void enter(Phase phase) {
        phaseWind = phaseHail = phaseBombs = phaseMelted = 0;
        switch (phase) {
            case TYPHOON:
                if (disasterAddTyphoon(world, 30_000, 0, 0, 45.0, 30_000.0,
                        -8.0, 0, -3.0, 1.0, 0, 0, 0, outId.address()) != 0)
                    throw new IllegalStateException("typhoon: " + abiLastErrorCode());
                typhoon = outId.get(ValueLayout.JAVA_INT, 0);
                if (!fractureMeshBodyTrigger(world, huts[0]))
                    throw new IllegalStateException("hut 0: " + abiLastErrorCode());
                break;

            case STORM:
                if (disasterAddTornado(world, -30, 0, 0, 80.0, 12.0, 600.0,
                        3.0, 0, 0, 1.0, 0.35, outId.address()) != 0)
                    throw new IllegalStateException("tornado: " + abiLastErrorCode());
                tornado = outId.get(ValueLayout.JAVA_INT, 0);
                if (disasterAddHail(world, 0, 0, 0, 200.0, 400.0, 0.01,
                        outId.address()) != 0)
                    throw new IllegalStateException("hail: " + abiLastErrorCode());
                hail = outId.get(ValueLayout.JAVA_INT, 0);
                if (!fractureMeshBodyTrigger(world, huts[1]))
                    throw new IllegalStateException("hut 1: " + abiLastErrorCode());
                break;

            case ERUPTION:
                if (volcanoAdd(world, 0, 0, 0, 500.0, 5_000.0, 60.0, 0.0, 3.0,
                        outId.address()) != 0)
                    throw new IllegalStateException("volcano: " + abiLastErrorCode());
                volcano = outId.get(ValueLayout.JAVA_INT, 0);
                if (!fractureMeshBodyTrigger(world, huts[2]))
                    throw new IllegalStateException("hut 2: " + abiLastErrorCode());
                break;

            default:
                break;
        }
    }

    static void leave(Phase phase) {
        System.out.printf("phase %-8s wind=%d hail=%d bombs=%d melted=%d fractured=%d/%d grains=%d%n",
                phase, phaseWind, phaseHail, phaseBombs, phaseMelted,
                fracturedCount(), huts.length, grainCount());
        switch (phase) {
            case TYPHOON:
                typhoon = removeDisaster(typhoon);
                break;
            case STORM:
                tornado = removeDisaster(tornado);
                hail    = removeDisaster(hail);
                break;
            case ERUPTION:
                if (volcanoRemove(world, volcano) != 0)
                    throw new IllegalStateException("volcano remove: " + abiLastErrorCode());
                volcano = -1;
                break;
            default:
                break;
        }
    }

    static int removeDisaster(int id) {
        if (id < 0) return -1;
        if (disasterRemove(world, id) != 0)
            throw new IllegalStateException("disaster remove: " + abiLastErrorCode());
        return -1;
    }

    static void step() {
        if (disasterAdvance(world, DT) != 0)
            throw new IllegalStateException("advance: " + abiLastErrorCode());
        if (disasterApplyForces(world, 1.225, 1.0, 4.0, DT, 1,
                outBodies.address(), outImpacts.address()) != 0)
            throw new IllegalStateException("apply: " + abiLastErrorCode());

        if (volcanoAdvance(world, DT) != 0)
            throw new IllegalStateException("volcano advance: " + abiLastErrorCode());
        if (volcanoApply(world, DT, 1_200.0, 0.2, 0.8, 1,
                bombCount.address(), meltedOut.address(), 8, meltedOutCount.address()) != 0)
            throw new IllegalStateException("volcano apply: " + abiLastErrorCode());

        worldStep(world, DT);
        if (abiLastErrorCode() != 0)
            throw new IllegalStateException("step: " + abiLastErrorCode());

        long wind  = Integer.toUnsignedLong(outBodies.get(ValueLayout.JAVA_INT, 0));
        long hail  = Integer.toUnsignedLong(outImpacts.get(ValueLayout.JAVA_INT, 0));
        long bombs = Integer.toUnsignedLong(bombCount.get(ValueLayout.JAVA_INT, 0));
        long melt  = Integer.toUnsignedLong(meltedOutCount.get(ValueLayout.JAVA_INT, 0));
        phaseWind  += wind;   allWind  += wind;
        phaseHail  += hail;   allHail  += hail;
        phaseBombs += bombs;  allBombs += bombs;
        phaseMelted += melt;  allMelted += melt;
    }

    static int fracturedCount() {
        int n = 0;
        for (int mesh : huts) {
            boolean broken = fractureMeshBodyIsFractured(world, mesh);
            if (abiLastErrorCode() != 0)
                throw new IllegalStateException("mesh " + mesh + ": " + abiLastErrorCode());
            if (broken) n++;
        }
        return n;
    }

    static long grainCount() {
        return softGranularParticleCount(world, pile);
    }

    static void report(Arena arena) {
        int fractured = fracturedCount();
        long grains = grainCount();

        MemorySegment pose = arena.allocate(24);
        MemorySegment vel  = arena.allocate(24);
        MemorySegment temp = arena.allocate(8);

        rigidBodyGetTranslationOut(world, witness, pose.address());
        rigidBodyGetLinvelOut(world, witness, vel.address());
        double mass = rigidBodyGetMass(world, witness);
        int status = rigidBodyGetStatus(world, witness);
        int why = abiLastErrorCode();
        int thermal = volcanoBodyTemperature(world, witness, temp.address());

        System.out.printf("fractured %d/%d, grains %d, wind %d, hail %d, bombs %d, melted %d%n",
                fractured, huts.length, grains, allWind, allHail, allBombs, allMelted);
        System.out.printf("witness (%.2f, %.2f, %.2f) m, speed %.2f m/s, mass %.1f kg, status %d, err %d%n",
                pose.get(ValueLayout.JAVA_DOUBLE, 0),
                pose.get(ValueLayout.JAVA_DOUBLE, 8),
                pose.get(ValueLayout.JAVA_DOUBLE, 16),
                Math.hypot(Math.hypot(
                        vel.get(ValueLayout.JAVA_DOUBLE, 0),
                        vel.get(ValueLayout.JAVA_DOUBLE, 8)),
                        vel.get(ValueLayout.JAVA_DOUBLE, 16)),
                mass, status, why);
        if (thermal == 0)
            System.out.printf("witness temperature %.1f K%n",
                    temp.get(ValueLayout.JAVA_DOUBLE, 0));
    }
}"##;

// Java 22 FFM: the same timeline, every rigid-body entry by its C symbol.
const TL_ALL_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** The complete timeline with no binding layer: one world, five phases. */
public final class TimelineFfm {
    static final int FPS = 60;
    static final double DT = 1.0 / FPS;
    static final int END = 81 * FPS;
    static final int CLEAR_END    = 9 * FPS;
    static final int TYPHOON_END  = 33 * FPS;
    static final int STORM_END    = 57 * FPS;
    static final int ERUPTION_END = 75 * FPS;

    enum Phase { CLEAR, TYPHOON, STORM, ERUPTION, CLEANUP, REPORT }

    static final Linker LINKER = Linker.nativeLinker();
    static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));
    static final MemoryLayout QUAT = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("i"), JAVA_DOUBLE.withName("j"),
            JAVA_DOUBLE.withName("k"), JAVA_DOUBLE.withName("w"));
    static final MemoryLayout OBB = MemoryLayout.structLayout(
            VEC3.withName("center"), VEC3.withName("half_extents"), QUAT.withName("rotation"));
    static final MemoryLayout SPHERE = MemoryLayout.structLayout(
            VEC3.withName("center"), JAVA_DOUBLE.withName("radius"));
    static final MemoryLayout SHAPE = MemoryLayout.structLayout(
            JAVA_INT.withName("shape_type"), MemoryLayout.paddingLayout(4),
            JAVA_DOUBLE.withName("a"), JAVA_DOUBLE.withName("b"),
            JAVA_DOUBLE.withName("c"), JAVA_DOUBLE.withName("d"));
    static final MemoryLayout MATERIAL = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("youngs_modulus"), JAVA_DOUBLE.withName("poisson_ratio"),
            JAVA_DOUBLE.withName("fracture_toughness"), JAVA_DOUBLE.withName("surface_energy"),
            JAVA_DOUBLE.withName("density"));

    static final class Api {
        MethodHandle create, destroy, step, insertBody, insertChild, bodyBuilder, bodyBuild,
                bodyAt, obbBuilder, sphereBuilder, colliderBuild, colliderDensity, granularCreate,
                granularCount, voronoi, linkDebris, trigger, removeMesh, isFractured,
                addTyphoon, addTornado, addHail, advance, applyForces, removeDisaster,
                volcanoAdd, volcanoAdvance, volcanoApply, volcanoRemove, temperature,
                translation, linvel, mass, status, lastError;
    }

    static Api api;
    static MemorySegment world;
    static int pile;
    static long witness;
    static final int[] huts = new int[3];
    static int typhoon = -1, tornado = -1, hail = -1, volcano = -1;
    static MemorySegment outId, outBodies, outImpacts, bombCount, meltedOut, meltedOutCount;
    static long phaseWind, phaseHail, phaseBombs, phaseMelted;
    static long allWind, allHail, allBombs, allMelted;

    static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(JAVA_DOUBLE, 0, x);
        v.set(JAVA_DOUBLE, 8, y);
        v.set(JAVA_DOUBLE, 16, z);
        return v;
    }

    static void buildScene(Arena arena) throws Throwable {
        long ground = (long) api.insertBody.invokeExact(world,
                (MemorySegment) api.bodyBuild.invokeExact(
                        (MemorySegment) api.bodyBuilder.invokeExact(1)));

        MemorySegment groundObb = arena.allocate(OBB);
        groundObb.set(JAVA_DOUBLE, 0, 0.0);
        groundObb.set(JAVA_DOUBLE, 8, -0.5);
        groundObb.set(JAVA_DOUBLE, 16, 0.0);
        groundObb.set(JAVA_DOUBLE, 24, 100.0);
        groundObb.set(JAVA_DOUBLE, 32, 0.5);
        groundObb.set(JAVA_DOUBLE, 40, 100.0);
        groundObb.set(JAVA_DOUBLE, 48, 0.0);
        groundObb.set(JAVA_DOUBLE, 56, 0.0);
        groundObb.set(JAVA_DOUBLE, 64, 0.0);
        groundObb.set(JAVA_DOUBLE, 72, 1.0);
        api.insertChild.invokeExact(world,
                (MemorySegment) api.colliderBuild.invokeExact(
                        (MemorySegment) api.obbBuilder.invokeExact(groundObb)), ground);

        // One DEM pile for every piece: gravity (0, -9.81, 0), 0.25 m grains.
        int pileRaw = (int) api.granularCreate.invokeExact(world, vec(arena, 0.0, -9.81, 0.0),
                0.25, 2.0e5, 40.0, 0.6, 0.2);
        if (pileRaw == -1) throw new IllegalStateException("pile");
        pile = pileRaw;

        // The witness: a 1 m stone sphere 8 m from the vent, inside the plume.
        MemorySegment wb = (MemorySegment) api.bodyBuilder.invokeExact(0);   // dynamic
        api.bodyAt.invokeExact(wb, vec(arena, 0.0, 1.0, 8.0));
        witness = (long) api.insertBody.invokeExact(world,
                (MemorySegment) api.bodyBuild.invokeExact(wb));
        MemorySegment sphere = arena.allocate(SPHERE);
        sphere.set(JAVA_DOUBLE, 0, 0.0);
        sphere.set(JAVA_DOUBLE, 8, 0.0);
        sphere.set(JAVA_DOUBLE, 16, 0.0);
        sphere.set(JAVA_DOUBLE, 24, 1.0);
        MemorySegment sphereBuilder = (MemorySegment) api.sphereBuilder.invokeExact(sphere);
        api.colliderDensity.invokeExact(sphereBuilder, 2700.0);   // kg/m3
        api.insertChild.invokeExact(world,
                (MemorySegment) api.colliderBuild.invokeExact(sphereBuilder), witness);

        // FractureMaterial is five f64 slots, in this order.
        MemorySegment material = arena.allocate(MATERIAL);
        material.set(JAVA_DOUBLE, 0, 30e9);        // youngs_modulus (Pa)
        material.set(JAVA_DOUBLE, 8, 0.2);         // poisson_ratio
        material.set(JAVA_DOUBLE, 16, 1.0e6);      // fracture_toughness
        material.set(JAVA_DOUBLE, 24, 100.0);      // surface_energy
        material.set(JAVA_DOUBLE, 32, 2700.0);     // density (kg/m3)

        // Eight seeds on a 2 x 2 x 2 lattice inside the local box.
        MemorySegment seeds = arena.allocate(8 * 24L);
        int s = 0;
        for (int ix = 0; ix < 2; ix++)
            for (int iy = 0; iy < 2; iy++)
                for (int iz = 0; iz < 2; iz++) {
                    seeds.set(JAVA_DOUBLE, s * 24L,      -0.25 + ix * 0.5);
                    seeds.set(JAVA_DOUBLE, s * 24L + 8,  -0.3 + iy * 0.6);
                    seeds.set(JAVA_DOUBLE, s * 24L + 16, -0.25 + iz * 0.5);
                    s++;
                }

        MemorySegment shape = arena.allocate(SHAPE);
        shape.set(JAVA_INT, 0, 1);                  // ShapeType_Cuboid
        shape.set(JAVA_DOUBLE, 8, 0.5);             // half extents; d unused
        shape.set(JAVA_DOUBLE, 16, 0.6);
        shape.set(JAVA_DOUBLE, 24, 0.5);

        for (int i = 0; i < huts.length; i++) {
            int raw = (int) api.voronoi.invokeExact(world, shape,
                    vec(arena, -3.0 + i * 3.0, 0.6, 0.0),
                    vec(arena, -0.5, -0.6, -0.5),
                    vec(arena, 0.5, 0.6, 0.5),
                    seeds, 8, material, (byte) 0, 0.05);
            if (raw == -1) throw new IllegalStateException("hut " + i);
            huts[i] = raw;

            // Every piece is below 1 m of largest half-extent, so it becomes a grain.
            if ((byte) api.linkDebris.invokeExact(world, huts[i], pile, 1.0, 50.0, 0.25) == 0)
                throw new IllegalStateException("debris link " + i);
        }
    }

    static void enter(Phase phase, Arena arena) throws Throwable {
        phaseWind = phaseHail = phaseBombs = phaseMelted = 0;
        switch (phase) {
            case TYPHOON:
                if ((byte) api.addTyphoon.invokeExact(world, vec(arena, 30000.0, 0.0, 0.0),
                        45.0, 30000.0, vec(arena, -8.0, 0.0, -3.0), 1.0, 0.0, 0.0, 0.0,
                        outId) != 0)
                    throw new IllegalStateException("typhoon");
                typhoon = outId.get(JAVA_INT, 0);
                if ((byte) api.trigger.invokeExact(world, huts[0]) == 0)
                    throw new IllegalStateException("hut 0");
                break;

            case STORM:
                if ((byte) api.addTornado.invokeExact(world, vec(arena, -30.0, 0.0, 0.0),
                        80.0, 12.0, 600.0, vec(arena, 3.0, 0.0, 0.0), 1.0, 0.35,
                        outId) != 0)
                    throw new IllegalStateException("tornado");
                tornado = outId.get(JAVA_INT, 0);
                if ((byte) api.addHail.invokeExact(world, vec(arena, 0.0, 0.0, 0.0),
                        200.0, 400.0, 0.01, outId) != 0)
                    throw new IllegalStateException("hail");
                hail = outId.get(JAVA_INT, 0);
                if ((byte) api.trigger.invokeExact(world, huts[1]) == 0)
                    throw new IllegalStateException("hut 1");
                break;

            case ERUPTION:
                if ((byte) api.volcanoAdd.invokeExact(world, vec(arena, 0.0, 0.0, 0.0),
                        500.0, 5000.0, 60.0, 0.0, 3.0, outId) != 0)
                    throw new IllegalStateException("volcano");
                volcano = outId.get(JAVA_INT, 0);
                if ((byte) api.trigger.invokeExact(world, huts[2]) == 0)
                    throw new IllegalStateException("hut 2");
                break;

            default:
                break;
        }
    }

    static int removeDisaster(int id) throws Throwable {
        if (id < 0) return -1;
        if ((byte) api.removeDisaster.invokeExact(world, id) != 0)
            throw new IllegalStateException("disaster remove");
        return -1;
    }

    static void leave(Phase phase) throws Throwable {
        System.out.printf("phase %-8s wind=%d hail=%d bombs=%d melted=%d fractured=%d/%d grains=%d%n",
                phase, phaseWind, phaseHail, phaseBombs, phaseMelted,
                fracturedCount(), huts.length, grainCount());
        switch (phase) {
            case TYPHOON:
                typhoon = removeDisaster(typhoon);
                break;
            case STORM:
                tornado = removeDisaster(tornado);
                hail    = removeDisaster(hail);
                break;
            case ERUPTION:
                if ((byte) api.volcanoRemove.invokeExact(world, volcano) != 0)
                    throw new IllegalStateException("volcano remove");
                volcano = -1;
                break;
            default:
                break;
        }
    }

    static void step() throws Throwable {
        if ((byte) api.advance.invokeExact(world, DT) != 0)
            throw new IllegalStateException("advance");
        if ((byte) api.applyForces.invokeExact(world, 1.225, 1.0, 4.0, DT,
                (byte) 1, outBodies, outImpacts) != 0)
            throw new IllegalStateException("apply");

        if ((byte) api.volcanoAdvance.invokeExact(world, DT) != 0)
            throw new IllegalStateException("volcano advance");
        if ((byte) api.volcanoApply.invokeExact(world, DT, 1200.0, 0.2, 0.8, (byte) 1,
                bombCount, meltedOut, 8, meltedOutCount) != 0)
            throw new IllegalStateException("volcano apply");

        api.step.invokeExact(world, DT);
        if ((int) api.lastError.invokeExact() != 0)
            throw new IllegalStateException("step");

        // Read the counters after the step: state and counts describe the same frame.
        long wind  = Integer.toUnsignedLong(outBodies.get(JAVA_INT, 0));
        long hailN = Integer.toUnsignedLong(outImpacts.get(JAVA_INT, 0));
        long bombs = Integer.toUnsignedLong(bombCount.get(JAVA_INT, 0));
        long melt  = Integer.toUnsignedLong(meltedOutCount.get(JAVA_INT, 0));
        phaseWind  += wind;   allWind  += wind;
        phaseHail  += hailN;  allHail  += hailN;
        phaseBombs += bombs;  allBombs += bombs;
        phaseMelted += melt;  allMelted += melt;
    }

    static int fracturedCount() throws Throwable {
        int n = 0;
        for (int mesh : huts) {
            boolean broken = (byte) api.isFractured.invokeExact(world, mesh) != 0;
            if ((int) api.lastError.invokeExact() != 0)   // false also answers for a stale id
                throw new IllegalStateException("mesh " + mesh);
            if (broken) n++;
        }
        return n;
    }

    static long grainCount() throws Throwable {
        return Integer.toUnsignedLong((int) api.granularCount.invokeExact(world, pile));
    }

    static void report(Arena arena) throws Throwable {
        int fractured = fracturedCount();
        long grains = grainCount();

        MemorySegment pose = arena.allocate(24);
        MemorySegment vel  = arena.allocate(24);
        MemorySegment temp = arena.allocate(8);

        api.translation.invokeExact(world, witness, pose);
        api.linvel.invokeExact(world, witness, vel);
        double mass = (double) api.mass.invokeExact(world, witness);
        int status = (int) api.status.invokeExact(world, witness);   // 0 = dynamic
        int why = (int) api.lastError.invokeExact();
        int thermal = (byte) api.temperature.invokeExact(world, witness, temp);

        System.out.printf("fractured %d/%d, grains %d, wind %d, hail %d, bombs %d, melted %d%n",
                fractured, huts.length, grains, allWind, allHail, allBombs, allMelted);
        System.out.printf("witness (%.2f, %.2f, %.2f) m, speed %.2f m/s, mass %.1f kg, status %d, err %d%n",
                pose.get(JAVA_DOUBLE, 0),
                pose.get(JAVA_DOUBLE, 8),
                pose.get(JAVA_DOUBLE, 16),
                Math.hypot(Math.hypot(
                        vel.get(JAVA_DOUBLE, 0),
                        vel.get(JAVA_DOUBLE, 8)),
                        vel.get(JAVA_DOUBLE, 16)),
                mass, status, why);
        if (thermal == 0)
            System.out.printf("witness temperature %.1f K%n", temp.get(JAVA_DOUBLE, 0));
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("cdylib reports no FFM surface");

            Api a = new Api();
            a.create = fn(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            a.destroy = fn(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            a.step = fn(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            a.insertBody = fn(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            a.insertChild = fn(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            a.bodyBuilder = fn(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            a.bodyBuild = fn(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            a.bodyAt = fn(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            a.obbBuilder = fn(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            a.sphereBuilder = fn(lib, "collider_builder_create_sphere",
                    FunctionDescriptor.of(ADDRESS, SPHERE));
            a.colliderBuild = fn(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            a.colliderDensity = fn(lib, "collider_builder_set_density",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            a.granularCreate = fn(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            a.granularCount = fn(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
            a.voronoi = fn(lib, "fracture_mesh_body_create_with_voronoi",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, SHAPE, VEC3, VEC3, VEC3,
                            ADDRESS, JAVA_INT, MATERIAL, JAVA_BYTE, JAVA_DOUBLE));
            a.linkDebris = fn(lib, "fracture_mesh_body_link_granular_debris",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT, JAVA_INT,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            a.trigger = fn(lib, "fracture_mesh_body_trigger",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.removeMesh = fn(lib, "fracture_mesh_body_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.isFractured = fn(lib, "fracture_mesh_body_is_fractured",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.addTyphoon = fn(lib, "disaster_add_typhoon",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            VEC3, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.addTornado = fn(lib, "disaster_add_tornado",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, VEC3, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.addHail = fn(lib, "disaster_add_hail",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.advance = fn(lib, "disaster_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE));
            a.applyForces = fn(lib, "disaster_apply_forces",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_BYTE, ADDRESS, ADDRESS));
            a.removeDisaster = fn(lib, "disaster_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.volcanoAdd = fn(lib, "volcano_add",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.volcanoAdvance = fn(lib, "volcano_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE));
            a.volcanoApply = fn(lib, "volcano_apply",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_BYTE, ADDRESS, ADDRESS,
                            JAVA_INT, ADDRESS));
            a.volcanoRemove = fn(lib, "volcano_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.temperature = fn(lib, "volcano_body_temperature",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG, ADDRESS));
            a.translation = fn(lib, "rigid_body_get_translation_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            a.linvel = fn(lib, "rigid_body_get_linvel_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            a.mass = fn(lib, "rigid_body_get_mass",
                    FunctionDescriptor.of(JAVA_DOUBLE, ADDRESS, JAVA_LONG));
            a.status = fn(lib, "rigid_body_get_status",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG));
            a.lastError = fn(lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));
            api = a;

            world = (MemorySegment) a.create.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0) throw new IllegalStateException("worldCreate");

            outId          = arena.allocate(4);
            outBodies      = arena.allocate(4);
            outImpacts     = arena.allocate(4);
            bombCount      = arena.allocate(4);
            meltedOut      = arena.allocate(8 * 8L);   // up to 8 raw handles
            meltedOutCount = arena.allocate(4);

            buildScene(arena);

            Phase phase = Phase.CLEAR;
            enter(phase, arena);
            for (int frame = 0; frame < END; frame++) {
                Phase next = phaseAt(frame);
                if (next != phase) {
                    leave(phase);       // remove at the old phase's end
                    enter(next, arena); // add at the new phase's start
                    phase = next;
                }
                step();
            }
            leave(phase);               // the cleanup phase ends at END

            report(arena);

            for (int mesh : huts)
                a.removeMesh.invokeExact(world, mesh);   // a no-op after a break
            a.destroy.invokeExact(world);
        }
    }

    static Phase phaseAt(int frame) {
        if (frame < CLEAR_END)    return Phase.CLEAR;
        if (frame < TYPHOON_END)  return Phase.TYPHOON;
        if (frame < STORM_END)    return Phase.STORM;
        if (frame < ERUPTION_END) return Phase.ERUPTION;
        if (frame < END)          return Phase.CLEANUP;
        return Phase.REPORT;
    }
}"##;

/// Timeline tutorial — a state machine that drives one world through clear
/// weather, a typhoon, a tornado with hail, an eruption, cleanup and a
/// read-only damage report.
///
/// The prose is in `i18n/locales/*.ftl` (`tl-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
pub fn TimelineTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-timeline", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tl-tag") } }
                h1 { class: "page-title", { t!("tl-title") } }
                p { class: "page-desc", { t!("tl-desc") } }
            }
            div { class: "page-index", "T·40" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("tl-intro") } }
        }

        // ── 1. The timeline as a table ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s1-title") } }
            p { class: "p-lead", { t!("tl-s1-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("tl-s1-h1") } }
                        th { { t!("tl-s1-h2") } }
                        th { { t!("tl-s1-h3") } }
                        th { { t!("tl-s1-h4") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("tl-s1-r1c1") } }
                            td { { t!("tl-s1-r1c2") } }
                            td { { t!("tl-s1-r1c3") } }
                            td { { t!("tl-s1-r1c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r2c1") } }
                            td { { t!("tl-s1-r2c2") } }
                            td { { t!("tl-s1-r2c3") } }
                            td { { t!("tl-s1-r2c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r3c1") } }
                            td { { t!("tl-s1-r3c2") } }
                            td { { t!("tl-s1-r3c3") } }
                            td { { t!("tl-s1-r3c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r4c1") } }
                            td { { t!("tl-s1-r4c2") } }
                            td { { t!("tl-s1-r4c3") } }
                            td { { t!("tl-s1-r4c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r5c1") } }
                            td { { t!("tl-s1-r5c2") } }
                            td { { t!("tl-s1-r5c3") } }
                            td { { t!("tl-s1-r5c4") } }
                        }
                        tr {
                            td { { t!("tl-s1-r6c1") } }
                            td { { t!("tl-s1-r6c2") } }
                            td { { t!("tl-s1-r6c3") } }
                            td { { t!("tl-s1-r6c4") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("tl-s1-p2") } }
        }

        // ── 2. Add at the phase start, remove at the phase end ─────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s2-title") } }
            p { class: "p-lead", { t!("tl-s2-p1") } }
            div { class: "code-block",
                pre { code { { TL_CLOCK } } }
            }
            p { class: "p-muted", { t!("tl-s2-p2") } }
            div { class: "code-block",
                pre { code { { TL_SOURCES } } }
            }
            div { class: "callout-note",
                p { { t!("tl-s2-note") } }
            }
            p { class: "p-muted", { t!("tl-s2-p3") } }
        }

        // ── 3. The wreckage ─────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s3-title") } }
            p { class: "p-lead", { t!("tl-s3-p1") } }
            div { class: "code-block",
                pre { code { { TL_WRECK } } }
            }
            p { class: "p-muted", { t!("tl-s3-p2") } }
            p { class: "p-muted", { t!("tl-s3-p3") } }
        }

        // ── 4. Counters per frame, totals per phase ─────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s4-title") } }
            p { class: "p-lead", { t!("tl-s4-p1") } }
            div { class: "code-block",
                pre { code { { TL_STEP } } }
            }
            p { class: "p-muted", { t!("tl-s4-p2") } }
            p { class: "p-muted", { t!("tl-s4-p3") } }
        }

        // ── 5. The read-only report ─────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s5-title") } }
            p { class: "p-lead", { t!("tl-s5-p1") } }
            div { class: "code-block",
                pre { code { { TL_REPORT } } }
            }
            p { class: "p-muted", { t!("tl-s5-p2") } }
            p { class: "p-muted", { t!("tl-s5-p3") } }
        }

        // ── 6. The complete program ─────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tl-s6-title") } }
            p { class: "p-lead", { t!("tl-s6-p1") } }
            div { class: "code-lang-group",
                // No C frame: the complete timeline is the Java/JNI class; FFM reaches the same C ABI.
                pre { "data-lang": "jni", code { { TL_ALL } } }
                pre { "data-lang": "ffm", code { { TL_ALL_FFM } } }
            }
            p { class: "p-muted", { t!("tl-s6-p2") } }
        }

        }
    }
}
