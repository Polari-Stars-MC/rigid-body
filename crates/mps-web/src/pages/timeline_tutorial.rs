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
            div { class: "code-block",
                pre { code { { TL_ALL } } }
            }
            p { class: "p-muted", { t!("tl-s6-p2") } }
        }

        }
    }
}
