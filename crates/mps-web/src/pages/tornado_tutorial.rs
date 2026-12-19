use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of its JNI surface, and
// every number in the prose follows from `mps_formula::disasters` with the
// parameters the page registers (max_wind 80, core_radius 60, top_height 1500,
// translation 4 m/s east, updraft_fraction 0.35, air density 1.225 kg/m³).

const TD_SCENE: &str = r##"// The debris field and its tornado: loose boxes on five rings, one source.
long world = worldCreate(0, -9.81, 0);

// Ground slab: 300 x 300 m, top face at y = 0, no event bits of its own
long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1))); // BodyStatus_Fixed
worldInsertColliderWithParent(world,
        colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 150, 0.5, 150, 0, 0, 0, 1)),
        ground);

// 40 dynamic boxes of 0.6 m: eight positions on each of five radii, so one ring
// is inside the core, one sits on the core edge and three sample the 1/r tail.
// Every collider carries 0x1 = ActiveEvents::COLLISION_EVENTS, which is what
// makes its contacts visible on the event ring.
double[] ring = { 15.0, 30.0, 60.0, 90.0, 150.0 };
long[] debris = new long[40];
for (int i = 0; i < 40; i++) {
    double r = ring[i / 8];
    double a = (i % 8) * Math.PI / 4.0;
    long builder = rigidBodyBuilderCreate(0);                            // BodyStatus_Dynamic
    rigidBodyBuilderSetTranslation(builder, r * Math.cos(a), 0.3, r * Math.sin(a));
    long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    long collider = colliderBuilderCreateObb(0, 0, 0, 0.3, 0.3, 0.3, 0, 0, 0, 1);
    colliderBuilderSetActiveEvents(collider, 1);                         // COLLISION_EVENTS
    worldInsertColliderWithParent(world, colliderBuilderBuild(collider), body);
    debris[i] = body;
}

// One tornado: vertical axis through the origin, 80 m/s at the 60 m core edge,
// 1.5 km of funnel, drifting east. The base sits 750 m below the plaza on
// purpose: height is measured from the base and the updraft is a sine of that
// height, so this puts the debris field where the vertical wind peaks.
MemorySegment outId = arena.allocate(4);                                 // u32 out
if (disasterAddTornado(world,
        0, -750, 0,          // base
        80.0, 60.0,          // maxWind (m/s), coreRadius (m)
        1_500.0,             // topHeight (m): full strength up to 750 m above the plaza
        4.0, 0, 0,           // translation (m/s)
        1.0, 0.35,           // spin: +1 counter-clockwise, updraft: 35 % of maxWind
        outId.address()) != 0)
    throw new IllegalStateException("tornado: " + abiLastErrorCode());
long tornadoId = outId.get(ValueLayout.JAVA_INT, 0);"##;

const TD_RANKINE: &str = r##"// Measure the field against the profile, at the ground (750 m above the base).
MemorySegment wind = arena.allocate(24);   // out: 3 x f64 (m/s)
MemorySegment drop = arena.allocate(8);    // out: f64 (Pa)

double[] radii = { 0.0, 15.0, 30.0, 60.0, 120.0, 240.0, 1200.0 };
for (double r : radii) {
    if (disasterSampleWind(world, r, 0, 0, wind.address()) != 0)
        throw new IllegalStateException("wind: " + abiLastErrorCode());
    // The translation is added to every sample, so remove it before comparing.
    // The tornado has no radial part, so what is left is the tangential wind.
    double wx = wind.get(ValueLayout.JAVA_DOUBLE, 0) - 4.0;
    double wz = wind.get(ValueLayout.JAVA_DOUBLE, 16);
    double measured = Math.hypot(wx, wz);
    double rankine  = 80.0 * (r <= 60.0 ? r / 60.0 : 60.0 / Math.max(r, 1.0e-9));
    System.out.printf("r=%7.1f m  measured=%7.2f  rankine=%7.2f m/s%n", r, measured, rankine);
}

// The vertical structure at the core edge: full strength, then a linear fade.
for (double y : new double[] { 0.0, 375.0, 750.0, 1500.0, 2250.0, 2251.0 }) {
    if (disasterSampleWind(world, 60, y, 0, wind.address()) != 0)
        throw new IllegalStateException("wind: " + abiLastErrorCode());
    double tangent = Math.hypot(wind.get(ValueLayout.JAVA_DOUBLE, 0) - 4.0,
                                wind.get(ValueLayout.JAVA_DOUBLE, 16));
    double updraft = wind.get(ValueLayout.JAVA_DOUBLE, 8);
    if (disasterSamplePressureDrop(world, 60, y, 0, 1.225, drop.address()) != 0)
        throw new IllegalStateException("pressure: " + abiLastErrorCode());
    System.out.printf("y=%6.0f m  tangent=%6.2f  updraft=%6.2f m/s  deficit=%7.1f Pa%n",
            y, tangent, updraft, drop.get(ValueLayout.JAVA_DOUBLE, 0));
}"##;

const TD_OUT: &str = r##"r=    0.0 m  measured=   0.00  rankine=   0.00 m/s
r=   15.0 m  measured=  20.00  rankine=  20.00 m/s
r=   30.0 m  measured=  40.00  rankine=  40.00 m/s
r=   60.0 m  measured=  80.00  rankine=  80.00 m/s
r=  120.0 m  measured=  40.00  rankine=  40.00 m/s
r=  240.0 m  measured=  20.00  rankine=  20.00 m/s
r= 1200.0 m  measured=   4.00  rankine=   4.00 m/s
y=     0 m  tangent= 80.00  updraft= 28.00 m/s  deficit= 3920.0 Pa
y=   375 m  tangent= 80.00  updraft= 19.80 m/s  deficit= 3920.0 Pa
y=   750 m  tangent= 80.00  updraft=  0.00 m/s  deficit= 3920.0 Pa
y=  1500 m  tangent= 40.00  updraft=  0.00 m/s  deficit= 3920.0 Pa
y=  2250 m  tangent=  0.00  updraft=  0.00 m/s  deficit= 3920.0 Pa
y=  2251 m  tangent=  0.00  updraft=  0.00 m/s  deficit=    0.0 Pa"##;

const TD_FRAME: &str = r##"// One frame in the fixed order: advance, sample, apply, step, read the contacts.
if (!worldInitCollisionEventRing(world, 4_096))       // once, before the first step
    throw new IllegalStateException("ring: " + abiLastErrorCode());

MemorySegment events  = arena.allocate(32L * 1_024);  // CollisionEventRecord = 32 B
MemorySegment bodies  = arena.allocate(4);            // u32 out
MemorySegment hail    = arena.allocate(4);            // u32 out
MemorySegment windNow = arena.allocate(24);
double dt = 1.0 / 60.0;
long impacts = 0;

for (int f = 0; f < 900; f++) {
    if (disasterAdvance(world, dt) != 0)                  // 1) the base moves with its translation
        throw new IllegalStateException("advance: " + abiLastErrorCode());

    if (disasterSampleWind(world, 60, 0, 0, windNow.address()) != 0)   // 2) read-only
        throw new IllegalStateException("wind: " + abiLastErrorCode());

    if (disasterApplyForces(world,                        // 3) one force per body for this step
            1.225,   // air density (kg/m3); 0 also means the ISA default
            1.0,     // drag coefficient
            0.36,    // reference area (m2): one face of a 0.6 m box, one value for every body
            dt,
            1,       // wakeUp: 1 also feeds sleeping bodies
            bodies.address(), hail.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());

    worldStep(world, dt);                                 // 4) integrate, then clear the force

    int n = worldDrainCollisionEventRing(world, events.address(), 1_024);   // 5) this step's contacts
    for (int i = 0; i < n; i++) {
        long base = i * 32L;
        if (events.get(ValueLayout.JAVA_BYTE, base) != 0              // started
                && events.get(ValueLayout.JAVA_BYTE, base + 24) == 0) // not a sensor
            impacts++;
    }

    if (f % 60 == 0)
        System.out.printf("t=%5.1f s  windBodies=%4d  hailImpacts=%d  debrisImpacts=%d%n",
                f * dt,
                bodies.get(ValueLayout.JAVA_INT, 0),
                hail.get(ValueLayout.JAVA_INT, 0),
                impacts);
}"##;

const TD_GRAIN: &str = r##"// The bed: one DEM granular body, placed on the updraft peak at x = 40 m.
long id = softGranularCreate(world,
        0, -9.81, 0,         // acceleration of every grain
        0.05,                // particle_radius (m), validated and not stored
        900.0,               // normal_stiffness (N/m)
        0.6,                 // normal_damping (N*s/m)
        0.65,                // friction, the Coulomb cap
        0.35);               // tangential_damping, 0..1
if (id < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
int bed = (int) id;          // every other granular entry takes an int id

// 800 grains: 20 x 20 columns of two, packed at 0.11 m around x = 40 m
for (int ix = 0; ix < 20; ix++)
    for (int iz = 0; iz < 20; iz++)
        for (int iy = 0; iy < 2; iy++)
            if (softGranularAddParticle(world, bed,
                    40.0 - 1.045 + ix * 0.11, 0.05 + iy * 0.11, -1.045 + iz * 0.11,
                    0, 0, 0,           // at rest
                    0.002,             // mass (kg)
                    0.05) < 0)         // radius (m)
                throw new IllegalStateException("grain: " + abiLastErrorCode());

// The coupling that puts the bed in the wind: one dynamic proxy ball per grain.
// Without this call the cloud only obeys its own gravity and repulsion, because
// disasterApplyForces walks rigid bodies and a granular body is not one of them.
if (!softGranularEnableCollision(world, bed, 0.05, 1))
    throw new IllegalStateException("coupling: " + abiLastErrorCode());"##;

const TD_ALL: &str = r##"// Complete scene: a debris field and a granular bed under one tornado.
// Same imports as the recipes page: java.lang.foreign.Arena, MemorySegment,
// ValueLayout, and the static import of MPSNative.
public static void main(String[] args) {
    System.load(args[0]);                                  // libmps.so / mps.dll / libmps.dylib

    long world = worldCreate(0, -9.81, 0);

    // 1. Ground: 300 x 300 m, top face at y = 0
    long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
    worldInsertColliderWithParent(world,
            colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 150, 0.5, 150, 0, 0, 0, 1)),
            ground);

    // 2. Forty boxes on five rings, each collider carrying COLLISION_EVENTS
    double[] ring = { 15.0, 30.0, 60.0, 90.0, 150.0 };
    long[] debris = new long[40];
    for (int i = 0; i < 40; i++) {
        double r = ring[i / 8];
        double a = (i % 8) * Math.PI / 4.0;
        long builder = rigidBodyBuilderCreate(0);
        rigidBodyBuilderSetTranslation(builder, r * Math.cos(a), 0.3, r * Math.sin(a));
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        long collider = colliderBuilderCreateObb(0, 0, 0, 0.3, 0.3, 0.3, 0, 0, 0, 1);
        colliderBuilderSetActiveEvents(collider, 1);
        worldInsertColliderWithParent(world, colliderBuilderBuild(collider), body);
        debris[i] = body;
    }

    // 3. The granular bed, then its proxy coupling
    long id = softGranularCreate(world, 0, -9.81, 0, 0.05, 900.0, 0.6, 0.65, 0.35);
    if (id < 0) throw new IllegalStateException("granularCreate: " + abiLastErrorCode());
    int bed = (int) id;
    for (int ix = 0; ix < 20; ix++)
        for (int iz = 0; iz < 20; iz++)
            for (int iy = 0; iy < 2; iy++)
                if (softGranularAddParticle(world, bed,
                        40.0 - 1.045 + ix * 0.11, 0.05 + iy * 0.11, -1.045 + iz * 0.11,
                        0, 0, 0, 0.002, 0.05) < 0)
                    throw new IllegalStateException("grain: " + abiLastErrorCode());
    if (!softGranularEnableCollision(world, bed, 0.05, 1))
        throw new IllegalStateException("coupling: " + abiLastErrorCode());

    try (Arena arena = Arena.ofConfined()) {
        // 4. The tornado, base 750 m down so the debris sits on the updraft peak
        MemorySegment outId = arena.allocate(4);
        if (disasterAddTornado(world, 0, -750, 0, 80.0, 60.0, 1_500.0,
                4.0, 0, 0, 1.0, 0.35, outId.address()) != 0)
            throw new IllegalStateException("tornado: " + abiLastErrorCode());
        long tornadoId = outId.get(ValueLayout.JAVA_INT, 0);

        // 5. The frame: advance, apply, step, count the contacts
        if (!worldInitCollisionEventRing(world, 4_096))
            throw new IllegalStateException("ring: " + abiLastErrorCode());
        MemorySegment events = arena.allocate(32L * 1_024);
        MemorySegment bodies = arena.allocate(4);
        MemorySegment hail   = arena.allocate(4);
        MemorySegment wind   = arena.allocate(24);
        MemorySegment pose   = arena.allocate(24);
        MemorySegment vel    = arena.allocate(24);
        double dt = 1.0 / 60.0;
        long impacts = 0;

        for (int f = 0; f < 900; f++) {
            if (disasterAdvance(world, dt) != 0)
                throw new IllegalStateException("advance: " + abiLastErrorCode());
            if (disasterApplyForces(world, 1.225, 1.0, 0.36, dt, 1,
                    bodies.address(), hail.address()) != 0)
                throw new IllegalStateException("apply: " + abiLastErrorCode());
            worldStep(world, dt);

            int n = worldDrainCollisionEventRing(world, events.address(), 1_024);
            for (int i = 0; i < n; i++)
                if (events.get(ValueLayout.JAVA_BYTE, i * 32L) != 0
                        && events.get(ValueLayout.JAVA_BYTE, i * 32L + 24) == 0)
                    impacts++;

            if (f % 60 == 0) {
                rigidBodyGetTranslationOut(world, debris[0], pose.address());
                rigidBodyGetLinvelOut(world, debris[0], vel.address());
                disasterSampleWind(world, 60, 0, 0, wind.address());
                System.out.printf("t=%5.1f s bodies=%4d hail=%d impacts=%5d "
                                + "box0 y=%7.2f vy=%6.2f wind=%5.1f m/s grains=%d%n",
                        f * dt,
                        bodies.get(ValueLayout.JAVA_INT, 0),
                        hail.get(ValueLayout.JAVA_INT, 0),
                        impacts,
                        pose.get(ValueLayout.JAVA_DOUBLE, 8),
                        vel.get(ValueLayout.JAVA_DOUBLE, 8),
                        Math.hypot(wind.get(ValueLayout.JAVA_DOUBLE, 0) - 4.0,
                                   wind.get(ValueLayout.JAVA_DOUBLE, 16)),
                        softGranularParticleCount(world, bed));
            }
        }

        // 6. Tear down: the source by its id, then the world
        if (disasterRemove(world, tornadoId) != 0)
            throw new IllegalStateException("remove: " + abiLastErrorCode());
        System.out.printf("total debris impacts: %d%n", impacts);
    } finally {
        worldDestroy(world);
    }
}"##;

const TD_ALL_FFM: &str = r##"// TornadoFfm.java -- the same vortex scene through java.lang.foreign: forty
// boxes, an 800-grain bed, one source, 900 frames.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class TornadoFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    private static final MemoryLayout QUAT = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    // struct Obb { Vec3 center; Vec3 half_extents; Quat rotation; }
    private static final MemoryLayout OBB  = MemoryLayout.structLayout(VEC3, VEC3, QUAT);
    // struct CollisionEventRecord: Bool started, handle, handle, Bool sensor, Bool removed.
    private static final MemoryLayout EVENT = MemoryLayout.structLayout(
            JAVA_BYTE, MemoryLayout.paddingLayout(7),
            JAVA_LONG, JAVA_LONG,
            JAVA_BYTE, JAVA_BYTE,
            MemoryLayout.paddingLayout(6));

    private static MethodHandle down(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(
                () -> new IllegalStateException("missing export: " + name)), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0, x);
        v.set(C_DOUBLE, 8, y);
        v.set(C_DOUBLE, 16, z);
        return v;
    }

    private static MemorySegment obb(Arena arena,
                                     double cx, double cy, double cz,
                                     double hx, double hy, double hz) {
        MemorySegment o = arena.allocate(OBB);
        o.set(C_DOUBLE, 0, cx);
        o.set(C_DOUBLE, 8, cy);
        o.set(C_DOUBLE, 16, cz);
        o.set(C_DOUBLE, 24, hx);
        o.set(C_DOUBLE, 32, hy);
        o.set(C_DOUBLE, 40, hz);
        o.set(C_DOUBLE, 48, 0.0);   // Quat.i
        o.set(C_DOUBLE, 56, 0.0);   // Quat.j
        o.set(C_DOUBLE, 64, 0.0);   // Quat.k
        o.set(C_DOUBLE, 72, 1.0);   // Quat.w
        return o;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);  // mps_ffm
            MethodHandle supports = down(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supports.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);    // libmps
            MethodHandle worldCreate  = down(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldStep    = down(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, C_DOUBLE));
            MethodHandle worldDestroy = down(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));

            MethodHandle bodyCreate  = down(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle bodyMove    = down(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle bodyBuild   = down(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle bodyInsert  = down(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle obbCreate   = down(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));
            MethodHandle setEvents   = down(lib, "collider_builder_set_active_events",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_INT));
            MethodHandle colliderBuild = down(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle colliderInsert = down(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle readPose = down(lib, "rigid_body_get_translation_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle readVel = down(lib, "rigid_body_get_linvel_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));

            MethodHandle granularCreate = down(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE));
            MethodHandle granularAdd = down(lib, "granular_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, C_DOUBLE));
            MethodHandle granularEnable = down(lib, "granular_enable_collision",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, C_DOUBLE, BOOL));
            MethodHandle grainCount = down(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));

            MethodHandle tornado = down(lib, "disaster_add_tornado",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, VEC3, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle advance = down(lib, "disaster_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, C_DOUBLE));
            MethodHandle apply = down(lib, "disaster_apply_forces",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            BOOL, ADDRESS, ADDRESS));
            MethodHandle sampleWind = down(lib, "disaster_sample_wind",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, ADDRESS));
            MethodHandle remove = down(lib, "disaster_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));

            // The event ring is created once, then drained as raw 32-byte records:
            // no struct return, just a byte buffer and two offsets.
            MethodHandle initRing = down(lib, "world_init_collision_event_ring",
                    FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT));
            MethodHandle drainRing = down(lib, "world_drain_collision_event_ring",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");
            try {
                // 1. Ground: 300 x 300 m, top face at y = 0.
                long ground = (long) bodyInsert.invokeExact(world,
                        (MemorySegment) bodyBuild.invokeExact(
                                (MemorySegment) bodyCreate.invokeExact(1)));   // BodyStatus_Fixed
                colliderInsert.invokeExact(world,
                        (MemorySegment) colliderBuild.invokeExact(
                                (MemorySegment) obbCreate.invokeExact(
                                        obb(arena, 0, -0.5, 0, 150, 0.5, 150))),
                        ground);

                // 2. Forty boxes on five rings, each collider carrying COLLISION_EVENTS.
                double[] ring = { 15.0, 30.0, 60.0, 90.0, 150.0 };
                long[] debris = new long[40];
                for (int i = 0; i < 40; i++) {
                    double r = ring[i / 8];
                    double a = (i % 8) * Math.PI / 4.0;
                    MemorySegment builder = (MemorySegment) bodyCreate.invokeExact(0);
                    bodyMove.invokeExact(builder, vec(arena, r * Math.cos(a), 0.3, r * Math.sin(a)));
                    long body = (long) bodyInsert.invokeExact(world,
                            (MemorySegment) bodyBuild.invokeExact(builder));
                    MemorySegment collider = (MemorySegment) obbCreate.invokeExact(
                            obb(arena, 0, 0, 0, 0.3, 0.3, 0.3));
                    setEvents.invokeExact(collider, 1);              // ActiveEvents::COLLISION_EVENTS
                    colliderInsert.invokeExact(world,
                            (MemorySegment) colliderBuild.invokeExact(collider), body);
                    debris[i] = body;
                }

                // 3. The granular bed, then its proxy coupling.
                int bed = (int) granularCreate.invokeExact(world, vec(arena, 0, -9.81, 0),
                        0.05, 900.0, 0.6, 0.65, 0.35);
                if (bed < 0) throw new IllegalStateException("granularCreate");
                for (int ix = 0; ix < 20; ix++)
                    for (int iz = 0; iz < 20; iz++)
                        for (int iy = 0; iy < 2; iy++)
                            if ((int) granularAdd.invokeExact(world, bed,
                                    40.0 - 1.045 + ix * 0.11, 0.05 + iy * 0.11, -1.045 + iz * 0.11,
                                    0.0, 0.0, 0.0,               // at rest
                                    0.002,                       // mass (kg)
                                    0.05) < 0)                   // radius (m)
                                throw new IllegalStateException("grain");

                MemorySegment on = arena.allocate(BOOL);
                on.set(JAVA_BYTE, 0, (byte) 1);
                if (((MemorySegment) granularEnable.invokeExact(arena, world, bed, 0.05, on))
                        .get(JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("coupling");

                // 4. The tornado, base 750 m down so the debris sits on the updraft peak.
                MemorySegment outId = arena.allocate(4);
                if ((byte) tornado.invokeExact(world, vec(arena, 0, -750, 0), 80.0, 60.0, 1_500.0,
                        vec(arena, 4.0, 0, 0), 1.0, 0.35, outId) != 0)
                    throw new IllegalStateException("tornado");
                int tornadoId = outId.get(JAVA_INT, 0);

                // 5. The frame: advance, apply, step, count the contacts.
                if (((MemorySegment) initRing.invokeExact(arena, world, 4_096)).get(JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("ring");
                MemorySegment events = arena.allocate(EVENT.byteSize() * 1_024, 8);
                MemorySegment bodies = arena.allocate(4);
                MemorySegment hail   = arena.allocate(4);
                MemorySegment wind   = arena.allocate(VEC3);
                MemorySegment pose   = arena.allocate(VEC3);
                MemorySegment vel    = arena.allocate(VEC3);
                MemorySegment wake   = arena.allocate(BOOL);
                wake.set(JAVA_BYTE, 0, (byte) 1);
                double dt = 1.0 / 60.0;
                long impacts = 0;

                for (int f = 0; f < 900; f++) {
                    if ((byte) advance.invokeExact(world, dt) != 0)
                        throw new IllegalStateException("advance");
                    if ((byte) apply.invokeExact(world, 1.225, 1.0, 0.36, dt, wake,
                            bodies, hail) != 0)
                        throw new IllegalStateException("apply");
                    worldStep.invokeExact(world, dt);

                    int n = (int) drainRing.invokeExact(world, events, 1_024);
                    for (int i = 0; i < n; i++)
                        if (events.get(JAVA_BYTE, i * 32L) != 0              // started
                                && events.get(JAVA_BYTE, i * 32L + 24) == 0) // not a sensor
                            impacts++;

                    if (f % 60 == 0) {
                        readPose.invokeExact(world, debris[0], pose);
                        readVel.invokeExact(world, debris[0], vel);
                        if ((byte) sampleWind.invokeExact(world, vec(arena, 60, 0, 0), wind) != 0)
                            throw new IllegalStateException("wind");
                        System.out.printf("t=%5.1f s bodies=%4d hail=%d impacts=%5d "
                                        + "box0 y=%7.2f vy=%6.2f wind=%5.1f m/s grains=%d%n",
                                f * dt,
                                bodies.get(JAVA_INT, 0),
                                hail.get(JAVA_INT, 0),
                                impacts,
                                pose.get(C_DOUBLE, 8),
                                vel.get(C_DOUBLE, 8),
                                Math.hypot(wind.get(C_DOUBLE, 0) - 4.0, wind.get(C_DOUBLE, 16)),
                                (int) grainCount.invokeExact(world, bed));
                    }
                }

                // 6. Tear down: the source by its id, then the world.
                if ((byte) remove.invokeExact(world, tornadoId) != 0)
                    throw new IllegalStateException("remove");
                System.out.printf("total debris impacts: %d%n", impacts);
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

/// Tornado tutorial — a debris field and a granular bed under one Rankine
/// vortex, with the measured profile and the contacts it throws.
///
/// Prose lives in `i18n/locales/*.ftl` (`td-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline.
pub fn TornadoTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-tornado", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("td-tag") } }
                h1 { class: "page-title", { t!("td-title") } }
                p { class: "page-desc", { t!("td-desc") } }
            }
            div { class: "page-index", "T·38" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("td-intro") } }
        }

        // ── 1. The debris field and the source ──────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s1-title") } }
            p { class: "p-lead", { t!("td-s1-p1") } }
            div { class: "code-block",
                pre { code { { TD_SCENE } } }
            }
            p { class: "p-muted", { t!("td-s1-p2") } }
            p { class: "p-muted", { t!("td-s1-p3") } }
        }

        // ── 2. The parameters ───────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s2-title") } }
            p { class: "p-lead", { t!("td-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("td-s2-t-h1") } }
                        th { { t!("td-s2-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("td-s2-t-r1c1") } }
                            td { { t!("td-s2-t-r1c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r2c1") } }
                            td { { t!("td-s2-t-r2c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r3c1") } }
                            td { { t!("td-s2-t-r3c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r4c1") } }
                            td { { t!("td-s2-t-r4c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r5c1") } }
                            td { { t!("td-s2-t-r5c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r6c1") } }
                            td { { t!("td-s2-t-r6c2") } }
                        }
                        tr {
                            td { { t!("td-s2-t-r7c1") } }
                            td { { t!("td-s2-t-r7c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("td-s2-p2") } }
        }

        // ── 3. Measured against Rankine ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s3-title") } }
            p { class: "p-lead", { t!("td-s3-p1") } }
            div { class: "code-block",
                pre { code { { TD_RANKINE } } }
            }
            p { class: "p-muted", { t!("td-s3-p2") } }
            div { class: "code-block",
                pre { code { { TD_OUT } } }
            }
            p { class: "p-muted", { t!("td-s3-p3") } }
        }

        // ── 4. The frame order and the impact counter ───────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s4-title") } }
            p { class: "p-lead", { t!("td-s4-p1") } }
            div { class: "code-block",
                pre { code { { TD_FRAME } } }
            }
            p { class: "p-muted", { t!("td-s4-p2") } }
            div { class: "callout-note",
                p { { t!("td-s4-p3") } }
            }
            p { class: "p-muted", { t!("td-s4-p4") } }
        }

        // ── 5. The granular bed in the vortex ───────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s5-title") } }
            p { class: "p-lead", { t!("td-s5-p1") } }
            div { class: "code-block",
                pre { code { { TD_GRAIN } } }
            }
            p { class: "p-muted", { t!("td-s5-p2") } }
            p { class: "p-muted", { t!("td-s5-p3") } }
            p { class: "p-muted", { t!("td-s5-p4") } }
        }

        // ── 6. The complete vortex scene ────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("td-s6-title") } }
            p { class: "p-lead", { t!("td-s6-p1") } }
            // No C frame: this program is already the JNI host, so the original
            // stays in the jni frame and only the FFM variant is added.
            div { class: "code-lang-group",
                pre { "data-lang": "jni", code { { TD_ALL } } }
                pre { "data-lang": "ffm", code { { TD_ALL_FFM } } }
            }
            p { class: "p-muted", { t!("td-s6-p2") } }
        }

        }
    }
}
