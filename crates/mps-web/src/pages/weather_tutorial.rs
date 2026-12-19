use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in Java would start an interpolation. Every
// symbol below is a published entry of the C header and of the JNI surface, and
// every number in the prose was computed from the formulas in
// `mps_formula::disasters` (G0 = 9.80665 m/s², ice 917 kg/m³, ISA air 1.225 kg/m³).

const WX_ADD: &str = r##"long world = worldCreate(0, -9.81, 0);

// The ground: one fixed slab so the town props have something to land on
long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1))); // BodyStatus_Fixed
worldInsertColliderWithParent(world,
        colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 200, 0.5, 200, 0, 0, 0, 1)),
        ground);

// A plaza of 24 dynamic crates: six columns by four rows, each 1 x 1.2 x 1 m
long[] crates = new long[24];
for (int i = 0; i < 24; i++) {
    long builder = rigidBodyBuilderCreate(0);                    // BodyStatus_Dynamic
    rigidBodyBuilderSetTranslation(builder,
            -60.0 + (i % 6) * 24.0, 0.6, -40.0 + (i / 6) * 20.0);
    long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    worldInsertColliderWithParent(world,
            colliderBuilderBuild(colliderBuilderCreateObb(0, 0, 0, 0.5, 0.6, 0.5, 0, 0, 0, 1)),
            body);
    crates[i] = body;
}

// Three sources, three ids: each registration writes one per-world u32 slot
MemorySegment outId = arena.allocate(4);

// 1) Typhoon 30 km east: 45 m/s at a 30 km radius of maximum wind, drifting west-southwest
if (disasterAddTyphoon(world,
        30_000, 0, 0,        // centre: 30 km east of the plaza, at sea level
        45.0, 30_000.0,      // maxWind (m/s), radiusMaxWind (m)
        -8.0, 0, -3.0,       // translation (m/s)
        1.0,                 // spin: +1 counter-clockwise, the northern hemisphere
        0, 0, 0,             // inflow / heightExponent / refHeight: 0 selects 0.15 / 0.11 / 10 m
        outId.address()) != 0)
    throw new IllegalStateException("typhoon: " + abiLastErrorCode());
long typhoonId = outId.get(ValueLayout.JAVA_INT, 0);

// 2) Tornado downtown: 80 m/s at the 60 m core edge, a 1.5 km funnel moving east
if (disasterAddTornado(world,
        0, 0, 0,             // base: the plaza itself, the axis is vertical through it
        80.0, 60.0,          // maxWind (m/s), coreRadius (m)
        1_500.0,             // topHeight (m): the wind fades linearly to zero at 3 km
        4.0, 0, 0,           // translation (m/s)
        1.0, 0.35,           // spin: +1, updraft: 35 % of maxWind
        outId.address()) != 0)
    throw new IllegalStateException("tornado: " + abiLastErrorCode());
long tornadoId = outId.get(ValueLayout.JAVA_INT, 0);

// 3) Hail over the plaza: a 150 m disc, 400 expected impacts per m2 per second, 1 cm stones
if (disasterAddHail(world,
        0, 0, 0,             // disc centre, on the plaza
        150.0,               // radius (m)
        400.0,               // intensity: expected impacts per m2 of reference area per second
        0.01,                // hail radius (m)
        outId.address()) != 0)
    throw new IllegalStateException("hail: " + abiLastErrorCode());
long hailId = outId.get(ValueLayout.JAVA_INT, 0);"##;

const WX_STEP: &str = r##"MemorySegment outBodies  = arena.allocate(4);    // u32 out
MemorySegment outImpacts = arena.allocate(4);    // u32 out
MemorySegment pose       = arena.allocate(24);   // Vec3 = 3 x f64
MemorySegment vel        = arena.allocate(24);
double dt = 1.0 / 60.0;

for (int f = 0; f < 600; f++) {
    if (disasterAdvance(world, dt) != 0)                 // storm centres move, hail RNG ticks
        throw new IllegalStateException("advance: " + abiLastErrorCode());

    if (disasterApplyForces(world,
            1.225,   // air density (kg/m3); 0 also means the ISA 1.225 default
            1.0,     // drag coefficient
            2.5,     // reference area (m2), one value for every body
            dt,
            1,       // wakeUp: 1 also feeds sleeping bodies
            outBodies.address(), outImpacts.address()) != 0)
        throw new IllegalStateException("apply: " + abiLastErrorCode());

    worldStep(world, dt);

    int windBodies = outBodies.get(ValueLayout.JAVA_INT, 0);   // bodies that received wind force
    int impacts    = outImpacts.get(ValueLayout.JAVA_INT, 0);  // hail impulses in this call

    if (f % 60 == 0) {
        rigidBodyGetTranslationOut(world, crates[0], pose.address());
        rigidBodyGetLinvelOut(world, crates[0], vel.address());
        System.out.printf("t=%5.1f s bodies=%2d impacts=%4d crate0 y=%.3f m vy=%.3f m/s%n",
                f * dt, windBodies, impacts,
                pose.get(ValueLayout.JAVA_DOUBLE, 8),
                vel.get(ValueLayout.JAVA_DOUBLE, 8));
    }
}"##;

const WX_SAMPLE: &str = r##"MemorySegment wind = arena.allocate(24);   // out: 3 x f64 (m/s)
MemorySegment drop = arena.allocate(8);    // out: f64 (Pa)

// Both vortices add up here: two blocks east of the plaza, 10 m up
if (disasterSampleWind(world, 120, 10, 0, wind.address()) != 0)
    throw new IllegalStateException("wind: " + abiLastErrorCode());
System.out.printf("wind %.2f %.2f %.2f m/s%n",
        wind.get(ValueLayout.JAVA_DOUBLE, 0),
        wind.get(ValueLayout.JAVA_DOUBLE, 8),
        wind.get(ValueLayout.JAVA_DOUBLE, 16));

// The summed cyclostrophic core deficit at the same point, in Pa
if (disasterSamplePressureDrop(world, 120, 10, 0, 1.225, drop.address()) != 0)
    throw new IllegalStateException("pressure: " + abiLastErrorCode());
System.out.printf("pressure deficit %.1f Pa%n", drop.get(ValueLayout.JAVA_DOUBLE, 0));"##;

const WX_ALL: &str = r##"// Weather sandbox: one town scene, three disaster sources, 600 steps of 1/60 s.
public static void main(String[] args) {
    System.load(args[0]);                                  // libmps.so / mps.dll / libmps.dylib

    long world = worldCreate(0, -9.81, 0);

    // Ground slab, 400 x 400 m, top face at y = 0
    long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(rigidBodyBuilderCreate(1)));
    worldInsertColliderWithParent(world,
            colliderBuilderBuild(colliderBuilderCreateObb(0, -0.5, 0, 200, 0.5, 200, 0, 0, 0, 1)),
            ground);

    // 24 dynamic crates on the plaza
    long[] crates = new long[24];
    for (int i = 0; i < 24; i++) {
        long builder = rigidBodyBuilderCreate(0);
        rigidBodyBuilderSetTranslation(builder,
                -60.0 + (i % 6) * 24.0, 0.6, -40.0 + (i / 6) * 20.0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreateObb(0, 0, 0, 0.5, 0.6, 0.5, 0, 0, 0, 1)),
                body);
        crates[i] = body;
    }

    try (Arena arena = Arena.ofConfined()) {
        MemorySegment outId      = arena.allocate(4);
        MemorySegment outBodies  = arena.allocate(4);
        MemorySegment outImpacts = arena.allocate(4);
        MemorySegment pose       = arena.allocate(24);
        MemorySegment vel        = arena.allocate(24);
        MemorySegment wind       = arena.allocate(24);
        MemorySegment drop       = arena.allocate(8);

        // 1) Typhoon 30 km east, drifting west-southwest; 0 0 0 takes the model defaults
        if (disasterAddTyphoon(world, 30_000, 0, 0, 45.0, 30_000.0,
                -8.0, 0, -3.0, 1.0, 0, 0, 0, outId.address()) != 0)
            throw new IllegalStateException("typhoon: " + abiLastErrorCode());
        long typhoonId = outId.get(ValueLayout.JAVA_INT, 0);

        // 2) Tornado downtown, 80 m/s at the 60 m core edge, 1.5 km funnel moving east
        if (disasterAddTornado(world, 0, 0, 0, 80.0, 60.0, 1_500.0,
                4.0, 0, 0, 1.0, 0.35, outId.address()) != 0)
            throw new IllegalStateException("tornado: " + abiLastErrorCode());
        long tornadoId = outId.get(ValueLayout.JAVA_INT, 0);

        // 3) Hail over the plaza: 150 m disc, 400 expected impacts per m2 per second, 1 cm stones
        if (disasterAddHail(world, 0, 0, 0, 150.0, 400.0, 0.01, outId.address()) != 0)
            throw new IllegalStateException("hail: " + abiLastErrorCode());
        long hailId = outId.get(ValueLayout.JAVA_INT, 0);

        // The field before any step: both vortices summed, at 10 m above the ground
        if (disasterSampleWind(world, 120, 10, 0, wind.address()) != 0)
            throw new IllegalStateException("wind: " + abiLastErrorCode());
        System.out.printf("wind %.2f %.2f %.2f m/s%n",
                wind.get(ValueLayout.JAVA_DOUBLE, 0),
                wind.get(ValueLayout.JAVA_DOUBLE, 8),
                wind.get(ValueLayout.JAVA_DOUBLE, 16));

        double dt = 1.0 / 60.0;
        for (int f = 0; f < 600; f++) {
            if (disasterAdvance(world, dt) != 0)
                throw new IllegalStateException("advance: " + abiLastErrorCode());
            if (disasterApplyForces(world, 1.225, 1.0, 2.5, dt, 1,
                    outBodies.address(), outImpacts.address()) != 0)
                throw new IllegalStateException("apply: " + abiLastErrorCode());
            worldStep(world, dt);

            if (f % 60 == 0) {
                rigidBodyGetTranslationOut(world, crates[0], pose.address());
                rigidBodyGetLinvelOut(world, crates[0], vel.address());
                System.out.printf("t=%5.1f s bodies=%2d impacts=%4d crate0 y=%.3f m vy=%.3f m/s%n",
                        f * dt,
                        outBodies.get(ValueLayout.JAVA_INT, 0),
                        outImpacts.get(ValueLayout.JAVA_INT, 0),
                        pose.get(ValueLayout.JAVA_DOUBLE, 8),
                        vel.get(ValueLayout.JAVA_DOUBLE, 8));
            }
        }

        // Tear down in reverse order; disasterRemove reports a stale id with ERR_NOT_FOUND
        if (disasterRemove(world, hailId) != 0) throw new IllegalStateException("hail id");
        if (disasterRemove(world, tornadoId) != 0) throw new IllegalStateException("tornado id");
        if (disasterRemove(world, typhoonId) != 0) throw new IllegalStateException("typhoon id");
    } finally {
        worldDestroy(world);
    }
}"##;

const WX_ALL_C: &str = r##"/* weather.c -- one town under three sources: a typhoon, a tornado and hail.
   Build: cc weather.c -I crates/mps-core/include -L target/release -lmps -lm */
#include <stdint.h>
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    RigidBodyHandleRaw crates[24];
    uint32_t typhoon_id = 0, tornado_id = 0, hail_id = 0;
    uint32_t wind_bodies = 0, impacts = 0;
    struct Vec3 wind, pose, vel;
    double dt = 1.0 / 60.0;

    if (world == NULL) goto fail;

    /* Ground slab, 400 x 400 m, top face at y = 0. */
    RigidBodyHandleRaw ground =
        world_insert_rigid_body(world, rigid_body_builder_build(rigid_body_builder_create(1)));
    struct Obb slab = { { 0.0, -0.5, 0.0 }, { 200.0, 0.5, 200.0 }, { 0.0, 0.0, 0.0, 1.0 } };
    world_insert_collider_with_parent(
        world, collider_builder_build(collider_builder_create_obb(slab)), ground);

    /* 24 dynamic crates on the plaza. */
    for (int i = 0; i < 24; i++) {
        struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(0);
        rigid_body_builder_set_translation(builder,
            (struct Vec3){ -60.0 + (i % 6) * 24.0, 0.6, -40.0 + (i / 6) * 20.0 });
        crates[i] = world_insert_rigid_body(world, rigid_body_builder_build(builder));
        struct Obb box = { { 0.0, 0.0, 0.0 }, { 0.5, 0.6, 0.5 }, { 0.0, 0.0, 0.0, 1.0 } };
        world_insert_collider_with_parent(
            world, collider_builder_build(collider_builder_create_obb(box)), crates[i]);
    }

    /* 1) Typhoon 30 km east, 45 m/s at the 30 km radius of maximum wind,
       drifting west-southwest; 0 0 0 takes the model defaults. */
    if (disaster_add_typhoon(world, (struct Vec3){ 30000.0, 0.0, 0.0 }, 45.0, 30000.0,
                             (struct Vec3){ -8.0, 0.0, -3.0 }, 1.0,
                             0.0, 0.0, 0.0, &typhoon_id) != ERR_OK)
        goto fail;

    /* 2) Tornado downtown: 80 m/s at the 60 m core edge, a 1.5 km funnel. */
    if (disaster_add_tornado(world, (struct Vec3){ 0.0, 0.0, 0.0 }, 80.0, 60.0, 1500.0,
                             (struct Vec3){ 4.0, 0.0, 0.0 }, 1.0, 0.35, &tornado_id) != ERR_OK)
        goto fail;

    /* 3) Hail over the plaza: a 150 m disc, 400 impacts per m2 per second, 1 cm stones. */
    if (disaster_add_hail(world, (struct Vec3){ 0.0, 0.0, 0.0 },
                          150.0, 400.0, 0.01, &hail_id) != ERR_OK)
        goto fail;

    /* The field before any step: both vortices summed, 10 m above the ground. */
    if (disaster_sample_wind(world, (struct Vec3){ 120.0, 10.0, 0.0 }, &wind) != ERR_OK)
        goto fail;
    printf("wind %.2f %.2f %.2f m/s\n", wind.x, wind.y, wind.z);

    for (int f = 0; f < 600; f++) {
        if (disaster_advance(world, dt) != ERR_OK) goto fail;
        if (disaster_apply_forces(world, 1.225, 1.0, 2.5, dt, Bool_TRUE,
                                  &wind_bodies, &impacts) != ERR_OK)
            goto fail;
        world_step(world, dt);

        if (f % 60 == 0) {
            rigid_body_get_translation_out(world, crates[0], &pose);
            rigid_body_get_linvel_out(world, crates[0], &vel);
            printf("t=%5.1f s bodies=%2u impacts=%4u crate0 y=%.3f m vy=%.3f m/s\n",
                   f * dt, wind_bodies, impacts, pose.y, vel.y);
        }
    }

    /* Tear down in reverse order; a stale id answers ERR_NOT_FOUND. */
    if (disaster_remove(world, hail_id) != ERR_OK) goto fail;
    if (disaster_remove(world, tornado_id) != ERR_OK) goto fail;
    if (disaster_remove(world, typhoon_id) != ERR_OK) goto fail;

    world_destroy(world);
    return 0;

fail:
    fprintf(stderr, "weather: %s\n", last_error_message());
    if (world != NULL) world_destroy(world);
    return 1;
}"##;

const WX_ALL_FFM: &str = r##"// WeatherFfm.java -- the same sandbox through java.lang.foreign: three sources,
// 600 steps, and every entry by its C symbol name.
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

public final class WeatherFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    private static final MemoryLayout QUAT = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE);
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);
    // struct Obb { Vec3 center; Vec3 half_extents; Quat rotation; }
    private static final MemoryLayout OBB  = MemoryLayout.structLayout(VEC3, VEC3, QUAT);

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
        o.set(C_DOUBLE, 72, 1.0);   // Quat.w: the identity rotation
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
                    FunctionDescriptor.of(ADDRESS, JAVA_INT));                 // uint32_t status
            MethodHandle bodyMove    = down(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle bodyBuild   = down(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle bodyInsert  = down(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle obbCreate   = down(lib, "collider_builder_create_obb",
                    FunctionDescriptor.of(ADDRESS, OBB));                      // struct by value in
            MethodHandle colliderBuild = down(lib, "collider_builder_build",
                    FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle colliderInsert = down(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));

            // Every source returns the C error code as one byte, and writes its id
            // through a u32 out pointer; the Java wrappers turn both into ints.
            MethodHandle typhoon = down(lib, "disaster_add_typhoon",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, C_DOUBLE, C_DOUBLE,
                            VEC3, C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle tornado = down(lib, "disaster_add_tornado",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, C_DOUBLE, C_DOUBLE,
                            C_DOUBLE, VEC3, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle hail = down(lib, "disaster_add_hail",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, ADDRESS));
            MethodHandle sampleWind = down(lib, "disaster_sample_wind",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, VEC3, ADDRESS));
            MethodHandle advance = down(lib, "disaster_advance",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, C_DOUBLE));
            MethodHandle apply = down(lib, "disaster_apply_forces",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS,
                            C_DOUBLE, C_DOUBLE, C_DOUBLE, C_DOUBLE,
                            BOOL, ADDRESS, ADDRESS));                          // struct Bool by value
            MethodHandle remove = down(lib, "disaster_remove",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle readPose = down(lib, "rigid_body_get_translation_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle readVel = down(lib, "rigid_body_get_linvel_out",
                    FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG, ADDRESS));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec(arena, 0.0, -9.81, 0.0));
            if (world.address() == 0L) throw new IllegalStateException("world_create refused");
            try {
                // Ground slab, 400 x 400 m, top face at y = 0.
                long ground = (long) bodyInsert.invokeExact(world,
                        (MemorySegment) bodyBuild.invokeExact(
                                (MemorySegment) bodyCreate.invokeExact(1)));   // BodyStatus_Fixed
                colliderInsert.invokeExact(world,
                        (MemorySegment) colliderBuild.invokeExact(
                                (MemorySegment) obbCreate.invokeExact(
                                        obb(arena, 0, -0.5, 0, 200, 0.5, 200))),
                        ground);

                // 24 dynamic crates on the plaza.
                long[] crates = new long[24];
                for (int i = 0; i < 24; i++) {
                    MemorySegment builder = (MemorySegment) bodyCreate.invokeExact(0);
                    bodyMove.invokeExact(builder,
                            vec(arena, -60.0 + (i % 6) * 24.0, 0.6, -40.0 + (i / 6) * 20.0));
                    long body = (long) bodyInsert.invokeExact(world,
                            (MemorySegment) bodyBuild.invokeExact(builder));
                    colliderInsert.invokeExact(world,
                            (MemorySegment) colliderBuild.invokeExact(
                                    (MemorySegment) obbCreate.invokeExact(
                                            obb(arena, 0, 0, 0, 0.5, 0.6, 0.5))),
                            body);
                    crates[i] = body;
                }

                MemorySegment outId      = arena.allocate(4);
                MemorySegment outBodies  = arena.allocate(4);
                MemorySegment outImpacts = arena.allocate(4);
                MemorySegment pose       = arena.allocate(VEC3);
                MemorySegment vel        = arena.allocate(VEC3);
                MemorySegment wind       = arena.allocate(VEC3);
                MemorySegment wake       = arena.allocate(BOOL);   // struct Bool: one byte
                wake.set(JAVA_BYTE, 0, (byte) 1);

                // 1) Typhoon 30 km east, drifting west-southwest; 0 0 0 takes the defaults.
                if ((byte) typhoon.invokeExact(world, vec(arena, 30_000, 0, 0), 45.0, 30_000.0,
                        vec(arena, -8.0, 0, -3.0), 1.0, 0.0, 0.0, 0.0, outId) != 0)
                    throw new IllegalStateException("typhoon");
                int typhoonId = outId.get(JAVA_INT, 0);

                // 2) Tornado downtown, 80 m/s at the 60 m core edge, 1.5 km funnel.
                if ((byte) tornado.invokeExact(world, vec(arena, 0, 0, 0), 80.0, 60.0, 1_500.0,
                        vec(arena, 4.0, 0, 0), 1.0, 0.35, outId) != 0)
                    throw new IllegalStateException("tornado");
                int tornadoId = outId.get(JAVA_INT, 0);

                // 3) Hail over the plaza: 150 m disc, 400 impacts per m2 per second, 1 cm stones.
                if ((byte) hail.invokeExact(world, vec(arena, 0, 0, 0),
                        150.0, 400.0, 0.01, outId) != 0)
                    throw new IllegalStateException("hail");
                int hailId = outId.get(JAVA_INT, 0);

                // The field before any step: both vortices summed, 10 m above the ground.
                if ((byte) sampleWind.invokeExact(world, vec(arena, 120, 10, 0), wind) != 0)
                    throw new IllegalStateException("wind");
                System.out.printf("wind %.2f %.2f %.2f m/s%n",
                        wind.get(C_DOUBLE, 0), wind.get(C_DOUBLE, 8), wind.get(C_DOUBLE, 16));

                double dt = 1.0 / 60.0;
                for (int f = 0; f < 600; f++) {
                    if ((byte) advance.invokeExact(world, dt) != 0)
                        throw new IllegalStateException("advance");
                    if ((byte) apply.invokeExact(world, 1.225, 1.0, 2.5, dt, wake,
                            outBodies, outImpacts) != 0)
                        throw new IllegalStateException("apply");
                    worldStep.invokeExact(world, dt);

                    if (f % 60 == 0) {
                        readPose.invokeExact(world, crates[0], pose);
                        readVel.invokeExact(world, crates[0], vel);
                        System.out.printf("t=%5.1f s bodies=%2d impacts=%4d crate0 y=%.3f m vy=%.3f m/s%n",
                                f * dt,
                                outBodies.get(JAVA_INT, 0),
                                outImpacts.get(JAVA_INT, 0),
                                pose.get(C_DOUBLE, 8),
                                vel.get(C_DOUBLE, 8));
                    }
                }

                // Tear down in reverse order; a stale id answers ERR_NOT_FOUND.
                if ((byte) remove.invokeExact(world, hailId) != 0) throw new IllegalStateException("hail id");
                if ((byte) remove.invokeExact(world, tornadoId) != 0) throw new IllegalStateException("tornado id");
                if ((byte) remove.invokeExact(world, typhoonId) != 0) throw new IllegalStateException("typhoon id");
            } finally {
                worldDestroy.invokeExact(world);
            }
        }
    }
}"##;

const WX_ALL_RUST: &str = r##"// weather.rs -- the same sandbox on the public C ABI: `#[repr(C)]` mirrors of
// the header's value types and `unsafe extern "C"` declarations of its exports.
use std::ffi::{c_char, c_void, CStr};

const DT: f64 = 1.0 / 60.0;

/// struct Vec3 { double x, y, z; }
#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

/// struct Quat { double i, j, k, w; }
#[repr(C)]
#[derive(Clone, Copy)]
struct Quat { i: f64, j: f64, k: f64, w: f64 }

/// struct Obb { Vec3 center; Vec3 half_extents; Quat rotation; }
#[repr(C)]
#[derive(Clone, Copy)]
struct Obb { center: Vec3, half_extents: Vec3, rotation: Quat }

/// struct Bool { uint8_t _0; } -- one byte, passed and returned by value.
#[repr(C)]
struct Bool { _0: u8 }

const BOOL_TRUE: Bool = Bool { _0: 1 };

unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut c_void;
    fn world_destroy(world: *mut c_void);
    fn world_step(world: *mut c_void, delta_seconds: f64);

    fn rigid_body_builder_create(status: u32) -> *mut c_void;
    fn rigid_body_builder_set_translation(builder: *mut c_void, translation: Vec3);
    fn rigid_body_builder_build(builder: *mut c_void) -> *mut c_void;
    fn world_insert_rigid_body(world: *mut c_void, body: *mut c_void) -> u64;
    fn collider_builder_create_obb(obb: Obb) -> *mut c_void;
    fn collider_builder_build(builder: *mut c_void) -> *mut c_void;
    fn world_insert_collider_with_parent(
        world: *mut c_void,
        collider: *mut c_void,
        parent: u64,
    ) -> u64;

    fn disaster_add_typhoon(
        world: *mut c_void,
        center: Vec3,
        max_wind: f64,
        radius_max_wind: f64,
        translation: Vec3,
        spin: f64,
        inflow_fraction: f64,
        height_exponent: f64,
        reference_height: f64,
        out_id: *mut u32,
    ) -> u8;
    fn disaster_add_tornado(
        world: *mut c_void,
        base: Vec3,
        max_wind: f64,
        core_radius: f64,
        top_height: f64,
        translation: Vec3,
        spin: f64,
        updraft_fraction: f64,
        out_id: *mut u32,
    ) -> u8;
    fn disaster_add_hail(
        world: *mut c_void,
        center: Vec3,
        radius: f64,
        intensity: f64,
        hail_radius: f64,
        out_id: *mut u32,
    ) -> u8;
    fn disaster_sample_wind(world: *mut c_void, point: Vec3, out_wind: *mut Vec3) -> u8;
    fn disaster_advance(world: *mut c_void, dt: f64) -> u8;
    fn disaster_apply_forces(
        world: *mut c_void,
        air_density: f64,
        drag_coefficient: f64,
        reference_area: f64,
        dt: f64,
        wake_up: Bool,
        out_body_count: *mut u32,
        out_impact_count: *mut u32,
    ) -> u8;
    fn disaster_remove(world: *mut c_void, id: u32) -> u8;

    fn rigid_body_get_translation_out(world: *mut c_void, body: u64, out: *mut Vec3);
    fn rigid_body_get_linvel_out(world: *mut c_void, body: u64, out: *mut Vec3);
    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;
}

/// The C ABI reports failure through the thread-local error slot, never a panic.
fn fail(context: &str) -> ! {
    let code = unsafe { last_error_code() };
    let message = unsafe { CStr::from_ptr(last_error_message()) };
    panic!("{context}: {} (code {code})", message.to_string_lossy());
}

fn main() {
    unsafe {
        let world = world_create(Vec3 { x: 0.0, y: -9.81, z: 0.0 });
        if world.is_null() {
            fail("world_create");
        }

        // Ground slab, 400 x 400 m, top face at y = 0.
        let ground = world_insert_rigid_body(
            world,
            rigid_body_builder_build(rigid_body_builder_create(1)), // BodyStatus_Fixed
        );
        let slab = Obb {
            center: Vec3 { x: 0.0, y: -0.5, z: 0.0 },
            half_extents: Vec3 { x: 200.0, y: 0.5, z: 200.0 },
            rotation: Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 },
        };
        world_insert_collider_with_parent(
            world,
            collider_builder_build(collider_builder_create_obb(slab)),
            ground,
        );

        // 24 dynamic crates on the plaza.
        let mut crates = [0u64; 24];
        for i in 0..24 {
            let builder = rigid_body_builder_create(0); // BodyStatus_Dynamic
            rigid_body_builder_set_translation(
                builder,
                Vec3 {
                    x: -60.0 + (i % 6) as f64 * 24.0,
                    y: 0.6,
                    z: -40.0 + (i / 6) as f64 * 20.0,
                },
            );
            crates[i] = world_insert_rigid_body(world, rigid_body_builder_build(builder));
            let box_ = Obb {
                center: Vec3 { x: 0.0, y: 0.0, z: 0.0 },
                half_extents: Vec3 { x: 0.5, y: 0.6, z: 0.5 },
                rotation: Quat { i: 0.0, j: 0.0, k: 0.0, w: 1.0 },
            };
            world_insert_collider_with_parent(
                world,
                collider_builder_build(collider_builder_create_obb(box_)),
                crates[i],
            );
        }

        let mut typhoon_id = 0u32;
        let mut tornado_id = 0u32;
        let mut hail_id = 0u32;

        // 1) Typhoon 30 km east, drifting west-southwest; 0 0 0 takes the defaults.
        if disaster_add_typhoon(
            world,
            Vec3 { x: 30_000.0, y: 0.0, z: 0.0 },
            45.0,
            30_000.0,
            Vec3 { x: -8.0, y: 0.0, z: -3.0 },
            1.0,
            0.0,
            0.0,
            0.0,
            &mut typhoon_id,
        ) != 0
        {
            fail("typhoon");
        }

        // 2) Tornado downtown, 80 m/s at the 60 m core edge, 1.5 km funnel.
        if disaster_add_tornado(
            world,
            Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            80.0,
            60.0,
            1_500.0,
            Vec3 { x: 4.0, y: 0.0, z: 0.0 },
            1.0,
            0.35,
            &mut tornado_id,
        ) != 0
        {
            fail("tornado");
        }

        // 3) Hail over the plaza: 150 m disc, 400 impacts per m2 per second, 1 cm stones.
        if disaster_add_hail(
            world,
            Vec3 { x: 0.0, y: 0.0, z: 0.0 },
            150.0,
            400.0,
            0.01,
            &mut hail_id,
        ) != 0
        {
            fail("hail");
        }

        // The field before any step: both vortices summed, 10 m above the ground.
        let mut wind = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        if disaster_sample_wind(world, Vec3 { x: 120.0, y: 10.0, z: 0.0 }, &mut wind) != 0 {
            fail("wind");
        }
        println!("wind {:.2} {:.2} {:.2} m/s", wind.x, wind.y, wind.z);

        let mut wind_bodies = 0u32;
        let mut impacts = 0u32;
        for f in 0..600 {
            if disaster_advance(world, DT) != 0 {
                fail("advance");
            }
            if disaster_apply_forces(
                world,
                1.225,
                1.0,
                2.5,
                DT,
                BOOL_TRUE,
                &mut wind_bodies,
                &mut impacts,
            ) != 0
            {
                fail("apply");
            }
            world_step(world, DT);

            if f % 60 == 0 {
                let mut pose = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
                let mut vel = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
                rigid_body_get_translation_out(world, crates[0], &mut pose);
                rigid_body_get_linvel_out(world, crates[0], &mut vel);
                println!(
                    "t={:5.1} s bodies={wind_bodies:2} impacts={impacts:4} \
                     crate0 y={:.3} m vy={:.3} m/s",
                    f as f64 * DT, pose.y, vel.y
                );
            }
        }

        // Tear down in reverse order; a stale id answers ERR_NOT_FOUND.
        if disaster_remove(world, hail_id) != 0 {
            fail("hail id");
        }
        if disaster_remove(world, tornado_id) != 0 {
            fail("tornado id");
        }
        if disaster_remove(world, typhoon_id) != 0 {
            fail("typhoon id");
        }

        world_destroy(world);
    }
}"##;

/// Weather tutorial — a town scene driven by a typhoon, a tornado and a
/// hailstorm at the same time.
///
/// Prose lives in `i18n/locales/*.ftl` (`wx-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline.
pub fn WeatherTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-weather", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("wx-tag") } }
                h1 { class: "page-title", { t!("wx-title") } }
                p { class: "page-desc", { t!("wx-desc") } }
            }
            div { class: "page-index", "T·35" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("wx-intro") } }
        }

        // ── 1. The scene and its three sources ──────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s1-title") } }
            p { class: "p-lead", { t!("wx-s1-p1") } }
            div { class: "code-block",
                pre { code { { WX_ADD } } }
            }
            p { class: "p-muted", { t!("wx-s1-p2") } }
        }

        // ── 2. What each parameter does ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s2-title") } }
            p { class: "p-lead", { t!("wx-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("wx-s2-t-h1") } }
                        th { { t!("wx-s2-t-h2") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("wx-s2-t-r1c1") } }
                            td { { t!("wx-s2-t-r1c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r2c1") } }
                            td { { t!("wx-s2-t-r2c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r3c1") } }
                            td { { t!("wx-s2-t-r3c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r4c1") } }
                            td { { t!("wx-s2-t-r4c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r5c1") } }
                            td { { t!("wx-s2-t-r5c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r6c1") } }
                            td { { t!("wx-s2-t-r6c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r7c1") } }
                            td { { t!("wx-s2-t-r7c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r8c1") } }
                            td { { t!("wx-s2-t-r8c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r9c1") } }
                            td { { t!("wx-s2-t-r9c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r10c1") } }
                            td { { t!("wx-s2-t-r10c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r11c1") } }
                            td { { t!("wx-s2-t-r11c2") } }
                        }
                        tr {
                            td { { t!("wx-s2-t-r12c1") } }
                            td { { t!("wx-s2-t-r12c2") } }
                        }
                    }
                }
            }
            p { class: "p-muted", { t!("wx-s2-p2") } }
        }

        // ── 3. Stepping, counters and body state ────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s3-title") } }
            p { class: "p-lead", { t!("wx-s3-p1") } }
            div { class: "code-block",
                pre { code { { WX_STEP } } }
            }
            p { class: "p-muted", { t!("wx-s3-p2") } }
            div { class: "callout-note",
                p { { t!("wx-s3-p3") } }
            }
            p { class: "p-muted", { t!("wx-s3-p4") } }
            p { class: "p-muted", { t!("wx-s3-p5") } }
        }

        // ── 4. Sampling the field at a point ────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s4-title") } }
            p { class: "p-lead", { t!("wx-s4-p1") } }
            div { class: "code-block",
                pre { code { { WX_SAMPLE } } }
            }
            p { class: "p-muted", { t!("wx-s4-p2") } }
            p { class: "p-muted", { t!("wx-s4-p3") } }
        }

        // ── 5. The complete sandbox ─────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("wx-s5-title") } }
            p { class: "p-lead", { t!("wx-s5-p1") } }
            // Four frames: the C ABI is the reference, the JNI and FFM hosts
            // reach the same exports, and the Rust host links them directly.
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { WX_ALL_C } } }
                pre { "data-lang": "jni", code { { WX_ALL } } }
                pre { "data-lang": "ffm", code { { WX_ALL_FFM } } }
                pre { "data-lang": "rust", code { { WX_ALL_RUST } } }
            }
            p { class: "p-muted", { t!("wx-s5-p2") } }
        }

        }
    }
}
