use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so the braces in a Java
// class body would start an interpolation. Interpolating the constant as an
// expression renders the text verbatim.
//
// Every C name below is in the generated header (grep hair_ in
// crates/mps-core/include/rigid_body.h); every Java name is a JNI entry in
// crates/mps-jni/src/rapier/{lifecycle,state}/hair.rs.

const HR_S1_CREATE: &str = r##"// hair_create.c -- 200 descriptors, 96 bytes each, then one create call.
#include "rigid_body.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#define STRANDS  200
#define SEGMENTS  16
#define GOLDEN    2.399963229728653      /* 180 * (3 - sqrt 5) degrees, in radians */

static struct Vec3 v3(double x, double y, double z) {
    struct Vec3 v = { x, y, z };
    return v;
}

/* Equal-area roots over a 70-degree scalp cap; the growth direction points
 * away from the skull with a downward bias, so a strand starts hanging. */
static void scalp_strand(struct HairStrandDesc *d, uint32_t i, double head_radius) {
    double t  = (i + 0.5) / (double)STRANDS;
    double ct = 1.0 - t * (1.0 - cos(1.22));
    double st = sqrt(1.0 - ct * ct);
    double a  = i * GOLDEN;
    double nx = st * cos(a), ny = ct, nz = st * sin(a);
    double dx = nx * 0.45, dy = ny * 0.45 - 1.0, dz = nz * 0.45;
    double dl = sqrt(dx * dx + dy * dy + dz * dz);

    d->root_local     = v3(nx * head_radius, ny * head_radius, nz * head_radius);
    d->direction      = v3(dx / dl, dy / dl, dz / dl);  /* normalized again in build */
    d->segment_count  = SEGMENTS;                       /* 1..=64 */
    d->length         = 0.30;                           /* metres, > 0 */
    d->segment_radius = 0.004;                          /* metres, > 0 */
    d->stiffness      = 0.0;                            /* 0 -> fallback k = 1e3 */
    d->damping        = 0.05;
    d->density        = 1300.0;                         /* keratin, kg/m^3 */
}

static uint32_t create_hair(struct WorldHandle *world, RigidBodyHandleRaw head) {
    struct HairStrandDesc strands[STRANDS];              /* 200 * 96 = 19,200 B */
    for (uint32_t i = 0; i < STRANDS; i++)
        scalp_strand(&strands[i], i, 0.11);

    uint32_t id = hair_system_create(world, head, strands, STRANDS);
    if (id == UINT32_MAX) {                              /* the only failure value */
        fprintf(stderr, "hair_system_create: %u\n", last_error_code());
        return UINT32_MAX;
    }
    return id;                                           /* ids start at 0, never reused */
}"##;

const HR_S2_BUILD: &str = r##"// hair_build.c -- build turns the descriptors into soft bodies, exactly once.
if (hair_system_build(world, hair)._0 == 0) {            /* Bool is a one-byte struct */
    fprintf(stderr, "hair_system_build: %u\n", last_error_code());
    return 1;                                            /* 5 = already built */
}

/* What one strand became, for 16 segments over 0.30 m at radius 4 mm:
 *   particles  17          one root plus one per segment
 *   edges      16          one spring between consecutive particles
 *   segment    0.01875 m   length / segment_count
 *   node mass  1300 * PI * 0.004^2 * 0.01875 kg
 *   root       particle 0, bound to the head body
 *   collision  none: no proxy colliders, no self or cross collision
 */"##;

const HR_S4_ENV: &str = r##"// hair_env.c -- one wind vector and one gravity scale reach every strand.
if (hair_system_set_wind(world, hair, v3(4.0, 0.0, 1.5))._0 == 0)
    return 1;                                   /* 2 = a non-finite component */

/* Styling pass: gravity off, so the strands hold the pose they were built in
 * while the wind pushes them sideways. */
if (hair_system_set_gravity_scale(world, hair, 0.0)._0 == 0)
    return 1;                                   /* 2 = negative or non-finite */

for (int frame = 0; frame < 120; frame++)
    world_step(world, 1.0 / 60.0);              /* dt must be in (0, 1] */

/* Falling pass: gravity is the world gravity again, 9.81 m/s^2 down. */
if (hair_system_set_gravity_scale(world, hair, 1.0)._0 == 0)
    return 1;

for (int frame = 0; frame < 240; frame++)
    world_step(world, 1.0 / 60.0);"##;

const HR_S5_READ: &str = r##"// Java read-back: one soft-body id per strand, then the particle buffer.
int soft = hairSystemStrandSoftBody(world, hairId, strand);   // < 0 = error
if (soft < 0)
    throw new IllegalStateException("strand " + strand + ": " + abiLastErrorCode());

// A strand is segment_count + 1 particles, so one buffer covers every strand.
int n = SEGMENTS + 1;
if (softBodyReadParticles(world, soft, pos.address(), 0L, n) != n)
    throw new IllegalStateException("readParticles: " + abiLastErrorCode());

// Particle 0 sits on the scalp, particle n - 1 is the tip.
double tipY = pos.get(ValueLayout.JAVA_DOUBLE, 24L * (n - 1) + 8);"##;

const HR_MAIN_C: &str = r##"// hair.c -- 200 strands on a fixed head: styled with gravity off, then dropped.
#include "rigid_body.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#define STRANDS  200
#define SEGMENTS  16
#define HEAD_R    0.11
#define HEAD_Y    1.6
#define GOLDEN    2.399963229728653

static struct Vec3 v3(double x, double y, double z) {
    struct Vec3 v = { x, y, z };
    return v;
}

static void scalp_strand(struct HairStrandDesc *d, uint32_t i) {
    double t  = (i + 0.5) / (double)STRANDS;
    double ct = 1.0 - t * (1.0 - cos(1.22));
    double st = sqrt(1.0 - ct * ct);
    double a  = i * GOLDEN;
    double nx = st * cos(a), ny = ct, nz = st * sin(a);
    double dx = nx * 0.45, dy = ny * 0.45 - 1.0, dz = nz * 0.45;
    double dl = sqrt(dx * dx + dy * dy + dz * dz);

    d->root_local     = v3(nx * HEAD_R, ny * HEAD_R, nz * HEAD_R);
    d->direction      = v3(dx / dl, dy / dl, dz / dl);
    d->segment_count  = SEGMENTS;
    d->length         = 0.30;
    d->segment_radius = 0.004;
    d->stiffness      = 0.0;
    d->damping        = 0.05;
    d->density        = 1300.0;
}

static double mean_tip_y(struct WorldHandle *world, uint32_t hair) {
    struct Vec3 pos[SEGMENTS + 1];
    double sum = 0.0;
    for (uint32_t s = 0; s < STRANDS; s++) {
        uint32_t soft = hair_system_strand_soft_body(world, hair, s);
        if (soft == UINT32_MAX) return -1.0;
        if (soft_body_read_particles(world, soft, pos, NULL, SEGMENTS + 1) != SEGMENTS + 1)
            return -1.0;
        sum += pos[SEGMENTS].y;                            /* the tip */
    }
    return sum / STRANDS;
}

int main(void) {
    struct WorldHandle *world = world_create(v3(0.0, -9.81, 0.0));

    /* The head: a fixed body plus its sphere collider. The hair follows the
     * body pose, not this collider. */
    struct RigidBodyBuilderHandle *hb = rigid_body_builder_create(BodyStatus_Fixed);
    rigid_body_builder_set_translation(hb, v3(0.0, HEAD_Y, 0.0));
    RigidBodyHandleRaw head = world_insert_rigid_body(world, rigid_body_builder_build(hb));
    struct Sphere skull = { v3(0.0, 0.0, 0.0), HEAD_R };
    world_insert_collider_with_parent(world,
        collider_builder_build(collider_builder_create_sphere(skull)), head);

    struct HairStrandDesc strands[STRANDS];
    for (uint32_t i = 0; i < STRANDS; i++) scalp_strand(&strands[i], i);

    uint32_t hair = hair_system_create(world, head, strands, STRANDS);
    if (hair == UINT32_MAX) return 1;
    if (hair_system_build(world, hair)._0 == 0) return 1;

    if (hair_system_set_wind(world, hair, v3(4.0, 0.0, 1.5))._0 == 0) return 1;
    if (hair_system_set_gravity_scale(world, hair, 0.0)._0 == 0) return 1;

    for (int f = 0; f < 120; f++) world_step(world, 1.0 / 60.0);
    double styled = mean_tip_y(world, hair);
    if (styled < 0.0) return 1;                            /* a strand read failed */

    if (hair_system_set_gravity_scale(world, hair, 1.0)._0 == 0) return 1;
    for (int f = 0; f < 240; f++) world_step(world, 1.0 / 60.0);
    double fallen = mean_tip_y(world, hair);
    if (fallen < 0.0) return 1;

    printf("mean tip y: styled %.3f m, falling %.3f m\n", styled, fallen);

    hair_system_remove(world, hair);                       /* all 200 strands go */
    world_destroy(world);
    return 0;
}"##;

const HR_MAIN_JNI: &str = r##"// Hair.java -- the same scene through the JNI surface.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class Hair {
    private static final int    STRANDS    = 200;
    private static final int    SEGMENTS   = 16;
    private static final int    FIXED      = 1;        // BodyStatus_Fixed
    private static final double HEAD_R     = 0.11;
    private static final double HEAD_Y     = 1.6;
    private static final double GOLDEN     = 2.399963229728653;
    private static final long   DESC_BYTES = 96L;      // HairStrandDesc

    public static void main(String[] args) {
        System.load(args[0]);                          // libmps.so / mps.dll / libmps.dylib

        try (Arena arena = Arena.ofConfined()) {
            long world = worldCreate(0.0, -9.81, 0.0);

            long headBuilder = rigidBodyBuilderCreate(FIXED);
            rigidBodyBuilderSetTranslation(headBuilder, 0.0, HEAD_Y, 0.0);
            long head = worldInsertRigidBody(world, rigidBodyBuilderBuild(headBuilder));
            worldInsertColliderWithParent(world,
                    colliderBuilderBuild(colliderBuilderCreateSphere(0, 0, 0, HEAD_R)), head);

            MemorySegment strands = arena.allocate(DESC_BYTES * STRANDS, 8);
            for (int i = 0; i < STRANDS; i++) {
                long b = DESC_BYTES * i;
                double t  = (i + 0.5) / (double) STRANDS;
                double ct = 1.0 - t * (1.0 - Math.cos(1.22));
                double st = Math.sqrt(1.0 - ct * ct);
                double a  = i * GOLDEN;
                double nx = st * Math.cos(a), ny = ct, nz = st * Math.sin(a);
                double dx = nx * 0.45, dy = ny * 0.45 - 1.0, dz = nz * 0.45;
                double dl = Math.sqrt(dx * dx + dy * dy + dz * dz);

                strands.set(ValueLayout.JAVA_DOUBLE, b,      nx * HEAD_R);
                strands.set(ValueLayout.JAVA_DOUBLE, b + 8,  ny * HEAD_R);
                strands.set(ValueLayout.JAVA_DOUBLE, b + 16, nz * HEAD_R);
                strands.set(ValueLayout.JAVA_DOUBLE, b + 24, dx / dl);
                strands.set(ValueLayout.JAVA_DOUBLE, b + 32, dy / dl);
                strands.set(ValueLayout.JAVA_DOUBLE, b + 40, dz / dl);
                strands.set(ValueLayout.JAVA_INT,    b + 48, SEGMENTS);
                strands.set(ValueLayout.JAVA_DOUBLE, b + 56, 0.30);     // length
                strands.set(ValueLayout.JAVA_DOUBLE, b + 64, 0.004);    // segment radius
                strands.set(ValueLayout.JAVA_DOUBLE, b + 72, 0.0);      // stiffness 0 -> 1e3
                strands.set(ValueLayout.JAVA_DOUBLE, b + 80, 0.05);     // damping
                strands.set(ValueLayout.JAVA_DOUBLE, b + 88, 1300.0);   // density
            }

            long created = hairSystemCreate(world, head, strands.address(), STRANDS);
            if (created == 0xFFFFFFFFL)                // u32::MAX, widened to a long
                throw new IllegalStateException("create: " + abiLastErrorCode());
            // The JNI entry routes the id through the handle helper, which maps
            // 0 to -1, so an id of 0 arrives as -1 here. It is not a failure:
            // the error slot is still clear.
            int hair = created == -1L ? 0 : (int) created;

            if (!hairSystemBuild(world, hair))
                throw new IllegalStateException("build: " + abiLastErrorCode());

            if (!hairSystemSetWind(world, hair, 4.0, 0.0, 1.5))    // m/s^2
                throw new IllegalStateException("wind: " + abiLastErrorCode());
            if (!hairSystemSetGravityScale(world, hair, 0.0))      // styling
                throw new IllegalStateException("gravity: " + abiLastErrorCode());
            step(world, 120);
            double styled = meanTipY(world, hair, arena);

            if (!hairSystemSetGravityScale(world, hair, 1.0))      // falling
                throw new IllegalStateException("gravity: " + abiLastErrorCode());
            step(world, 240);
            double fallen = meanTipY(world, hair, arena);

            System.out.printf("mean tip y: styled %.3f m, falling %.3f m%n", styled, fallen);

            if (!hairSystemRemove(world, hair))
                throw new IllegalStateException("remove: " + abiLastErrorCode());
            worldDestroy(world);
        }
    }

    private static void step(long world, int frames) {
        for (int f = 0; f < frames; f++) {
            worldStep(world, 1.0 / 60.0);
            if (abiLastErrorCode() != 0)
                throw new IllegalStateException("step " + f + ": " + abiLastErrorCode());
        }
    }

    private static double meanTipY(long world, int hair, Arena arena) {
        MemorySegment pos = arena.allocate(24L * (SEGMENTS + 1), 8);   // Vec3 = 3 x f64
        double sum = 0.0;
        for (int s = 0; s < STRANDS; s++) {
            int soft = hairSystemStrandSoftBody(world, hair, s);
            if (soft < 0)
                throw new IllegalStateException("strand " + s + ": " + abiLastErrorCode());
            if (softBodyReadParticles(world, soft, pos.address(), 0L, SEGMENTS + 1) != SEGMENTS + 1)
                throw new IllegalStateException("readParticles: " + abiLastErrorCode());
            sum += pos.get(ValueLayout.JAVA_DOUBLE, 24L * SEGMENTS + 8);   // tip y
        }
        return sum / STRANDS;
    }
}"##;

const HR_MAIN_FFM: &str = r##"// HairFfm.java -- the same scene through java.lang.foreign, no JNI wrapper.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class HairFfm {
    private static final int    STRANDS  = 200;
    private static final int    SEGMENTS = 16;
    private static final double HEAD_R   = 0.11;
    private static final double HEAD_Y   = 1.6;
    private static final double GOLDEN   = 2.399963229728653;

    private static final Linker LINKER = Linker.nativeLinker();

    // struct Vec3 { double x, y, z; }
    private static final MemoryLayout VEC3 =
            MemoryLayout.structLayout(JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE);
    // struct Bool { uint8_t _0; } -- one byte, alignment 1.
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BOOLEAN);
    // struct Sphere { struct Vec3 center; double radius; }
    private static final MemoryLayout SPHERE = MemoryLayout.structLayout(VEC3, JAVA_DOUBLE);
    // HairStrandDesc: 96 bytes, u32 at 48, padding to the double at 56.
    private static final MemoryLayout STRAND = MemoryLayout.structLayout(
            MemoryLayout.structLayout(JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE).withName("root"),
            MemoryLayout.structLayout(JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE).withName("dir"),
            JAVA_INT.withName("segment_count"),
            MemoryLayout.paddingLayout(4),
            JAVA_DOUBLE.withName("length"),
            JAVA_DOUBLE.withName("segment_radius"),
            JAVA_DOUBLE.withName("stiffness"),
            JAVA_DOUBLE.withName("damping"),
            JAVA_DOUBLE.withName("density"));

    private static MethodHandle h(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    private static MemorySegment vec3(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(JAVA_DOUBLE, 0, x);
        v.set(JAVA_DOUBLE, 8, y);
        v.set(JAVA_DOUBLE, 16, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(args[0], arena);

            MethodHandle supports = h(lib, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            MemorySegment probe = (MemorySegment) supports.invokeExact();
            if (!probe.get(JAVA_BOOLEAN, 0))                // no plain extern C surface here
                throw new IllegalStateException("no FFM surface in " + args[0]);

            MethodHandle worldCreate    = h(lib, "world_create", FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle worldDestroy   = h(lib, "world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            MethodHandle worldStep      = h(lib, "world_step", FunctionDescriptor.ofVoid(ADDRESS, JAVA_DOUBLE));
            MethodHandle bodyCreate     = h(lib, "rigid_body_builder_create", FunctionDescriptor.of(ADDRESS, JAVA_INT));
            MethodHandle bodyTranslate  = h(lib, "rigid_body_builder_set_translation", FunctionDescriptor.ofVoid(ADDRESS, VEC3));
            MethodHandle bodyBuild      = h(lib, "rigid_body_builder_build", FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle bodyInsert     = h(lib, "world_insert_rigid_body", FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle sphereCreate   = h(lib, "collider_builder_create_sphere", FunctionDescriptor.of(ADDRESS, SPHERE));
            MethodHandle colliderBuild  = h(lib, "collider_builder_build", FunctionDescriptor.of(ADDRESS, ADDRESS));
            MethodHandle colliderInsert = h(lib, "world_insert_collider_with_parent", FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_LONG));
            MethodHandle hairCreate     = h(lib, "hair_system_create", FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS, JAVA_INT));
            MethodHandle hairBuild      = h(lib, "hair_system_build", FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT));
            MethodHandle hairWind       = h(lib, "hair_system_set_wind", FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, VEC3));
            MethodHandle hairGravity    = h(lib, "hair_system_set_gravity_scale", FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT, JAVA_DOUBLE));
            MethodHandle hairStrand     = h(lib, "hair_system_strand_soft_body", FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle readParticles  = h(lib, "soft_body_read_particles", FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS, ADDRESS, JAVA_INT));
            MethodHandle hairRemove     = h(lib, "hair_system_remove", FunctionDescriptor.of(BOOL, ADDRESS, JAVA_INT));

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(vec3(arena, 0.0, -9.81, 0.0));

            MemorySegment headBuilder = (MemorySegment) bodyCreate.invokeExact(1);   // BodyStatus_Fixed
            bodyTranslate.invokeExact(headBuilder, vec3(arena, 0.0, HEAD_Y, 0.0));
            MemorySegment headMem = (MemorySegment) bodyBuild.invokeExact(headBuilder);
            long head = (long) bodyInsert.invokeExact(world, headMem);

            MemorySegment skull = arena.allocate(SPHERE);
            skull.set(JAVA_DOUBLE, 0, 0.0);                  // Sphere.center
            skull.set(JAVA_DOUBLE, 8, 0.0);
            skull.set(JAVA_DOUBLE, 16, 0.0);
            skull.set(JAVA_DOUBLE, 24, HEAD_R);              // Sphere.radius
            MemorySegment colliderBuilder = (MemorySegment) sphereCreate.invokeExact(skull);
            MemorySegment colliderMem = (MemorySegment) colliderBuild.invokeExact(colliderBuilder);
            long collider = (long) colliderInsert.invokeExact(world, colliderMem, head);

            MemorySegment strands = arena.allocate(STRAND, STRANDS);
            for (int i = 0; i < STRANDS; i++) {
                long b = 96L * i;
                double t  = (i + 0.5) / (double) STRANDS;
                double ct = 1.0 - t * (1.0 - Math.cos(1.22));
                double st = Math.sqrt(1.0 - ct * ct);
                double a  = i * GOLDEN;
                double nx = st * Math.cos(a), ny = ct, nz = st * Math.sin(a);
                double dx = nx * 0.45, dy = ny * 0.45 - 1.0, dz = nz * 0.45;
                double dl = Math.sqrt(dx * dx + dy * dy + dz * dz);

                strands.set(JAVA_DOUBLE, b,      nx * HEAD_R);
                strands.set(JAVA_DOUBLE, b + 8,  ny * HEAD_R);
                strands.set(JAVA_DOUBLE, b + 16, nz * HEAD_R);
                strands.set(JAVA_DOUBLE, b + 24, dx / dl);
                strands.set(JAVA_DOUBLE, b + 32, dy / dl);
                strands.set(JAVA_DOUBLE, b + 40, dz / dl);
                strands.set(JAVA_INT,    b + 48, SEGMENTS);
                strands.set(JAVA_DOUBLE, b + 56, 0.30);
                strands.set(JAVA_DOUBLE, b + 64, 0.004);
                strands.set(JAVA_DOUBLE, b + 72, 0.0);
                strands.set(JAVA_DOUBLE, b + 80, 0.05);
                strands.set(JAVA_DOUBLE, b + 88, 1300.0);
            }

            int hair = (int) hairCreate.invokeExact(world, head, strands, STRANDS);
            if (hair == -1)                                  // u32::MAX in an int return
                throw new IllegalStateException("create failed");

            MemorySegment ok = (MemorySegment) hairBuild.invokeExact(world, hair);
            if (!ok.get(JAVA_BOOLEAN, 0))
                throw new IllegalStateException("build failed");

            ok = (MemorySegment) hairWind.invokeExact(world, hair, vec3(arena, 4.0, 0.0, 1.5));
            if (!ok.get(JAVA_BOOLEAN, 0)) throw new IllegalStateException("wind failed");
            ok = (MemorySegment) hairGravity.invokeExact(world, hair, 0.0);      // styling
            if (!ok.get(JAVA_BOOLEAN, 0)) throw new IllegalStateException("gravity failed");

            for (int f = 0; f < 120; f++) worldStep.invokeExact(world, 1.0 / 60.0);
            MemorySegment pos = arena.allocate(24L * (SEGMENTS + 1), 8);
            double styled = meanTipY(hairStrand, readParticles, world, hair, pos);

            ok = (MemorySegment) hairGravity.invokeExact(world, hair, 1.0);      // falling
            if (!ok.get(JAVA_BOOLEAN, 0)) throw new IllegalStateException("gravity failed");

            for (int f = 0; f < 240; f++) worldStep.invokeExact(world, 1.0 / 60.0);
            double fallen = meanTipY(hairStrand, readParticles, world, hair, pos);

            System.out.printf("mean tip y: styled %.3f m, falling %.3f m%n", styled, fallen);

            ok = (MemorySegment) hairRemove.invokeExact(world, hair);
            if (!ok.get(JAVA_BOOLEAN, 0)) throw new IllegalStateException("remove failed");
            worldDestroy.invokeExact(world);
            if (collider == 0) throw new IllegalStateException("collider was not inserted");
        }
    }

    private static double meanTipY(MethodHandle strand, MethodHandle read, MemorySegment world,
                                   int hair, MemorySegment pos) throws Throwable {
        double sum = 0.0;
        for (int s = 0; s < STRANDS; s++) {
            int soft = (int) strand.invokeExact(world, hair, s);
            if (soft < 0) throw new IllegalStateException("strand " + s);
            int n = (int) read.invokeExact(world, soft, pos, MemorySegment.NULL, SEGMENTS + 1);
            if (n != SEGMENTS + 1) throw new IllegalStateException("readParticles");
            sum += pos.get(JAVA_DOUBLE, 24L * SEGMENTS + 8);    // tip y
        }
        return sum / STRANDS;
    }
}"##;

const HR_MAIN_RUST: &str = r##"// hair.rs - 200 strands on a fixed head: styled with gravity off, then dropped.
// Build: rustc hair.rs -L target/release
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 { x: f64, y: f64, z: f64 }

// struct Bool is one byte: a non-zero field is true.
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Sphere { center: Vec3, radius: f64 }

// HairStrandDesc is 96 bytes: two Vec3, a u32, then five f64.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct HairStrandDesc {
    root_local: Vec3,
    direction: Vec3,
    segment_count: u32,
    length: f64,
    segment_radius: f64,
    stiffness: f64,
    damping: f64,
    density: f64,
}

// Handles stay opaque: only the pointer value crosses this boundary.
#[repr(C)]
struct WorldHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyBuilderHandle { _private: [u8; 0] }
#[repr(C)]
struct RigidBodyMemHandle { _private: [u8; 0] }
#[repr(C)]
struct ColliderBuilderHandle { _private: [u8; 0] }
#[repr(C)]
struct ColliderMemHandle { _private: [u8; 0] }

#[link(name = "mps")]
unsafe extern "C" {
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn world_destroy(world: *mut WorldHandle);
    fn world_step(world: *mut WorldHandle, delta_seconds: f64);
    fn rigid_body_builder_create(status: u32) -> *mut RigidBodyBuilderHandle;
    fn rigid_body_builder_build(builder: *mut RigidBodyBuilderHandle) -> *mut RigidBodyMemHandle;
    fn rigid_body_builder_set_translation(builder: *mut RigidBodyBuilderHandle,
                                          translation: Vec3);
    fn world_insert_rigid_body(world: *mut WorldHandle,
                               memory_handle: *mut RigidBodyMemHandle) -> u64;
    fn collider_builder_create_sphere(sphere: Sphere) -> *mut ColliderBuilderHandle;
    fn collider_builder_build(builder: *mut ColliderBuilderHandle) -> *mut ColliderMemHandle;
    fn world_insert_collider_with_parent(world: *mut WorldHandle,
                                         memory_handle: *mut ColliderMemHandle,
                                         parent: u64) -> u64;
    fn hair_system_create(world: *mut WorldHandle, attached_body: u64,
                          strands: *const HairStrandDesc, strand_count: u32) -> u32;
    fn hair_system_build(world: *mut WorldHandle, id: u32) -> Bool;
    fn hair_system_set_wind(world: *mut WorldHandle, id: u32, wind: Vec3) -> Bool;
    fn hair_system_set_gravity_scale(world: *mut WorldHandle, id: u32, scale: f64) -> Bool;
    fn hair_system_strand_soft_body(world: *mut WorldHandle, id: u32,
                                    strand_index: u32) -> u32;
    fn soft_body_read_particles(world: *const WorldHandle, id: u32, out_pos: *mut Vec3,
                                out_inv_mass: *mut f64, capacity: u32) -> u32;
    fn hair_system_remove(world: *mut WorldHandle, id: u32) -> Bool;
}

const STRANDS: usize = 200;
const SEGMENTS: usize = 16;
const HEAD_R: f64 = 0.11;
const HEAD_Y: f64 = 1.6;
const GOLDEN: f64 = 2.399963229728653;      // 180 * (3 - sqrt 5) degrees, in radians

fn v3(x: f64, y: f64, z: f64) -> Vec3 { Vec3 { x, y, z } }

// Equal-area roots over a 70-degree scalp cap; the growth direction points away
// from the skull with a downward bias, so a strand starts hanging.
fn scalp_strand(i: usize) -> HairStrandDesc {
    let t = (i as f64 + 0.5) / STRANDS as f64;
    let ct = 1.0 - t * (1.0 - 1.22f64.cos());
    let st = (1.0 - ct * ct).sqrt();
    let a = i as f64 * GOLDEN;
    let (nx, ny, nz) = (st * a.cos(), ct, st * a.sin());
    let (dx, dy, dz) = (nx * 0.45, ny * 0.45 - 1.0, nz * 0.45);
    let dl = (dx * dx + dy * dy + dz * dz).sqrt();

    HairStrandDesc {
        root_local: v3(nx * HEAD_R, ny * HEAD_R, nz * HEAD_R),
        direction: v3(dx / dl, dy / dl, dz / dl),   // normalized again in build
        segment_count: SEGMENTS as u32,             // 1..=64
        length: 0.30,                               // metres, > 0
        segment_radius: 0.004,                      // metres, > 0
        stiffness: 0.0,                             // 0 -> fallback k = 1e3
        damping: 0.05,
        density: 1300.0,                            // keratin, kg/m^3
    }
}

unsafe fn mean_tip_y(world: *mut WorldHandle, hair: u32) -> f64 {
    let mut pos = [Vec3::default(); SEGMENTS + 1];
    let mut sum = 0.0;
    for s in 0..STRANDS {
        let soft = hair_system_strand_soft_body(world, hair, s as u32);
        if soft == u32::MAX { return -1.0; }
        let read = soft_body_read_particles(world, soft, pos.as_mut_ptr(),
                                            std::ptr::null_mut(), (SEGMENTS + 1) as u32);
        if read != (SEGMENTS + 1) as u32 { return -1.0; }
        sum += pos[SEGMENTS].y;                     // the tip
    }
    sum / STRANDS as f64
}

fn main() {
    // SAFETY: the world cdylib is loaded for the process lifetime, and every
    // handle below comes from a create call on this world in this function.
    unsafe {
        let world = world_create(v3(0.0, -9.81, 0.0));
        if world.is_null() { return; }

        // The head: a fixed body plus its sphere collider. The hair follows the
        // body pose, not this collider.
        let hb = rigid_body_builder_create(1);              // BodyStatus_Fixed
        rigid_body_builder_set_translation(hb, v3(0.0, HEAD_Y, 0.0));
        let head = world_insert_rigid_body(world, rigid_body_builder_build(hb));
        if head == 0 { world_destroy(world); return; }
        let skull = Sphere { center: v3(0.0, 0.0, 0.0), radius: HEAD_R };
        world_insert_collider_with_parent(world,
            collider_builder_build(collider_builder_create_sphere(skull)), head);

        let mut strands = [HairStrandDesc::default(); STRANDS];
        for i in 0..STRANDS { strands[i] = scalp_strand(i); }

        let hair = hair_system_create(world, head, strands.as_ptr(), STRANDS as u32);
        if hair == u32::MAX { world_destroy(world); return; }
        if hair_system_build(world, hair)._0 == 0 { world_destroy(world); return; }

        if hair_system_set_wind(world, hair, v3(4.0, 0.0, 1.5))._0 == 0 {
            world_destroy(world);
            return;
        }
        if hair_system_set_gravity_scale(world, hair, 0.0)._0 == 0 {
            world_destroy(world);
            return;
        }

        for _ in 0..120 { world_step(world, 1.0 / 60.0); }
        let styled = mean_tip_y(world, hair);
        if styled < 0.0 { world_destroy(world); return; }

        if hair_system_set_gravity_scale(world, hair, 1.0)._0 == 0 {
            world_destroy(world);
            return;
        }
        for _ in 0..240 { world_step(world, 1.0 / 60.0); }
        let fallen = mean_tip_y(world, hair);
        if fallen < 0.0 { world_destroy(world); return; }

        println!("mean tip y: styled {:.3} m, falling {:.3} m", styled, fallen);

        hair_system_remove(world, hair);                    // all 200 strands go
        world_destroy(world);
    }
}"##;

/// Hair tutorial — strands as soft bodies: descriptors, build, wind, gravity
/// scale, the per-strand soft-body id, and the cost of 200 strands.
///
/// Prose lives in `i18n/locales/*.ftl` (`hr-*`); the code lives in the
/// constants above so the site's i18n pipeline can never mangle a brace.
pub fn HairTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-hair", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("hr-tag") } }
                    h1 { class: "page-title", { t!("hr-title") } }
                    p { class: "page-desc", { t!("hr-desc") } }
                }
                div { class: "page-index", "T·45" }
            }

            // ── Opening ─────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("hr-intro") } }
            }

            // ── 1. One descriptor per strand ────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("hr-s1-title") } }
                p { class: "p-lead", { t!("hr-s1-p1") } }
                p { class: "p-muted", { t!("hr-s1-p2") } }
                p { class: "p-muted", { t!("hr-s1-p3") } }
                div { class: "code-block",
                    pre { code { { HR_S1_CREATE } } }
                }
                p { class: "p-muted", { t!("hr-s1-p4") } }
            }

            // ── 2. build: geometry, mass, the head ──────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("hr-s2-title") } }
                p { class: "p-lead", { t!("hr-s2-p1") } }
                p { class: "p-muted", { t!("hr-s2-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("hr-s2-th1") } }
                            th { { t!("hr-s2-th2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("hr-s2-r1c1") } }
                                td { { t!("hr-s2-r1c2") } }
                            }
                            tr {
                                td { { t!("hr-s2-r2c1") } }
                                td { { t!("hr-s2-r2c2") } }
                            }
                            tr {
                                td { { t!("hr-s2-r3c1") } }
                                td { { t!("hr-s2-r3c2") } }
                            }
                            tr {
                                td { { t!("hr-s2-r4c1") } }
                                td { { t!("hr-s2-r4c2") } }
                            }
                            tr {
                                td { { t!("hr-s2-r5c1") } }
                                td { { t!("hr-s2-r5c2") } }
                            }
                            tr {
                                td { { t!("hr-s2-r6c1") } }
                                td { { t!("hr-s2-r6c2") } }
                            }
                        }
                    }
                }
                div { class: "code-block",
                    pre { code { { HR_S2_BUILD } } }
                }
                p { class: "p-muted", { t!("hr-s2-p3") } }
            }

            // ── 3. What 200 strands cost ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("hr-s3-title") } }
                p { class: "p-lead", { t!("hr-s3-p1") } }
                p { class: "p-muted", { t!("hr-s3-p2") } }
                p { class: "p-muted", { t!("hr-s3-p3") } }
            }

            // ── 4. Wind field and gravity scale ─────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("hr-s4-title") } }
                p { class: "p-lead", { t!("hr-s4-p1") } }
                p { class: "p-muted", { t!("hr-s4-p2") } }
                div { class: "code-block",
                    pre { code { { HR_S4_ENV } } }
                }
                p { class: "p-muted", { t!("hr-s4-p3") } }
            }

            // ── 5. The strand-to-soft-body read-back ────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("hr-s5-title") } }
                p { class: "p-lead", { t!("hr-s5-p1") } }
                div { class: "code-block",
                    pre { code { { HR_S5_READ } } }
                }
                p { class: "p-muted", { t!("hr-s5-p2") } }
            }

            // ── 6. Complete scene in C, JNI, FFM and Rust ───────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("hr-s6-title") } }
                p { class: "p-lead", { t!("hr-s6-p1") } }
                p { class: "p-muted", { t!("hr-s6-p2") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { HR_MAIN_C } } }
                    pre { "data-lang": "jni", code { { HR_MAIN_JNI } } }
                    pre { "data-lang": "ffm", code { { HR_MAIN_FFM } } }
                    pre { "data-lang": "rust", code { { HR_MAIN_RUST } } }
                }
                p { class: "p-muted", { t!("hr-s6-p3") } }
            }

        }
    }
}
