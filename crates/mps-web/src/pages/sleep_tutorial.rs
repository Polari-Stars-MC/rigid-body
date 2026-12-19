use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so a brace in C would
// start an interpolation. Interpolating the constant as an expression renders
// the text verbatim.

const SL_SWITCH_C: &str = r##"// The whole switch: one builder flag and three world calls.
struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(BodyStatus_Dynamic);
rigid_body_builder_set_can_sleep(builder, Bool_TRUE);    // 0 would pin both thresholds to -1
RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));

rigid_body_sleep(world, body);                            // asleep now, timer pinned full
rigid_body_wake_up(world, body, Bool_TRUE);               // strong: timer reset to 0
uint8_t sleeping = rigid_body_is_sleeping_flag(world, body);   // 1 = asleep

// The numbers behind the flag; all three live on the body, and the ABI exposes
// no setter for them, so the only public switch is the builder flag above.
//   linear threshold  0.05 m/s       angular threshold  0.5 rad/s
//   time until sleep  0.5 s below both
// The per-step gate is 0.5 * drift < threshold * dt, so a solver correction
// counts as motion even when both velocities are already below their limits."##;

const SL_COMMAND_C: &str = r##"// Sleep = 7, WakeUp = 6: the command ring is the only surface that carries them.
struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
uint64_t addr = 0, size = 0;
if (world_create_shared_arena(world, 10000, 10000, 256, 64, &addr, &size)._0 != 1) return 1;

uint8_t *arena = (uint8_t *)(uintptr_t)addr;
/* bits 0..16 are the arena's own flags; bits 16..32 declare what this host speaks */
uint32_t *flags = (uint32_t *)(arena + 12);
*flags = (*flags & 0xFFFFu) | (MPS_CMD_PROTOCOL_VERSION << MPS_CMD_HOST_PROTOCOL_SHIFT);

uint32_t *cmd_write = (uint32_t *)(arena + 44);            // slots written, not drained yet
uint32_t  stride    = *(uint32_t *)(arena + 56);           // MPS_CORE_CMD_SLOT_STRIDE = 64
uint64_t  ring      = *(uint64_t *)(arena + 96);           // cmd_ring_offset, arena-relative
uint64_t  base      = ring + (uint64_t)*cmd_write * stride;

*(uint32_t *)(arena + base + MPS_CORE_CMD_OFF_TYPE) = CommandType_Sleep;  // 7, no arguments
*(uint32_t *)(arena + base + MPS_CORE_CMD_OFF_BODY) = arena_index;        // arena index
*cmd_write += 1;                                                          // commit

world_step(world, 1.0 / 60.0);           // drain applies it; a bad index is counted, not thrown
uint32_t rejected = *(uint32_t *)(arena + MPS_CORE_CMD_REJECTED_OFFSET);  // never assume 0"##;

const SL_COMMAND_JAVA: &str = r##"// The same slot from Java. JNI hosts and FFM hosts write identical bytes, which
// is why neither surface wraps the command ring in a method.
MemorySegment outAddr = arena.allocate(8), outSize = arena.allocate(8);
if (!worldCreateSharedArena(world, 10000, 10000, 256, 64,
        outAddr.address(), outSize.address()))
    throw new IllegalStateException("arena: " + abiLastErrorCode());

long base0 = outAddr.get(ValueLayout.JAVA_LONG, 0);
long bytes = outSize.get(ValueLayout.JAVA_LONG, 0);
MemorySegment a = MemorySegment.ofAddress(base0).reinterpret(bytes);
// If header flags bit 0 (segmented arena) is set, one reinterpret is not the
// whole arena: map every segment through the segment accessors instead.
a.set(ValueLayout.JAVA_INT, 12,
        (a.get(ValueLayout.JAVA_INT, 12) & 0xFFFF) | (3 << 16));   // protocol v3, flags kept

int  write  = a.get(ValueLayout.JAVA_INT, 44);
int  stride = a.get(ValueLayout.JAVA_INT, 56);
long slot   = a.get(ValueLayout.JAVA_LONG, 96) + (long) write * stride;

a.set(ValueLayout.JAVA_INT, slot, 7);                  // CommandType_Sleep
a.set(ValueLayout.JAVA_INT, slot + 4, arenaIndex);     // arena index, not a handle
a.set(ValueLayout.JAVA_INT, 44, write + 1);            // commit; worldStep drains it

worldStep(world, 1.0 / 60.0);
int rejected = a.get(ValueLayout.JAVA_INT, 124);       // cumulative drain rejections
if (rejected != 0) throw new IllegalStateException("commands rejected: " + rejected);"##;

const SL_MEASURE_C: &str = r##"// Two questions per sample: how many bodies are awake, and where did the frame go.
static unsigned awake_now(struct WorldHandle *world) {
    unsigned awake = 0;
    for (int i = 0; i < body_count; ++i)
        awake += rigid_body_is_sleeping_flag(world, bodies[i]) == 0;   // one gated call each
    return awake;
}

double timings[7];   // update, broad phase, narrow phase, islands, solver, ccd, total
uint32_t written = world_get_pipeline_timings(world, timings, 7);
// All zeros without the profiler feature: check the return value, not the numbers.
if (written == 7) printf("solver %.3f ms of %.3f ms total\n", timings[4], timings[6]);"##;

const SL_MAIN_C: &str = r##"// sleep_scene.c - ten seconds of a 10 000-body scene: awake count, region wake, impulse.
// build: cc sleep_scene.c -I crates/mps-core/include -L target/release -lmps -lm
#include <stdio.h>
#include "rigid_body.h"

#define STACKS 50
#define PER_STACK 4
#define BODIES (STACKS * STACKS * PER_STACK)   /* 10 000 */
#define HALF 0.4                               /* 0.8 m cube edge */
#define DROP 0.6                               /* gap between the bottom cube and the ground */

static RigidBodyHandleRaw bodies[BODIES];
static int body_count;

static void add_cube(struct WorldHandle *world, double x, double y, double z) {
    struct RigidBodyBuilderHandle *builder = rigid_body_builder_create(BodyStatus_Dynamic);
    rigid_body_builder_set_translation(builder, x, y, z);
    rigid_body_builder_set_can_sleep(builder, Bool_TRUE);   /* the default, written out */
    RigidBodyHandleRaw body = world_insert_rigid_body(world, rigid_body_builder_build(builder));
    struct Vec3 he = { HALF, HALF, HALF };
    world_insert_collider_with_parent(world,
        collider_builder_build(collider_builder_create(1u, he)), body);   /* 1 = Cuboid */
    bodies[body_count++] = body;
}

static unsigned awake_now(struct WorldHandle *world) {
    unsigned awake = 0;
    for (int i = 0; i < body_count; ++i)
        awake += rigid_body_is_sleeping_flag(world, bodies[i]) == 0;
    return awake;
}

int main(void) {
    struct WorldHandle *world = world_create((struct Vec3){ 0.0, -9.81, 0.0 });
    if (world == NULL) return 1;

    /* A parentless halfspace: infinite ground at y = 0, no body, no island member. */
    world_insert_collider(world, collider_builder_build(
        collider_builder_create_halfspace((struct Vec3){ 0.0, 1.0, 0.0 })));

    for (int i = 0; i < STACKS; ++i) {
        for (int j = 0; j < STACKS; ++j) {
            double x = 2.0 * i - (STACKS - 1);   /* odd coordinates: -49 .. 49 */
            double z = 2.0 * j - (STACKS - 1);
            for (int k = 0; k < PER_STACK; ++k)
                add_cube(world, x, HALF + DROP + 2.0 * HALF * k, z);
        }
    }
    if (last_error_code() != ERR_OK) return 2;

    /* enable_sleeping = 1. A 0 pins both thresholds to -1 and wakes every body. */
    if (world_apply_runtime_settings(world, 4, 1, 0, 0, 0, 1)._0 != 1) return 3;

    double timings[7];
    for (int step = 0; step < 600; ++step) {
        world_step(world, 1.0 / 60.0);
        if (last_error_code() != ERR_OK) return 4;

        if (step == 180) {          /* t = 3 s: one impulse wakes one 4-cube island */
            if (rigid_body_apply_impulse(world, bodies[(25 * STACKS + 25) * PER_STACK],
                                         (struct Vec3){ 1.2, 0.0, 0.0 }, Bool_TRUE)._0 != 1)
                return 5;
        }
        if (step == 420)            /* t = 7 s: the 16 stacks inside 5 m wake and stay awake */
            printf("region wake %u\n",
                   world_wake_region(world, (struct Vec3){ 0.0, 1.6, 0.0 }, 5.0));
        if (step == 540)            /* t = 9 s: an inactive region pins them asleep again */
            printf("region sleep %u\n",
                   world_set_region_active(world, (struct Vec3){ 0.0, 1.6, 0.0 }, 5.0,
                                           Bool_FALSE));

        if (step % 30 == 29) {
            uint32_t written = world_get_pipeline_timings(world, timings, 7);
            printf("t=%4.1f s awake=%5u in-region=%u timings=%u total=%.3f ms\n",
                   (step + 1) / 60.0, awake_now(world),
                   world_get_region_body_count(world, (struct Vec3){ 0.0, 1.6, 0.0 }, 5.0),
                   written, written == 7 ? timings[6] : 0.0);
        }
    }

    world_destroy(world);
    return 0;
}"##;

const SL_MAIN_JNI: &str = r##"// SleepScene.java - the same ten seconds through org.polaris2023.mps.MPSNative.
// On top of the recipes page, these published JNI declarations are used here:
//   void    rigidBodyBuilderSetCanSleep(long builder, int value)
//   boolean rigidBodySleep(long world, long body)
//   boolean rigidBodyWakeUp(long world, long body, int strong)
//   boolean rigidBodyIsSleeping(long world, long body)
//   boolean rigidBodyApplyImpulse(long world, long body, double x, double y, double z, int wakeUp)
//   long    worldInsertCollider(long world, long memory_handle)
//   long    colliderBuilderCreate(int shape_type, double a, double b, double c)
//   long    colliderBuilderCreateHalfSpace(double nx, double ny, double nz)
//   int     worldWakeRegion(long world, double x, double y, double z, double radius)
//   int     worldSetRegionActive(long world, double x, double y, double z, double radius, boolean active)
//   boolean worldApplyRuntimeSettings(long world, int it, int sub, int coll, int contact, int ccd, int sleeping)
//   int     worldGetPipelineTimings(long world, long outValues, int capacity)
//   int     worldGetRegionBodyCount(long world, double x, double y, double z, double radius)
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class SleepScene {
    private static final int DYNAMIC = 0;               // BodyStatus_Dynamic
    private static final int STACKS = 50;
    private static final int PER_STACK = 4;
    private static final long[] bodies = new long[STACKS * STACKS * PER_STACK];
    private static int bodyCount;

    private static void addCube(long world, double x, double y, double z) {
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, x, y, z);
        rigidBodyBuilderSetCanSleep(builder, 1);        // the default, written out
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
        // 1 = Cuboid; the three doubles are the half extents.
        worldInsertColliderWithParent(world,
                colliderBuilderBuild(colliderBuilderCreate(1, 0.4, 0.4, 0.4)), body);
        bodies[bodyCount++] = body;
    }

    private static int awakeNow(long world) {
        int awake = 0;
        for (int i = 0; i < bodyCount; i++)
            if (!rigidBodyIsSleeping(world, bodies[i])) awake++;
        return awake;
    }

    public static void main(String[] args) {
        System.load(args[0]);
        long world = worldCreate(0, -9.81, 0);
        worldInsertCollider(world, colliderBuilderBuild(colliderBuilderCreateHalfSpace(0, 1, 0)));

        for (int i = 0; i < STACKS; i++)
            for (int j = 0; j < STACKS; j++)
                for (int k = 0; k < PER_STACK; k++)
                    addCube(world, 2.0 * i - (STACKS - 1), 1.0 + 0.8 * k,
                            2.0 * j - (STACKS - 1));

        if (!worldApplyRuntimeSettings(world, 4, 1, 0, 0, 0, 1))
            throw new IllegalStateException("settings: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment timings = arena.allocate(8L * 7, 8);
            for (int step = 0; step < 600; step++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0)
                    throw new IllegalStateException("step: " + abiLastErrorCode());

                if (step == 180 && !rigidBodyApplyImpulse(world,
                        bodies[(25 * STACKS + 25) * PER_STACK], 1.2, 0, 0, 1))
                    throw new IllegalStateException("impulse: " + abiLastErrorCode());
                if (step == 420)
                    System.out.println("region wake " + worldWakeRegion(world, 0, 1.6, 0, 5.0));
                if (step == 540)
                    System.out.println("region sleep "
                            + worldSetRegionActive(world, 0, 1.6, 0, 5.0, false));

                if (step % 30 == 29) {
                    int written = worldGetPipelineTimings(world, timings.address(), 7);
                    System.out.printf("t=%4.1f s awake=%5d in-region=%d timings=%d total=%.3f ms%n",
                            (step + 1) / 60.0, awakeNow(world),
                            worldGetRegionBodyCount(world, 0, 1.6, 0, 5.0), written,
                            written == 7 ? timings.get(ValueLayout.JAVA_DOUBLE, 48) : 0.0);
                }
            }
        } finally {
            worldDestroy(world);
        }
    }
}"##;

const SL_MAIN_FFM: &str = r##"// SleepSceneFfm.java - the same program through Linker/SymbolLookup; no wrapper layer.
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

public final class SleepSceneFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE);
    private static final MemoryLayout BOOL = MemoryLayout.structLayout(ValueLayout.JAVA_BYTE);
    private static final int STACKS = 50, PER_STACK = 4;

    private static MethodHandle down(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(
                () -> new IllegalStateException("missing export: " + name)), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(ValueLayout.JAVA_DOUBLE, 0, x);
        v.set(ValueLayout.JAVA_DOUBLE, 8, y);
        v.set(ValueLayout.JAVA_DOUBLE, 16, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        long[] bodies = new long[STACKS * STACKS * PER_STACK];
        int[] count = { 0 };

        try (Arena arena = Arena.ofConfined()) {
            // Probe first: mps-ffm answers whether the surface is plain extern "C".
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(args[0]), arena);
            MethodHandle supports = down(probe, "abi_supports_ffm", FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supports.invokeExact()).get(ValueLayout.JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("abi_supports_ffm() is false");

            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[1]), arena);
            MethodHandle worldCreate = down(lib, "world_create",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, VEC3));
            MethodHandle builderCreate = down(lib, "rigid_body_builder_create",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.JAVA_INT));
            MethodHandle setTranslation = down(lib, "rigid_body_builder_set_translation",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS, ValueLayout.JAVA_DOUBLE,
                            ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE));
            MethodHandle setCanSleep = down(lib, "rigid_body_builder_set_can_sleep",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS, BOOL));
            MethodHandle buildBody = down(lib, "rigid_body_builder_build",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.ADDRESS));
            MethodHandle insertBody = down(lib, "world_insert_rigid_body",
                    FunctionDescriptor.of(ValueLayout.JAVA_LONG, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS));
            MethodHandle makeCollider = down(lib, "collider_builder_create",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.JAVA_INT, VEC3));
            MethodHandle buildCollider = down(lib, "collider_builder_build",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, ValueLayout.ADDRESS));
            MethodHandle insertChild = down(lib, "world_insert_collider_with_parent",
                    FunctionDescriptor.of(ValueLayout.JAVA_LONG, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS, ValueLayout.JAVA_LONG));
            MethodHandle halfspace = down(lib, "collider_builder_create_halfspace",
                    FunctionDescriptor.of(ValueLayout.ADDRESS, VEC3));
            MethodHandle insertStatic = down(lib, "world_insert_collider",
                    FunctionDescriptor.of(ValueLayout.JAVA_LONG, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS));
            MethodHandle settings = down(lib, "world_apply_runtime_settings",
                    FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                            ValueLayout.JAVA_INT, ValueLayout.JAVA_INT, ValueLayout.JAVA_INT,
                            ValueLayout.JAVA_INT, ValueLayout.JAVA_INT));
            MethodHandle step = down(lib, "world_step",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS, ValueLayout.JAVA_DOUBLE));
            MethodHandle isSleeping = down(lib, "rigid_body_is_sleeping_flag",
                    FunctionDescriptor.of(ValueLayout.JAVA_BYTE, ValueLayout.ADDRESS,
                            ValueLayout.JAVA_LONG));
            MethodHandle impulse = down(lib, "rigid_body_apply_impulse",
                    FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_LONG,
                            VEC3, BOOL));
            MethodHandle wakeRegion = down(lib, "world_wake_region",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS, VEC3,
                            ValueLayout.JAVA_DOUBLE));
            MethodHandle setRegion = down(lib, "world_set_region_active",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS, VEC3,
                            ValueLayout.JAVA_DOUBLE, BOOL));
            MethodHandle regionCount = down(lib, "world_get_region_body_count",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS, VEC3,
                            ValueLayout.JAVA_DOUBLE));
            MethodHandle timings = down(lib, "world_get_pipeline_timings",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS,
                            ValueLayout.ADDRESS, ValueLayout.JAVA_INT));
            MethodHandle lastError = down(lib, "last_error_code",
                    FunctionDescriptor.of(ValueLayout.JAVA_INT));
            MethodHandle destroy = down(lib, "world_destroy",
                    FunctionDescriptor.ofVoid(ValueLayout.ADDRESS));

            MemorySegment t = arena.allocate(BOOL);
            t.set(ValueLayout.JAVA_BYTE, 0, (byte) 1);
            MemorySegment f = arena.allocate(BOOL);
            MemorySegment cube = vec(arena, 0.4, 0.4, 0.4);
            MemorySegment out = arena.allocate(8L * 7, 8);
            MemorySegment region = vec(arena, 0.0, 1.6, 0.0);

            MemorySegment world = (MemorySegment) worldCreate.invokeExact(
                    vec(arena, 0.0, -9.81, 0.0));
            insertStatic.invokeExact(world, (MemorySegment) buildCollider.invokeExact(
                    (MemorySegment) halfspace.invokeExact(vec(arena, 0.0, 1.0, 0.0))));

            for (int i = 0; i < STACKS; i++) {
                for (int j = 0; j < STACKS; j++) {
                    for (int k = 0; k < PER_STACK; k++) {
                        MemorySegment b = (MemorySegment) builderCreate.invokeExact(0);
                        setTranslation.invokeExact(b, 2.0 * i - (STACKS - 1),
                                1.0 + 0.8 * k, 2.0 * j - (STACKS - 1));
                        setCanSleep.invokeExact(b, t);
                        long body = (long) insertBody.invokeExact(world,
                                (MemorySegment) buildBody.invokeExact(b));
                        insertChild.invokeExact(world, (MemorySegment) buildCollider.invokeExact(
                                (MemorySegment) makeCollider.invokeExact(1, cube)), body);
                        bodies[count[0]++] = body;
                    }
                }
            }

            if (((MemorySegment) settings.invokeExact(world, 4, 1, 0, 0, 0, 1))
                    .get(ValueLayout.JAVA_BYTE, 0) == 0)
                throw new IllegalStateException("settings: " + (int) lastError.invokeExact());

            for (int s = 0; s < 600; s++) {
                step.invokeExact(world, 1.0 / 60.0);
                if ((int) lastError.invokeExact() != 0)
                    throw new IllegalStateException("step: " + (int) lastError.invokeExact());

                if (s == 180 && ((MemorySegment) impulse.invokeExact(world,
                        bodies[(25 * STACKS + 25) * PER_STACK], vec(arena, 1.2, 0.0, 0.0), t))
                        .get(ValueLayout.JAVA_BYTE, 0) == 0)
                    throw new IllegalStateException("impulse");
                if (s == 420)
                    System.out.println("region wake "
                            + (int) wakeRegion.invokeExact(world, region, 5.0));
                if (s == 540)
                    System.out.println("region sleep "
                            + (int) setRegion.invokeExact(world, region, 5.0, f));

                if (s % 30 == 29) {
                    int awake = 0;
                    for (int i = 0; i < count[0]; i++)
                        if ((byte) isSleeping.invokeExact(world, bodies[i]) == 0) awake++;
                    int written = (int) timings.invokeExact(world, out, 7);
                    System.out.printf("t=%4.1f s awake=%5d in-region=%d timings=%d total=%.3f ms%n",
                            (s + 1) / 60.0, awake,
                            (int) regionCount.invokeExact(world, region, 5.0), written,
                            written == 7 ? out.get(ValueLayout.JAVA_DOUBLE, 48) : 0.0);
                }
            }

            destroy.invokeExact(world);
        }
    }
}"##;

/// Sleeping bodies and a large world — `can_sleep` on the builder, the
/// sleep/wake entries of the C ABI, the `Sleep`/`WakeUp` command types, and a
/// 10 000-body scene whose awake count is the budget.
///
/// The prose is in `i18n/locales/*.ftl` (`sl-*`); every C name below is
/// declared in `crates/mps-core/include/rigid_body.h`, every Java name is a
/// published `org.polaris2023.mps.MPSNative` entry, and the FFM block resolves
/// the same C symbols through `Linker`/`SymbolLookup`.
pub fn SleepTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-sleep", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("sl-tag") } }
                h1 { class: "page-title", { t!("sl-title") } }
                p { class: "page-desc", { t!("sl-desc") } }
            }
            div { class: "page-index", "T·54" }
        }

        p { class: "p-lead", { t!("sl-intro") } }

        // ── 1. The switch and the timer ─────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("sl-s1-title") } }
            p { class: "p-lead", { t!("sl-s1-lead") } }
            p { class: "p-muted", { t!("sl-s1-thresholds") } }
            div { class: "code-block",
                pre { code { { SL_SWITCH_C } } }
            }
            p { class: "p-muted", { t!("sl-s1-strong") } }
            p { class: "p-muted", { t!("sl-s1-never") } }
            div { class: "callout-note",
                p { { t!("sl-s1-error") } }
            }
        }

        // ── 2. Sleep and WakeUp on the command ring ─────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s2-title") } }
            p { class: "p-lead", { t!("sl-s2-lead") } }
            p { class: "p-muted", { t!("sl-s2-layout") } }
            div { class: "code-block",
                pre { code { { SL_COMMAND_C } } }
            }
            p { class: "p-muted", { t!("sl-s2-drain") } }
            div { class: "code-block",
                pre { code { { SL_COMMAND_JAVA } } }
            }
            p { class: "p-note", { t!("sl-s2-java") } }
        }

        // ── 3. A 10 000-body scene in numbers ───────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s3-title") } }
            p { class: "p-lead", { t!("sl-s3-lead") } }
            p { class: "p-muted", { t!("sl-s3-geometry") } }
            p { class: "p-muted", { t!("sl-s3-islands") } }
            p { class: "p-muted", { t!("sl-s3-latency") } }
            p { class: "p-muted", { t!("sl-s3-memory") } }
        }

        // ── 4. The awake count is the budget ────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s4-title") } }
            p { class: "p-lead", { t!("sl-s4-lead") } }
            div { class: "code-block",
                pre { code { { SL_MEASURE_C } } }
            }
            p { class: "p-muted", { t!("sl-s4-cost") } }
            p { class: "p-muted", { t!("sl-s4-arithmetic") } }
            h3 { class: "step-title", { t!("sl-s4-ram-title") } }
            p { class: "p-muted", { t!("sl-s4-ram") } }
            div { class: "callout-note",
                p { { t!("sl-s4-timings") } }
            }
        }

        // ── 5. Wake a region, then hit it ───────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s5-title") } }
            p { class: "p-lead", { t!("sl-s5-lead") } }
            p { class: "p-muted", { t!("sl-s5-region") } }
            p { class: "p-muted", { t!("sl-s5-island") } }
            p { class: "p-muted", { t!("sl-s5-contact") } }
            p { class: "p-muted", { t!("sl-s5-impulse") } }
            p { class: "p-muted", { t!("sl-s5-persistent") } }
            div { class: "callout-note",
                p { { t!("sl-s5-budget") } }
            }
        }

        // ── 6. The complete program, three surfaces ─────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sl-s6-title") } }
            p { class: "p-lead", { t!("sl-s6-lead") } }
            p { class: "p-muted", { t!("sl-s6-arc") } }
            p { class: "p-muted", { t!("sl-s6-jni") } }
            p { class: "p-muted", { t!("sl-s6-ffm") } }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { SL_MAIN_C } } }
                pre { "data-lang": "jni", code { { SL_MAIN_JNI } } }
                pre { "data-lang": "ffm", code { { SL_MAIN_FFM } } }
            }
            p { class: "p-note", { t!("sl-s6-omitted") } }
        }

        }
    }
}
