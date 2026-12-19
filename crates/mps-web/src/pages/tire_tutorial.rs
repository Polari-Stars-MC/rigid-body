use dioxus::prelude::*;
use dioxus_i18n::t;

// The code lives in module-level constants: braces inside an `rsx!` literal are
// parsed as an interpolation, and Java is full of braces. Interpolating a
// constant renders the text verbatim.

const TI_MAIN_C: &str = r##"// tire_test.c -- one tire model, a corner and a braking test.
// Build: cc tire_test.c -I crates/mps-core/include -L target/release -lmps -o tire_test
#include <stdint.h>
#include <stdio.h>
#include "rigid_body.h"

#define DT (1.0 / 60.0)

static struct Vec3 v3(double x, double y, double z) {
    struct Vec3 v = { x, y, z };
    return v;
}

static int ok(struct Bool b) { return b._0 != 0; }

// One frame in the header's order: step, then the controller, then the tires.
static void frame(struct WorldHandle *world, uint32_t car, uint32_t tire) {
    world_step(world, DT);
    vehicle_controller_update(world, car, DT);
    tire_model_update(world, tire, DT);
}

int main(void) {
    struct WorldHandle *world = world_create(v3(0.0, -9.81, 0.0));
    if (!world) return 1;

    // Fixed ground with its top face at y = 0.
    struct RigidBodyBuilderHandle *gb = rigid_body_builder_create(BodyStatus_Fixed);
    rigid_body_builder_set_translation(gb, v3(0.0, -0.1, 0.0));
    RigidBodyHandleRaw ground = world_insert_rigid_body(world, rigid_body_builder_build(gb));
    struct ColliderBuilderHandle *gc =
            collider_builder_create(ShapeType_Cuboid, v3(50.0, 0.1, 50.0));
    world_insert_collider_with_parent(world, collider_builder_build(gc), ground);

    // Chassis and four wheels. With axle -Z, up x axle points along -X, so the
    // two wheels at x = -0.9 are the front pair.
    struct ShapeDesc chassis = { ShapeType_Cuboid, 1.0, 0.3, 2.0, 0.0 };
    uint32_t car = vehicle_controller_create(world, chassis, v3(0.0, 1.0, 0.0));
    if (car == UINT32_MAX) return 1;

    const double xs[2] = { -0.9, 0.9 }, zs[2] = { -1.5, 1.5 };
    for (uint32_t i = 0; i < 4; ++i) {
        uint32_t wheel = vehicle_controller_add_wheel(world, car,
                v3(xs[i / 2], 0.0, zs[i % 2]),
                v3(0.0, -1.0, 0.0), v3(0.0, 0.0, -1.0),
                0.3, 0.4, 24.0, 0.8, 0.8, 1.5, 0.3, 6000.0, 0.5);
        if (wheel == UINT32_MAX) return 1;
    }

    // One tire per wheel; parameters are per wheel, not merged.
    uint32_t tire = tire_model_create(world, car, 4);
    if (tire == UINT32_MAX) return 1;
    for (uint32_t w = 0; w < 4; ++w) {
        if (!ok(tire_model_set_params(world, tire, w,
                1.4, 1.3, 0.12, 0.15, 0.85, 1.2))) return 1;
    }

    for (int i = 0; i < 90; ++i) frame(world, car, tire);   // settle on the ground

    // Corner: steer the front pair, drive the rear pair, let the slips build.
    for (uint32_t w = 0; w < 2; ++w)
        vehicle_controller_set_steering(world, car, w, 0.12);
    for (uint32_t w = 2; w < 4; ++w)
        vehicle_controller_set_engine_force(world, car, w, 1200.0);
    for (int i = 0; i < 180; ++i) frame(world, car, tire);

    double fx, fy;
    tire_model_get_forces(world, tire, 0, &fx, &fy);       // steered front wheel
    printf("corner front: fx=%8.1f N fy=%8.1f N\n", fx, fy);
    tire_model_get_forces(world, tire, 2, &fx, &fy);       // driven rear wheel
    printf("corner rear:  fx=%8.1f N fy=%8.1f N\n", fx, fy);

    // Braking test: lock all four, read once while rolling and once at rest.
    for (uint32_t w = 0; w < 4; ++w) {
        vehicle_controller_set_engine_force(world, car, w, 0.0);
        vehicle_controller_set_steering(world, car, w, 0.0);
        vehicle_controller_set_brake(world, car, w, 1.0e9);
    }
    for (int i = 0; i < 10; ++i) frame(world, car, tire);
    tire_model_get_forces(world, tire, 2, &fx, &fy);
    printf("brake rolling: fx=%8.1f N fy=%8.1f N\n", fx, fy);
    for (int i = 0; i < 180; ++i) frame(world, car, tire);
    tire_model_get_forces(world, tire, 2, &fx, &fy);
    printf("brake at rest: fx=%8.1f N fy=%8.1f N\n", fx, fy);

    tire_model_remove(world, tire);
    vehicle_controller_destroy(world, car);
    world_destroy(world);
    return 0;
}"##;

const TI_MAIN_JNI: &str = r##"// MPSNative.java (package org.polaris2023.mps) -- the five tire declarations.
public static native long tireModelCreate(long world, int vehicle_id, int wheel_count);
public static native boolean tireModelSetParams(long world, int id, int wheel_index,
        double peak_mu_long, double peak_mu_lat, double peak_slip_ratio,
        double peak_slip_angle, double load_sensitivity, double ellipse_factor);
public static native boolean tireModelUpdate(long world, int id, double dt);
public static native boolean tireModelGetForces(long world, int id, int wheel_index,
        long out_fx, long out_fy);
public static native boolean tireModelRemove(long world, int id);

// MPSTest.java -- import static org.polaris2023.mps.MPSNative.*;
// `world` comes from worldCreate; the rest is the same rig.
static final double DT = 1.0 / 60.0;

long gb = rigidBodyBuilderCreate(1);                    // BodyStatus_Fixed
rigidBodyBuilderSetTranslation(gb, 0, -0.1, 0);
long ground = worldInsertRigidBody(world, rigidBodyBuilderBuild(gb));
long gc = colliderBuilderCreate(1, 50, 0.1, 50);        // cuboid half extents
worldInsertColliderWithParent(world, colliderBuilderBuild(gc), ground);

long car = vehicleControllerCreate(world, 1, 1.0, 0.3, 2.0, 0, 0, 1.0, 0);
if (car == 4294967295L) throw new IllegalStateException("vehicle failed");
int vid = car < 0 ? 0 : (int) car;   // dense id 0 is reported as -1
for (int i = 0; i < 4; i++) {
    int wheel = vehicleControllerAddWheel(world, vid,
            i < 2 ? -0.9 : 0.9, 0, i % 2 == 0 ? -1.5 : 1.5,
            0, -1, 0, 0, 0, -1, 0.3, 0.4, 24, 0.8, 0.8, 1.5, 0.3, 6000, 0.5);
    if (wheel < 0) throw new IllegalStateException("wheel: " + abiLastErrorCode());
}

long tire = tireModelCreate(world, vid, 4);
if (tire == 4294967295L) throw new IllegalStateException("tire failed");
int tid = tire < 0 ? 0 : (int) tire;  // same dense-id sentinel collision as vid
for (int w = 0; w < 4; w++)
    if (!tireModelSetParams(world, tid, w, 1.4, 1.3, 0.12, 0.15, 0.85, 1.2))
        throw new IllegalStateException("params: " + abiLastErrorCode());

try (Arena arena = Arena.ofConfined()) {
    MemorySegment fx = arena.allocate(ValueLayout.JAVA_DOUBLE);
    MemorySegment fy = arena.allocate(ValueLayout.JAVA_DOUBLE);

    for (int i = 0; i < 90; i++) {                      // settle
        worldStep(world, DT);
        vehicleControllerUpdate(world, vid, DT);
        tireModelUpdate(world, tid, DT);
    }

    for (int w = 0; w < 2; w++) vehicleControllerSetSteering(world, vid, w, 0.12);
    for (int w = 2; w < 4; w++) vehicleControllerSetEngineForce(world, vid, w, 1200);
    for (int i = 0; i < 180; i++) {                     // corner
        worldStep(world, DT);
        vehicleControllerUpdate(world, vid, DT);
        tireModelUpdate(world, tid, DT);
    }

    if (!tireModelGetForces(world, tid, 0, fx.address(), fy.address()))
        throw new IllegalStateException("forces: " + abiLastErrorCode());
    System.out.printf("corner front: fx=%.1f N fy=%.1f N%n",
            fx.get(ValueLayout.JAVA_DOUBLE, 0), fy.get(ValueLayout.JAVA_DOUBLE, 0));

    for (int w = 0; w < 4; w++) {
        vehicleControllerSetEngineForce(world, vid, w, 0);
        vehicleControllerSetSteering(world, vid, w, 0);
        vehicleControllerSetBrake(world, vid, w, 1.0e9);
    }
    for (int i = 0; i < 10; i++) {                      // still rolling
        worldStep(world, DT);
        vehicleControllerUpdate(world, vid, DT);
        tireModelUpdate(world, tid, DT);
    }
    tireModelGetForces(world, tid, 2, fx.address(), fy.address());
    System.out.printf("brake rolling: fx=%.1f N%n", fx.get(ValueLayout.JAVA_DOUBLE, 0));
    for (int i = 0; i < 180; i++) {                     // stopped
        worldStep(world, DT);
        vehicleControllerUpdate(world, vid, DT);
        tireModelUpdate(world, tid, DT);
    }
    tireModelGetForces(world, tid, 2, fx.address(), fy.address());
    System.out.printf("brake at rest: fx=%.1f N%n", fx.get(ValueLayout.JAVA_DOUBLE, 0));
}
tireModelRemove(world, tid);
vehicleControllerDestroy(world, vid);
worldDestroy(world);"##;

const TI_MAIN_FFM: &str = r##"// The host already owns `MemorySegment world` and `int vid` from T·6, plus its
// downcall handles for world_step / vehicle_controller_update / the controls.
Linker linker = Linker.nativeLinker();
SymbolLookup lib = SymbolLookup.libraryLookup(args[0], arena);   // same cdylib

// struct Bool is one byte, returned by value; mirror it as a group layout.
MemoryLayout BOOL = MemoryLayout.structLayout(ValueLayout.JAVA_BYTE);

MethodHandle supportsFfm = linker.downcallHandle(lib.find("abi_supports_ffm").orElseThrow(),
        FunctionDescriptor.of(BOOL));
if (((MemorySegment) supportsFfm.invokeExact()).get(ValueLayout.JAVA_BYTE, 0) == 0)
    throw new IllegalStateException("not an FFM-capable build");

MethodHandle create = linker.downcallHandle(lib.find("tire_model_create").orElseThrow(),
        FunctionDescriptor.of(ValueLayout.JAVA_INT, ValueLayout.ADDRESS,
                ValueLayout.JAVA_INT, ValueLayout.JAVA_INT));
MethodHandle setParams = linker.downcallHandle(lib.find("tire_model_set_params").orElseThrow(),
        FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                ValueLayout.JAVA_INT, ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE,
                ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE, ValueLayout.JAVA_DOUBLE,
                ValueLayout.JAVA_DOUBLE));
MethodHandle update = linker.downcallHandle(lib.find("tire_model_update").orElseThrow(),
        FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                ValueLayout.JAVA_DOUBLE));
MethodHandle getForces = linker.downcallHandle(lib.find("tire_model_get_forces").orElseThrow(),
        FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT,
                ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.ADDRESS));
MethodHandle remove = linker.downcallHandle(lib.find("tire_model_remove").orElseThrow(),
        FunctionDescriptor.of(BOOL, ValueLayout.ADDRESS, ValueLayout.JAVA_INT));

int tire = (int) create.invokeExact(world, vid, 4);
if (tire == -1) throw new IllegalStateException("tire_model_create failed");
for (int w = 0; w < 4; w++) {
    MemorySegment r = (MemorySegment) setParams.invokeExact(world, tire, w,
            1.4, 1.3, 0.12, 0.15, 0.85, 1.2);
    if (r.get(ValueLayout.JAVA_BYTE, 0) == 0)
        throw new IllegalStateException("tire_model_set_params failed");
}

MemorySegment fx = arena.allocate(ValueLayout.JAVA_DOUBLE);
MemorySegment fy = arena.allocate(ValueLayout.JAVA_DOUBLE);

// The host steers the front pair and drives the rear pair, then steps the car;
// stepCar is its existing world_step + vehicle_controller_update pair.
for (int i = 0; i < 180; i++) {
    stepCar(world, vid);
    ((MemorySegment) update.invokeExact(world, tire, 1.0 / 60.0))
            .get(ValueLayout.JAVA_BYTE, 0);
}
if (((MemorySegment) getForces.invokeExact(world, tire, 0, fx, fy))
        .get(ValueLayout.JAVA_BYTE, 0) == 0)
    throw new IllegalStateException("tire_model_get_forces failed");
System.out.printf("corner front: fx=%.1f N fy=%.1f N%n",
        fx.get(ValueLayout.JAVA_DOUBLE, 0), fy.get(ValueLayout.JAVA_DOUBLE, 0));

// After the host sets engine 0 and brake 1e9 on every wheel, read again.
for (int i = 0; i < 10; i++) {
    stepCar(world, vid);
    MemorySegment updated = (MemorySegment) update.invokeExact(world, tire, 1.0 / 60.0);
}
if (((MemorySegment) getForces.invokeExact(world, tire, 2, fx, fy))
        .get(ValueLayout.JAVA_BYTE, 0) != 0)
    System.out.printf("brake rolling: fx=%.1f N%n", fx.get(ValueLayout.JAVA_DOUBLE, 0));

MemorySegment removed = (MemorySegment) remove.invokeExact(world, tire);"##;

/// Tire model — configure a Pacejka-style tire, drive a corner and a braking
/// test on the ray-cast vehicle, and read the force response back.
///
/// The prose is in `i18n/locales/*.ftl` (`ti-*`); the five C entries and five
/// JNI names below are the published surface in `rigid_body.h` and
/// `mps-jni/src/rapier/{lifecycle,state,simulate}/tire_model.rs`.
pub fn TireTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-tire", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ti-tag") } }
                h1 { class: "page-title", { t!("ti-title") } }
                p { class: "page-desc", { t!("ti-desc") } }
            }
            div { class: "page-index", "T·44" }
        }

        // ── 1. What the tire model is ───────────────────────────────────
        div { class: "section-card",
            h2 { class: "section-heading", { t!("ti-s1-title") } }
            p { class: "p-lead", { t!("ti-s1-p1") } }
            p { class: "p-muted", { t!("ti-s1-p2") } }
            p { class: "p-muted", { t!("ti-s1-p3") } }
        }

        // ── 2. Parameters and curves ────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s2-title") } }
            p { class: "p-lead", { t!("ti-s2-p1") } }
            p { class: "p-muted", { t!("ti-s2-p2") } }
            p { class: "p-muted", { t!("ti-s2-p3") } }
            p { class: "p-muted", { t!("ti-s2-p4") } }
        }

        // ── 3. The worked example, in all three bindings ────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s3-title") } }
            p { class: "p-lead", { t!("ti-s3-p1") } }
            p { class: "p-muted", { t!("ti-s3-p2") } }
            p { class: "p-muted", { t!("ti-s3-p3") } }

            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { TI_MAIN_C } } }
                pre { "data-lang": "jni", code { { TI_MAIN_JNI } } }
                pre { "data-lang": "ffm", code { { TI_MAIN_FFM } } }
            }

            p { class: "p-note", { t!("ti-s3-p4") } }
        }

        // ── 4. Reading the forces back ──────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s4-title") } }
            p { class: "p-lead", { t!("ti-s4-p1") } }
            p { class: "p-muted", { t!("ti-s4-p2") } }
            p { class: "p-muted", { t!("ti-s4-p3") } }
            p { class: "p-muted", { t!("ti-s4-p4") } }
        }

        // ── 5. Compared with the ray-cast controller ────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s5-title") } }
            p { class: "p-lead", { t!("ti-s5-p1") } }
            p { class: "p-muted", { t!("ti-s5-p2") } }
            div { class: "callout-note",
                p { { t!("ti-s5-p3") } }
            }
            p { class: "p-muted", { t!("ti-s5-p4") } }
        }

        // ── 6. Failure modes and field notes ────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ti-s6-title") } }
            ul { class: "ul-plain",
                li { { t!("ti-s6-ul1") } }
                li { { t!("ti-s6-ul2") } }
                li { { t!("ti-s6-ul3") } }
                li { { t!("ti-s6-ul4") } }
                li { { t!("ti-s6-ul5") } }
                li { { t!("ti-s6-ul6") } }
                li { { t!("ti-s6-ul7") } }
            }
        }

        }
    }
}
