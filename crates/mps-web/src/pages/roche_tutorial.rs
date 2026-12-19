use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a C or Java brace would start an interpolation. Every
// C name below is a published entry of the generated headers (`rigid_body.h`
// for the core half, `cosmos.h` for the space half), and every Java name is a
// published entry of `MPSNative` (mps-jni).
//
// The two C halves are separate programs on purpose: both published headers
// typedef struct Bool, so one translation unit cannot include both. The JVM
// surfaces do not have that constraint, so the JNI and FFM variants do the whole
// hand-off in one process.

const RO_S1_C: &str = r##"// The formula half: one call, two out-pointers. Header: rigid_body.h.
#include <stdio.h>
#include "rigid_body.h"              // also publishes G (6.67430e-11)

#define MARS_RADIUS 3396190.0        // MARS_EQ_RADIUS, metres
#define MARS_GM     4.282837362e13   // MARS_GM, m^3 / s^2

// The primary's mean density, the same ratio cosmos_roche_limit_for derives
// from the registered central body's equatorial_radius and gm.
double mars_volume = (4.0 / 3.0) * 3.141592653589793 *
        MARS_RADIUS * MARS_RADIUS * MARS_RADIUS;
double mars_density = (MARS_GM / G) / mars_volume;      // 3910.8 kg/m^3

double fluid = 0.0, rigid = 0.0;
struct Bool ok = astrophysics_roche_limit(MARS_RADIUS, mars_density,
                                          500.0,       // comet density, kg/m^3
                                          &fluid, &rigid);
if (!ok._0) {
    // last_error_code() is ERR_INVALID_ARGUMENT (2) for a non-finite or
    // non-positive argument, ERR_NULL_POINTER (1) for a null out-pointer.
}
// fluid = 2.44 * R * (rho_p / rho_s)^(1/3) = 1.6449e7 m
// rigid = 1.26 * R * (rho_p / rho_s)^(1/3) = 8.4943e6 m
printf("fluid %.4e m, rigid %.4e m\n", fluid, rigid);"##;

const RO_S2_C: &str = r##"// The space half: Mars at the origin, a comet on an eccentric orbit, and the
// report evaluated at the pose each step leaves behind. Header: cosmos.h only.
#include <math.h>
#include <stdio.h>
#include "cosmos.h"

#define DT 1.0
// dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening
struct CosmosWorld *space = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
if (!space) return 1;

// 5 is Mars in the built-in table. The central body supplies the radius and GM
// the report reads; the celestial source installs its gravity field.
if (!cosmos_world_set_central_body(space, 5)) return 1;
if (cosmos_world_add_celestial(space, 5, 0) < 0) return 1;

// Apoapsis 2.0e7 m with 1270 m/s tangential: vis-viva gives a = 1.6041e7 m,
// e = 0.2468, periapsis 1.2082e7 m and a period of 61682 s.
uint64_t comet = cosmos_world_insert_body(space,
        cosmos_satellite_builder(1.6755e13,          // mass, kg
                                 2.0e7, 0.0, 0.0,     // position, m
                                 0.0, 1270.0, 0.0,    // velocity, m/s
                                 2000.0));           // radius, m
if (comet == 0) return 1;                             // 0 is never a real handle

struct RocheLimitReport report;
for (;;) {
    if (cosmos_roche_limit_for(space, comet, 500.0, &report) != 0) return 1;
    if (report.inside_fluid_limit._0) break;          // the crossing frame
    if (cosmos_world_step(space, DT) < 0) return 1;   // < 0 = skipped step
}

struct Vec3 p;
if (cosmos_body_translation_out(space, comet, &p) != 1) return 1;
printf("crossed at %.4e m: fluid %.4e m, rigid %.4e m, inside rigid %d\n",
       sqrt(p.x * p.x + p.y * p.y + p.z * p.z),
       report.fluid_roche_limit, report.rigid_roche_limit,
       report.inside_rigid_limit._0);"##;

const RO_S4_C: &str = r##"// The core half: a DEM cloud is the comet, and the only field core can hold is
// one constant acceleration. Header: rigid_body.h only.
#include <stdio.h>
#include "rigid_body.h"

#define R_COMET  2000.0     // metres
#define N_GRAINS 2109       // 17^3 lattice cells inside 2000 m at 250 m spacing

// Mars's field at the crossing radius, GM / r^2 = 0.1583 m/s^2 toward -x.
struct WorldHandle *world = world_create((struct Vec3){ -0.1583, 0.0, 0.0 });

uint32_t comet = granular_create(world,
        (struct Vec3){ -0.1583, 0.0, 0.0 },   // one acceleration for every grain
        120.0,                                // particle_radius, the contact radius
        1.0e9,                                // normal_stiffness, N/m
        2.0e6,                                // normal_damping, N*s/m
        0.6,                                  // friction, the Coulomb cap
        0.3);                                 // tangential_damping, 0..1
if (comet == UINT32_MAX) return 1;            // the dense-id sentinel

// 2109 grains of 1.6755e13 / 2109 = 7.945e9 kg each. The hand-off velocity is
// the tide's acceleration times a one-hour window, linear in the offset:
// dv = 0.1386 m/s at the outer edge, negative on the side facing Mars.
for (int ix = -8; ix <= 8; ++ix)
    for (int iy = -8; iy <= 8; ++iy)
        for (int iz = -8; iz <= 8; ++iz) {
            if (ix * ix + iy * iy + iz * iz > 64) continue;   // (8 * 250 m)^2
            double x = 250.0 * ix, y = 250.0 * iy, z = 250.0 * iz;
            double dv = 0.1386 * (x / R_COMET);
            if (granular_add_particle(world, comet, x, y, z,
                    dv, 0.0, 0.0,       // the barycentric frame, tide only
                    7.945e9,            // grain mass, kg
                    120.0)              // grain radius, m
                    == UINT32_MAX) return 1;
        }

// granular_step is the manual substep loop; world_step ticks the same body too,
// so doing both in one frame would advance the cloud twice.
for (int frame = 0; frame < 7200; ++frame)
    if (!granular_step(world, comet, 0.5)._0) return 1;   // one hour"##;

const RO_S4_COUNT_C: &str = r##"// The count, continuing the block above. The ABI counts grains, not fragments,
// and there is no clustering entry: a grain is this page's fragment, and any
// larger grouping is the caller's own reading of the positions.
uint32_t grains = granular_particle_count(world, comet);   // 2109
if (grains == UINT32_MAX) return 1;                        // unknown id

// Two-stage read: capacity 0 writes nothing and still answers the real total.
uint32_t total = granular_read_particles(world, comet, NULL, NULL, 0);
static struct Vec3 pos[N_GRAINS];
if (granular_read_particles(world, comet, pos, NULL, grains) != total) return 1;

// The centroid, so the uniform gravity's translation drops out of the test.
struct Vec3 c = { 0.0, 0.0, 0.0 };
for (uint32_t i = 0; i < total; ++i) {
    c.x += pos[i].x; c.y += pos[i].y; c.z += pos[i].z;
}
c.x /= (double) total; c.y /= (double) total; c.z /= (double) total;

// Fragments: the grains that left the comet's original outline.
uint32_t fragments = 0;
for (uint32_t i = 0; i < total; ++i) {
    double dx = pos[i].x - c.x, dy = pos[i].y - c.y, dz = pos[i].z - c.z;
    if (dx * dx + dy * dy + dz * dz > R_COMET * R_COMET) ++fragments;
}
printf("%u grains, %u outside the original outline after one hour\n",
       total, fragments);"##;

const RO_MAIN_C: &str = r##"// The core half of the hand-off, one translation unit, rigid_body.h only.
// The cosmos half printed these numbers; the two headers typedef struct Bool
// as well, so a C host cannot put both halves in one file.
#include <stdio.h>
#include "rigid_body.h"

int main(void) {
    const double g_local = 0.1583;   // GM / r^2 at 1.6449e7 m, m/s^2
    const double dv_edge = 0.1386;   // tide * 3600 s, m/s at the 2 km edge

    struct WorldHandle *world = world_create((struct Vec3){ -g_local, 0.0, 0.0 });
    uint32_t comet = granular_create(world, (struct Vec3){ -g_local, 0.0, 0.0 },
            120.0, 1.0e9, 2.0e6, 0.6, 0.3);
    if (comet == UINT32_MAX) return 1;

    // The first grain on the near side carries the full tidal stretch.
    if (granular_add_particle(world, comet, -2000.0, 0.0, 0.0,
            -dv_edge, 0.0, 0.0, 7.945e9, 120.0) == UINT32_MAX) return 1;

    // The hand-off count: the comet became this many pieces.
    uint32_t grains = granular_particle_count(world, comet);
    printf("%u grains after the hand-off\n", grains);
    world_destroy(world);
    return 0;
}"##;

const RO_MAIN_JNI: &str = r##"// RocheJni.java -- both worlds in one process: the mps-jni cdylib carries the
// cosmos and the core entries, so no header collision exists on this side.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class RocheJni {
    public static void main(String[] args) {
        try (Arena arena = Arena.ofConfined()) {
            long space = cosmosWorldCreate(1.0, 8, 0, 2, 1, 0.0);   // Yoshida4
            if (space < 0) throw new IllegalStateException("cosmosWorldCreate");
            if (!cosmosWorldSetCentralBody(space, 5))                  // Mars
                throw new IllegalStateException("central body");
            if (cosmosWorldAddCelestial(space, 5, 0) < 0)
                throw new IllegalStateException("celestial");

            long comet = cosmosWorldInsertBody(space, cosmosSatelliteBuilder(
                    1.6755e13, 2.0e7, 0, 0, 0, 1270.0, 0, 2000.0));
            if (comet < 0) throw new IllegalStateException("insertBody");

            // RocheLimitReport is 24 bytes: 2 doubles, then 2 one-byte Bools.
            MemorySegment report = arena.allocate(24);
            while (true) {
                if (cosmosRocheLimitFor(space, comet, 500.0, report.address()) != 0)
                    throw new IllegalStateException("rocheLimitFor: " + abiLastErrorCode());
                if (report.get(ValueLayout.JAVA_BYTE, 16) != 0) break;  // inside_fluid_limit
                if (cosmosWorldStep(space, 1.0) < 0) throw new IllegalStateException("step");
            }
            System.out.printf("fluid %.4e m, rigid %.4e m%n",
                    report.get(ValueLayout.JAVA_DOUBLE, 0),
                    report.get(ValueLayout.JAVA_DOUBLE, 8));

            // Hand-off: the same numbers, a second world, no shared pointer.
            long world = worldCreate(-0.1583, 0, 0);
            long created = softGranularCreate(world, -0.1583, 0, 0,
                    120.0, 1.0e9, 2.0e6, 0.6, 0.3);
            if (created < 0) throw new IllegalStateException("granular: " + abiLastErrorCode());
            int cloud = (int) created;      // the softGranular* entries take an int id

            softGranularAddParticle(world, cloud, -2000.0, 0, 0, -0.1386, 0, 0, 7.945e9, 120.0);
            long grains = softGranularParticleCount(world, cloud);
            System.out.printf("%d grains after the hand-off%n", grains);

            worldDestroy(world);
            cosmosWorldDestroy(space);
        }
    }
}"##;

const RO_MAIN_FFM: &str = r##"// RocheFfm.java -- the same hand-off with no JNI wrapper: Linker, SymbolLookup
// and MemorySegment, with abi_supports_ffm() probed before the first call.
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

public final class RocheFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));

    // struct RocheLimitReport: f64, f64, Bool(u8), Bool(u8), six bytes padding.
    private static final MemoryLayout REPORT = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("fluid_roche_limit"),
            JAVA_DOUBLE.withName("rigid_roche_limit"),
            JAVA_BYTE.withName("inside_fluid_limit"),
            JAVA_BYTE.withName("inside_rigid_limit"),
            MemoryLayout.paddingLayout(6));

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            // Probe first: struct Bool is one byte.
            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("no FFM surface in " + args[0]);

            MethodHandle cosmosWorldCreate = fn(lib, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle setCentral = fn(lib, "cosmos_world_set_central_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle addCelestial = fn(lib, "cosmos_world_add_celestial",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle satelliteBuilder = fn(lib, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle insertBody = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle roche = fn(lib, "cosmos_roche_limit_for",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, JAVA_DOUBLE, ADDRESS));
            MethodHandle cosmosStep = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));

            MemorySegment space = (MemorySegment) cosmosWorldCreate.invokeExact(
                    1.0, 8, 0, 2, 1, 0.0);
            if (space.address() == 0) throw new IllegalStateException("cosmos_world_create");
            if ((byte) setCentral.invokeExact(space, 5) != 1)
                throw new IllegalStateException("central body");
            if ((int) addCelestial.invokeExact(space, 5, 0) < 0)
                throw new IllegalStateException("celestial");

            // The body handle is the packed u64, not the builder address.
            long comet = (long) insertBody.invokeExact(space,
                    (MemorySegment) satelliteBuilder.invokeExact(1.6755e13,
                            2.0e7, 0.0, 0.0, 0.0, 1270.0, 0.0, 2000.0));
            if (comet == 0) throw new IllegalStateException("insertBody");

            MemorySegment report = arena.allocate(REPORT);
            while (true) {
                if ((int) roche.invokeExact(space, comet, 500.0, report) != 0)
                    throw new IllegalStateException("cosmos_roche_limit_for");
                if (report.get(JAVA_BYTE, 16) != 0) break;     // inside_fluid_limit
                if ((int) cosmosStep.invokeExact(space, 1.0) < 0)
                    throw new IllegalStateException("cosmos_world_step");
            }
            System.out.printf("fluid %.4e m, rigid %.4e m%n",
                    report.get(JAVA_DOUBLE, 0), report.get(JAVA_DOUBLE, 8));

            // The core half, same library, same process: numbers only.
            MethodHandle worldCreate = fn(lib, "world_create",
                    FunctionDescriptor.of(ADDRESS, VEC3));
            MethodHandle granularCreate = fn(lib, "granular_create",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, VEC3, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle addGrain = fn(lib, "granular_add_particle",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle countGrains = fn(lib, "granular_particle_count",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));

            MemorySegment gravity = arena.allocate(VEC3);
            gravity.set(JAVA_DOUBLE, 0, -0.1583);
            gravity.set(JAVA_DOUBLE, 8, 0.0);
            gravity.set(JAVA_DOUBLE, 16, 0.0);
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(gravity);
            int cloud = (int) granularCreate.invokeExact(world, gravity,
                    120.0, 1.0e9, 2.0e6, 0.6, 0.3);
            if (cloud == -1) throw new IllegalStateException("granular_create");
            addGrain.invokeExact(world, cloud, -2000.0, 0.0, 0.0,
                    -0.1386, 0.0, 0.0, 7.945e9, 120.0);
            System.out.println((int) countGrains.invokeExact(world, cloud)
                    + " grains after the hand-off");
        }
    }
}"##;

const RO_MAIN_RUST: &str = r##"// roche_handoff.rs - both halves in one process. Rust includes neither header,
// so there is no typedef collision: one struct Vec3 and one one-byte Bool are
// the whole shared vocabulary, and the host declares both libraries' entries.
//
// Build: cargo build --release -p mps-jni
//        rustc roche_handoff.rs --edition 2024 -L target/release -lmps

#[derive(Clone, Copy)]
#[repr(C)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// rigid_body.h and cosmos.h both typedef struct Bool as one uint8_t; in Rust
// the host declares it once and both libraries see the same layout.
#[derive(Clone, Copy)]
#[repr(C)]
struct Bool(u8);

// struct RocheLimitReport: two doubles, then two one-byte Bools; repr(C)
// keeps the six bytes of tail padding the C layout has.
#[repr(C)]
struct RocheLimitReport {
    fluid_roche_limit: f64,
    rigid_roche_limit: f64,
    inside_fluid_limit: Bool,
    inside_rigid_limit: Bool,
}

#[repr(C)]
struct CosmosWorld {
    _opaque: [u8; 0],
}

#[repr(C)]
struct CosmosRigidBodyBuilder {
    _opaque: [u8; 0],
}

#[repr(C)]
struct WorldHandle {
    _opaque: [u8; 0],
}

unsafe extern "C" {
    // cosmos.h: the approach orbit and the report.
    fn cosmos_world_create(dt: f64, solver_iterations: u32, ccd_substeps: u32,
                           orbit_integration: u32, verlet_substeps: u32,
                           n_body_softening_sq: f64) -> *mut CosmosWorld;
    fn cosmos_world_set_central_body(world: *mut CosmosWorld, id: i32) -> u8;
    fn cosmos_world_add_celestial(world: *mut CosmosWorld, celestial_id: i32,
                                  max_sh_degree: u32) -> i32;
    fn cosmos_satellite_builder(mass: f64, px: f64, py: f64, pz: f64,
                                vx: f64, vy: f64, vz: f64,
                                radius: f64) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body(world: *mut CosmosWorld,
                                builder: *mut CosmosRigidBodyBuilder) -> u64;
    fn cosmos_roche_limit_for(world: *const CosmosWorld, body: u64,
                              secondary_density: f64,
                              out: *mut RocheLimitReport) -> u32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_translation_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_world_destroy(world: *mut CosmosWorld);

    // rigid_body.h: the core half, a granular cloud of one grain.
    fn world_create(gravity: Vec3) -> *mut WorldHandle;
    fn granular_create(world: *mut WorldHandle, gravity: Vec3, particle_radius: f64,
                       normal_stiffness: f64, normal_damping: f64, friction: f64,
                       tangential_damping: f64) -> u32;
    fn granular_add_particle(world: *mut WorldHandle, id: u32, x: f64, y: f64, z: f64,
                             vx: f64, vy: f64, vz: f64, mass: f64, radius: f64) -> u32;
    fn granular_particle_count(world: *const WorldHandle, id: u32) -> u32;
    fn world_destroy(world: *mut WorldHandle);
}

fn main() {
    unsafe {
        // The cosmos half: Mars at the origin, a comet on an eccentric orbit.
        let space = cosmos_world_create(1.0, 8, 0, 2, 1, 0.0);
        if space.is_null() {
            panic!("cosmos_world_create");
        }
        if cosmos_world_set_central_body(space, 5) == 0 {        // 5 is Mars
            panic!("central body");
        }
        if cosmos_world_add_celestial(space, 5, 0) < 0 {
            panic!("celestial");
        }

        let comet = cosmos_world_insert_body(space, cosmos_satellite_builder(
            1.6755e13, 2.0e7, 0.0, 0.0, 0.0, 1270.0, 0.0, 2000.0));
        if comet == 0 {
            panic!("comet");
        }

        let mut report = RocheLimitReport {
            fluid_roche_limit: 0.0,
            rigid_roche_limit: 0.0,
            inside_fluid_limit: Bool(0),
            inside_rigid_limit: Bool(0),
        };
        loop {
            if cosmos_roche_limit_for(space, comet, 500.0, &mut report) != 0 {
                panic!("cosmos_roche_limit_for");
            }
            if report.inside_fluid_limit.0 != 0 {
                break;                                          // the crossing frame
            }
            if cosmos_world_step(space, 1.0) < 0 {
                panic!("step");
            }
        }

        let mut p = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        if cosmos_body_translation_out(space, comet, &mut p) != 1 {
            panic!("translation");
        }
        println!("crossed at {:.4e} m: fluid {:.4e} m, rigid {:.4e} m, inside rigid {}",
                 (p.x * p.x + p.y * p.y + p.z * p.z).sqrt(),
                 report.fluid_roche_limit, report.rigid_roche_limit,
                 report.inside_rigid_limit.0);
        cosmos_world_destroy(space);

        // The core half: the same numbers, a second world, no shared pointer.
        let gravity = Vec3 { x: -0.1583, y: 0.0, z: 0.0 };
        let world = world_create(gravity);
        if world.is_null() {
            panic!("world_create");
        }
        let cloud = granular_create(world, gravity, 120.0, 1.0e9, 2.0e6, 0.6, 0.3);
        if cloud == u32::MAX {
            panic!("granular_create");
        }
        // One grain carries the tidal stretch; the section-4 loop spawns 2109.
        if granular_add_particle(world, cloud, -2000.0, 0.0, 0.0,
                                 -0.1386, 0.0, 0.0, 7.945e9, 120.0) == u32::MAX {
            panic!("granular_add_particle");
        }
        println!("{} grains after the hand-off", granular_particle_count(world, cloud));
        world_destroy(world);
    }
}"##;

/// Tidal disruption at the Roche limit — the formula's two limits, the close
/// approach in cosmos, and the hand-off of the break-up to a granular comet in
/// core.
///
/// Prose lives in `i18n/locales/*.ftl` (`ro-*`); the code lives in the constants
/// above so a snippet can never be mangled by the i18n pipeline. The page crosses
/// the one dependency edge the workspace forbids, `mps-cosmos` -> `mps-core`, and
/// shows that it is crossed with numbers, not calls.
pub fn RocheTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-roche", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ro-tag") } }
                h1 { class: "page-title", { t!("ro-title") } }
                p { class: "page-desc", { t!("ro-desc") } }
            }
            div { class: "page-index", "T·51" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("ro-intro") } }
        }

        // ── 1. The two limits ───────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s1-title") } }
            p { class: "p-lead", { t!("ro-s1-p1") } }
            div { class: "code-block",
                pre { code { { RO_S1_C } } }
            }
            p { class: "p-muted", { t!("ro-s1-p2") } }
            p { class: "p-muted", { t!("ro-s1-p3") } }
        }

        // ── 2. The approach orbit ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s2-title") } }
            p { class: "p-lead", { t!("ro-s2-p1") } }
            div { class: "code-block",
                pre { code { { RO_S2_C } } }
            }
            p { class: "p-muted", { t!("ro-s2-p2") } }
            p { class: "p-muted", { t!("ro-s2-p3") } }
        }

        // ── 3. The hand-off ─────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s3-title") } }
            p { class: "p-lead", { t!("ro-s3-p1") } }

            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("ro-s3-th1") } }
                        th { { t!("ro-s3-th2") } }
                        th { { t!("ro-s3-th3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("ro-s3-r1c1") } }
                            td { { t!("ro-s3-r1c2") } }
                            td { { t!("ro-s3-r1c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r2c1") } }
                            td { { t!("ro-s3-r2c2") } }
                            td { { t!("ro-s3-r2c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r3c1") } }
                            td { { t!("ro-s3-r3c2") } }
                            td { { t!("ro-s3-r3c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r4c1") } }
                            td { { t!("ro-s3-r4c2") } }
                            td { { t!("ro-s3-r4c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r5c1") } }
                            td { { t!("ro-s3-r5c2") } }
                            td { { t!("ro-s3-r5c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r6c1") } }
                            td { { t!("ro-s3-r6c2") } }
                            td { { t!("ro-s3-r6c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r7c1") } }
                            td { { t!("ro-s3-r7c2") } }
                            td { { t!("ro-s3-r7c3") } }
                        }
                        tr {
                            td { { t!("ro-s3-r8c1") } }
                            td { { t!("ro-s3-r8c2") } }
                            td { { t!("ro-s3-r8c3") } }
                        }
                    }
                }
            }

            p { class: "p-muted", { t!("ro-s3-p2") } }
            p { class: "p-muted", { t!("ro-s3-p3") } }
            div { class: "callout-note",
                p { { t!("ro-s3-note") } }
            }
        }

        // ── 4. The comet made of grains ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s4-title") } }
            p { class: "p-lead", { t!("ro-s4-p1") } }
            div { class: "code-block",
                pre { code { { RO_S4_C } } }
            }
            p { class: "p-muted", { t!("ro-s4-p2") } }
            p { class: "p-muted", { t!("ro-s4-p3") } }
            div { class: "code-block",
                pre { code { { RO_S4_COUNT_C } } }
            }
            p { class: "p-muted", { t!("ro-s4-p4") } }
        }

        // ── 5. Three languages ──────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ro-s5-title") } }
            p { class: "p-lead", { t!("ro-s5-p1") } }

            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { RO_MAIN_C } } }
                pre { "data-lang": "jni", code { { RO_MAIN_JNI } } }
                pre { "data-lang": "ffm", code { { RO_MAIN_FFM } } }
                pre { "data-lang": "rust", code { { RO_MAIN_RUST } } }
            }

            div { class: "callout-note",
                p { { t!("ro-s5-note") } }
            }

            p { class: "p-muted", { t!("ro-s5-p2") } }
        }

        }
    }
}
