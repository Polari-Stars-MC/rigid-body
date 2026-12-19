use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, not in `rsx!` string literals: a
// literal inside `rsx!` is parsed as a format string, so the braces in the Rust
// snippets would start an interpolation. Interpolating the constant as an
// expression renders the text verbatim.

const EP_DEPTH_RS: &str = r##"use mps_formula::astrophysics::transit_depth;
use mps_formula::celestial_data::SUN_EQ_RADIUS;
use mps_formula::exoplanets::EARTH_RADIUS_M;

// TRAPPIST-1 e: 0.920 Earth radii around a star of 0.1192 solar radii. Both
// numbers come from this repository's own tables, not from this page:
// exoplanets::EXOPLANETS and galaxy_data::NEARBY_STARS.
let planet = 0.920 * EARTH_RADIUS_M;     // 5_867_852 m
let star = 0.1192 * SUN_EQ_RADIUS;       // 82_927_440 m (SUN_EQ_RADIUS = 695_700_000)

let depth = transit_depth(planet, star).expect("star radius above zero");
println!("delta = {depth:.7} = {:.0} ppm", depth * 1e6);
// delta = 0.0050068 = 5007 ppm"##;

const EP_RV_RS: &str = r##"use mps_formula::astrophysics::radial_velocity_semi_amplitude;
use mps_formula::constants::M_SUN;
use mps_formula::exoplanets::EARTH_MASS_KG;

let planet = 0.692 * EARTH_MASS_KG;        // 4.1328e24 kg
let star = 0.0898 * M_SUN;                 // 1.7856e29 kg
let period = 6.101_013 * 86_400.0;         // 527_127.5 s
let inclination = 89.793_f64.to_radians(); // the entry takes radians, not degrees

let k = radial_velocity_semi_amplitude(planet, star, period, inclination)
    .expect("positive masses and period");
println!("K = {k:.4} m/s = {:.1} cm/s", k * 100.0);
// K = 1.2076 m/s = 120.8 cm/s"##;

const EP_HZ_RS: &str = r##"use mps_formula::astrophysics::habitable_zone_boundaries;

// TRAPPIST-1 radiates 5.53e-4 of the Sun's luminosity (galaxy_data::NEARBY_STARS).
let star = habitable_zone_boundaries(0.000_553).expect("positive luminosity");
let sun = habitable_zone_boundaries(1.0).expect("positive luminosity");

println!("TRAPPIST-1  {:.5} .. {:.5} au", star.0, star.1);
println!("Sun         {:.4} .. {:.4} au", sun.0, sun.1);
// TRAPPIST-1  0.02242 .. 0.03230 au
// Sun         0.9535 .. 1.3736 au
// The planet of section 1 sits at 0.02928285 au: inside both edges."##;

const EP_CURVE_RS: &str = r##"// No entry in mps-formula models a transit light curve; transit_depth() is only
// the bottom of it. The uniform-disc model below is host code, and the two
// numbers it needs are geometry.
use mps_formula::celestial_data::SUN_EQ_RADIUS;
use mps_formula::constants::AU;
use std::f64::consts::PI;

// Fraction of the stellar disc hidden when the planet's centre is z stellar
// radii from the star's centre and the planet's radius is k stellar radii.
fn blocked(z: f64, k: f64) -> f64 {
    if z >= 1.0 + k {
        return 0.0;                       // no contact
    }
    if k >= 1.0 && z <= k - 1.0 {
        return 1.0;                       // the stellar disc is wholly covered
    }
    if k < 1.0 && z <= 1.0 - k {
        return k * k;                     // the planet sits inside the disc
    }
    let ca = ((z * z + k * k - 1.0) / (2.0 * z * k)).clamp(-1.0, 1.0).acos();
    let cb = ((z * z + 1.0 - k * k) / (2.0 * z)).clamp(-1.0, 1.0).acos();
    let tri = 0.5 * ((-z + k + 1.0) * (z + k - 1.0) * (z - k + 1.0) * (z + k + 1.0)).sqrt();
    (k * k * ca + cb - tri) / PI          // the lens where the two discs overlap
}

let a_over_rs = (0.029_282_85 * AU) / (0.1192 * SUN_EQ_RADIUS); // 52.825
let k = 0.070_759;                                              // Rp / Rs
let b = a_over_rs * 89.793_f64.to_radians().cos();             // impact parameter
let period = 527_127.5;

// The flat bottom lasts while |z| < 1 - k; the total duration T14 stretches to
// the chord sqrt((1 + k)^2 - b^2), measured in stellar radii.
let t14 = (period / PI) * (((1.0 + k).powi(2) - b * b).sqrt() / a_over_rs).asin();
println!("k {k:.6}, b {b:.6}, T14 {:.4} h", t14 / 3600.0);

for z in [0.0, 0.98, 1.0, 1.05, 1.10] {
    println!("z {z:.2}  flux {:.6}", 1.0 - blocked(z, k));
}
// k 0.070759, b 0.190848, T14 0.9297 h
// z 0.00  flux 0.994993
// z 0.98  flux 0.996641
// z 1.00  flux 0.997534
// z 1.05  flux 0.999557
// z 1.10  flux 1.000000"##;

const EP_MAIN_C: &str = r##"// ExoplanetYear.c - the engine half: a star as an n-body source, its planet as a
// satellite, and one orbital period of motion.
// cosmos.h only: rigid_body.h declares a second struct Bool, so the two
// published headers cannot share a translation unit.
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define G_C       6.67430e-11
#define AU_M      1.495978707e11
#define SUN_KG    1.98847e30
#define EARTH_KG  5.9722e24
#define EARTH_M   6.3781e6

int main(void) {
    const double m_star   = 0.0898 * SUN_KG;      /* TRAPPIST-1 */
    const double m_planet = 0.692  * EARTH_KG;    /* TRAPPIST-1 e */
    const double a        = 0.02928285 * AU_M;    /* semi-major axis */
    const double r_planet = 0.920  * EARTH_M;
    const double v_circ   = sqrt(G_C * m_star / a);   /* 52.2 km/s */
    const double period   = 6.101013 * 86400.0;
    const double dt       = 10.0;                 /* s; the step cap is 10 */

    /* dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening */
    struct CosmosWorld *world = cosmos_world_create(dt, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world failed\n"); return 1; }

    /* A fixed body plus its mass is a gravity source: it never moves. */
    struct CosmosRigidBodyBuilder *star = cosmos_fixed_body_builder(0.0, 0.0, 0.0);
    uint64_t center = cosmos_world_insert_body_as_gravity_source(world, star, m_star);
    if (center == 0) { printf("star failed\n"); return 1; }

    uint64_t planet = cosmos_world_insert_body(world,
        cosmos_satellite_builder(m_planet, a, 0.0, 0.0, 0.0, v_circ, 0.0, r_planet));
    if (planet == 0) { printf("planet failed\n"); return 1; }

    long steps = (long)(period / dt + 0.5);
    long sample = (steps / 4) > 0 ? (steps / 4) : 1;
    for (long step = 1; step <= steps; step++) {
        /* -1 is Substepped, not a refusal: only -2, -3, -4 and the panic
           sentinel mean nothing was advanced. */
        if (cosmos_world_step(world, dt) < -1) { printf("step rejected\n"); return 1; }
        if (step % sample == 0) {
            struct Vec3 p, v;
            cosmos_body_translation_out(world, planet, &p);
            cosmos_body_linvel_out(world, planet, &v);
            printf("step %ld: r %.0f km, v %.0f m/s\n", step,
                   sqrt(p.x * p.x + p.y * p.y + p.z * p.z) / 1e3,
                   sqrt(v.x * v.x + v.y * v.y + v.z * v.z));
        }
    }
    cosmos_world_destroy(world);
    return 0;
}"##;

const EP_MAIN_JNI: &str = r##"// ExoplanetYearJni.java - the same scene through the published JNI surface.
import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class ExoplanetYearJni {
    private static final double G = 6.67430e-11;
    private static final double AU = 1.495978707e11;
    private static final double SUN_KG = 1.98847e30;
    private static final double EARTH_KG = 5.9722e24;
    private static final double EARTH_M = 6.3781e6;

    public static void main(String[] args) {
        System.load(args[0]);                        // the mps-jni cdylib

        double mStar = 0.0898 * SUN_KG;              // TRAPPIST-1
        double mPlanet = 0.692 * EARTH_KG;           // TRAPPIST-1 e
        double a = 0.02928285 * AU;                  // semi-major axis
        double rPlanet = 0.920 * EARTH_M;
        double vCirc = Math.sqrt(G * mStar / a);     // 52.2 km/s
        double dt = 10.0;                            // s; the step cap is 10

        // dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening
        long world = cosmosWorldCreate(dt, 8, 0, 2, 1, 0.0);
        if (world < 0) throw new IllegalStateException("world: " + abiLastErrorCode());

        // A fixed body plus its mass is a gravity source: it never moves.
        long star = cosmosFixedBodyBuilder(0, 0, 0);
        long center = cosmosWorldInsertBodyAsGravitySource(world, star, mStar);
        if (center < 0) throw new IllegalStateException("star: " + abiLastErrorCode());

        long planet = cosmosWorldInsertBody(world,
                cosmosSatelliteBuilder(mPlanet, a, 0, 0, 0, vCirc, 0, rPlanet));
        if (planet < 0) throw new IllegalStateException("planet: " + abiLastErrorCode());

        long steps = Math.round(6.101013 * 86400.0 / dt);
        long sample = Math.max(steps / 4, 1);
        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24);    // Vec3 = 3 x f64
            for (long step = 1; step <= steps; step++) {
                // -1 is Substepped; -2, -3 and -4 are the rejected steps.
                int rc = cosmosWorldStep(world, dt);
                if (rc < -1) throw new IllegalStateException("step: " + abiLastErrorCode());
                if (step % sample == 0 && cosmosBodyTranslationOut(world, planet, p.address()) == 1) {
                    double x = p.get(ValueLayout.JAVA_DOUBLE, 0);
                    double y = p.get(ValueLayout.JAVA_DOUBLE, 8);
                    double z = p.get(ValueLayout.JAVA_DOUBLE, 16);
                    System.out.printf("step %d: r %.0f km%n", step,
                            Math.sqrt(x * x + y * y + z * z) / 1e3);
                }
            }
        } finally {
            cosmosWorldDestroy(world);
        }
    }
}"##;

const EP_MAIN_FFM: &str = r##"// ExoplanetYearFfm.java - the same scene with no generated wrapper: the C names
// are resolved by hand and struct Bool is one byte.
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class ExoplanetYearFfm {
    private static final Linker LINKER = Linker.nativeLinker();

    private static MethodHandle fn(SymbolLookup lookup, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lookup.find(name).orElseThrow(), fd);
    }

    public static void main(String[] args) throws Throwable {
        System.load(args[0]);                        // the mps-jni cdylib
        SymbolLookup lookup = SymbolLookup.loaderLookup();

        // The probe ships with the mps-ffm layer; it returns struct Bool, one byte.
        if ((byte) fn(lookup, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE))
                .invokeExact() == 0)
            throw new IllegalStateException("this cdylib is not FFM-capable");

        double mStar = 0.0898 * 1.98847e30;
        double mPlanet = 0.692 * 5.9722e24;
        double a = 0.02928285 * 1.495978707e11;
        double rPlanet = 0.920 * 6.3781e6;
        double vCirc = Math.sqrt(6.67430e-11 * mStar / a);

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment world = (MemorySegment) fn(lookup, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE))
                    .invokeExact(10.0, 8, 0, 2, 1, 0.0);
            MemorySegment star = (MemorySegment) fn(lookup, "cosmos_fixed_body_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE))
                    .invokeExact(0.0, 0.0, 0.0);
            long center = (long) fn(lookup, "cosmos_world_insert_body_as_gravity_source",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_DOUBLE))
                    .invokeExact(world, star, mStar);
            MemorySegment planet = (MemorySegment) fn(lookup, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE))
                    .invokeExact(mPlanet, a, 0.0, 0.0, 0.0, vCirc, 0.0, rPlanet);
            long body = (long) fn(lookup, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS))
                    .invokeExact(world, planet);

            MethodHandle step = fn(lookup, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));
            MethodHandle position = fn(lookup, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MemorySegment p = arena.allocate(24);    // Vec3: 3 x f64

            long steps = Math.round(6.101013 * 86400.0 / 10.0);
            long sample = Math.max(steps / 4, 1);
            for (long stepIndex = 1; stepIndex <= steps; stepIndex++) {
                if ((int) step.invokeExact(world, 10.0) < -1)
                    throw new IllegalStateException("step rejected");
                if (stepIndex % sample == 0 && (int) position.invokeExact(world, body, p) == 1) {
                    double x = p.get(JAVA_DOUBLE, 0L);
                    double y = p.get(JAVA_DOUBLE, 8L);
                    double z = p.get(JAVA_DOUBLE, 16L);
                    System.out.printf("step %d: r %.0f km%n", stepIndex,
                            Math.sqrt(x * x + y * y + z * z) / 1e3);
                }
            }
            fn(lookup, "cosmos_world_destroy", FunctionDescriptor.ofVoid(ADDRESS))
                    .invokeExact(world);
        }
    }
}"##;

const EP_FORMULA_C: &str = r##"// ExoplanetFormulas.c - the three exoplanet entries of the C ABI. rigid_body.h
// only: cosmos.h declares its own struct Bool, so the two headers cannot share a
// translation unit.
#include "rigid_body.h"
#include <stdio.h>

int main(void) {
    double depth = 0.0, k_semi = 0.0, inner = 0.0, outer = 0.0;

    /* radii in metres: 0.920 Earth radii and 0.1192 solar radii */
    struct Bool a = astrophysics_transit_depth(5867852.0, 82927440.0, &depth);
    /* planet mass, star mass in kg, period in seconds, inclination in radians */
    struct Bool b = astrophysics_radial_velocity_semi_amplitude(
        4.1327624e24, 1.78564606e29, 527127.5232, 1.567183, &k_semi);
    /* luminosity in solar units; both outputs are in au */
    struct Bool c = astrophysics_habitable_zone_boundaries(0.000553, &inner, &outer);

    if (!a._0 || !b._0 || !c._0) {
        /* struct Bool is one byte: 0 is the refusal, and the slot says why */
        printf("refused: %s\n", error_code_name(last_error_code()));
        return 1;
    }
    printf("delta %.7f\nK %.4f m/s\nHZ %.5f .. %.5f au\n", depth, k_semi, inner, outer);
    return 0;
}"##;

const EP_MAIN_RUST: &str = r##"// exoplanet_year.rs - the same scene against the C ABI, declared by hand.
// cosmos.h only: rigid_body.h defines a second struct Bool, so one C
// translation unit cannot include both. Rust includes neither header; it
// declares the nine entries it calls and the two structs they exchange.
//
// Build: cargo build --release -p mps-jni
//        rustc exoplanet_year.rs --edition 2024 -L target/release -lmps

#[derive(Clone, Copy)]
#[repr(C)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// The ABI never publishes these layouts, so an empty field keeps the pointers
// typed without inventing a body.
#[repr(C)]
struct CosmosWorld {
    _opaque: [u8; 0],
}

#[repr(C)]
struct CosmosRigidBodyBuilder {
    _opaque: [u8; 0],
}

unsafe extern "C" {
    // dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening
    fn cosmos_world_create(dt: f64, solver_iterations: u32, ccd_substeps: u32,
                           orbit_integration: u32, verlet_substeps: u32,
                           n_body_softening_sq: f64) -> *mut CosmosWorld;
    fn cosmos_fixed_body_builder(px: f64, py: f64, pz: f64) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_satellite_builder(mass: f64, px: f64, py: f64, pz: f64,
                                vx: f64, vy: f64, vz: f64,
                                radius: f64) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body_as_gravity_source(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
        mass: f64,
    ) -> u64;
    fn cosmos_world_insert_body(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
    ) -> u64;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_translation_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_world_destroy(world: *mut CosmosWorld);
}

const G: f64 = 6.674_30e-11;
const AU: f64 = 1.495_978_707e11;
const SUN_KG: f64 = 1.988_47e30;
const EARTH_KG: f64 = 5.972_2e24;
const EARTH_M: f64 = 6.378_1e6;

fn main() {
    // TRAPPIST-1 and TRAPPIST-1 e.
    let m_star = 0.0898 * SUN_KG;
    let m_planet = 0.692 * EARTH_KG;
    let a = 0.029_282_85 * AU;
    let r_planet = 0.920 * EARTH_M;
    let v_circ = (G * m_star / a).sqrt();          // 52.2 km/s
    let period = 6.101_013 * 86_400.0;
    let dt = 10.0;                                 // s; the step cap is 10

    unsafe {
        let world = cosmos_world_create(dt, 8, 0, 2, 1, 0.0);
        if world.is_null() {
            panic!("world failed");
        }

        // A fixed body plus its mass is a gravity source: it never moves.
        let star = cosmos_fixed_body_builder(0.0, 0.0, 0.0);
        if cosmos_world_insert_body_as_gravity_source(world, star, m_star) == 0 {
            panic!("star failed");
        }

        let planet = cosmos_world_insert_body(world, cosmos_satellite_builder(
            m_planet, a, 0.0, 0.0, 0.0, v_circ, 0.0, r_planet));
        if planet == 0 {
            panic!("planet failed");
        }

        let steps = (period / dt + 0.5) as i64;
        let sample = (steps / 4).max(1);
        for step in 1..=steps {
            // -1 is Substepped, not a refusal: only -2, -3, -4 and the panic
            // sentinel mean nothing was advanced.
            if cosmos_world_step(world, dt) < -1 {
                panic!("step rejected");
            }
            if step % sample == 0 {
                let mut p = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
                let mut v = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
                cosmos_body_translation_out(world, planet, &mut p);
                cosmos_body_linvel_out(world, planet, &mut v);
                println!("step {step}: r {:.0} km, v {:.0} m/s",
                         (p.x * p.x + p.y * p.y + p.z * p.z).sqrt() / 1e3,
                         (v.x * v.x + v.y * v.y + v.z * v.z).sqrt());
            }
        }

        cosmos_world_destroy(world);
    }
}"##;

/// Detecting an exoplanet — a tutorial chapter.
///
/// The prose is in `i18n/locales/*.ftl` (`ep-*`); the code lives in the
/// constants above. Every formula entry named here is the published one
/// (`mps_formula::astrophysics`), and every C name is the generated header's.
pub fn ExoplanetTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-exoplanet", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ep-tag") } }
                h1 { class: "page-title", { t!("ep-title") } }
                p { class: "page-desc", { t!("ep-desc") } }
            }
            div { class: "page-index", "T·50" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("ep-intro") } }
        }

        // ── 1. Transit depth ────────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ep-s1-title") } }
            p { class: "p-lead", { t!("ep-s1-p1") } }
            div { class: "code-block",
                pre { code { { EP_DEPTH_RS } } }
            }
            p { class: "p-muted", { t!("ep-s1-p2") } }
            p { class: "p-muted", { t!("ep-s1-p3") } }
        }

        // ── 2. Radial-velocity semi-amplitude ───────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ep-s2-title") } }
            p { class: "p-lead", { t!("ep-s2-p1") } }
            div { class: "code-block",
                pre { code { { EP_RV_RS } } }
            }
            p { class: "p-muted", { t!("ep-s2-p2") } }
            p { class: "p-muted", { t!("ep-s2-p3") } }
        }

        // ── 3. Habitable-zone boundaries ────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ep-s3-title") } }
            p { class: "p-lead", { t!("ep-s3-p1") } }
            div { class: "code-block",
                pre { code { { EP_HZ_RS } } }
            }
            p { class: "p-muted", { t!("ep-s3-p2") } }
            p { class: "p-muted", { t!("ep-s3-p3") } }
        }

        // ── 4. The light curve from the impact parameter ────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ep-s4-title") } }
            p { class: "p-lead", { t!("ep-s4-p1") } }
            div { class: "code-block",
                pre { code { { EP_CURVE_RS } } }
            }
            p { class: "p-muted", { t!("ep-s4-p2") } }
            p { class: "p-muted", { t!("ep-s4-p3") } }
        }

        // ── 5. Planet and star in cosmos ────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ep-s5-title") } }
            p { class: "p-lead", { t!("ep-s5-p1") } }

            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { EP_MAIN_C } } }
                pre { "data-lang": "jni", code { { EP_MAIN_JNI } } }
                pre { "data-lang": "ffm", code { { EP_MAIN_FFM } } }
                pre { "data-lang": "rust", code { { EP_MAIN_RUST } } }
            }

            p { class: "p-muted", { t!("ep-s5-p2") } }
            div { class: "callout-note",
                p { { t!("ep-s5-note") } }
            }
        }

        // ── 6. Where it is pure formula ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ep-s6-title") } }
            p { class: "p-lead", { t!("ep-s6-p1") } }
            div { class: "code-block",
                pre { code { { EP_FORMULA_C } } }
            }
            p { class: "p-muted", { t!("ep-s6-p2") } }
            div { class: "callout-note",
                p { { t!("ep-s6-note") } }
            }
        }

        }
    }
}
