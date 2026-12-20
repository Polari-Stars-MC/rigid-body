use dioxus::prelude::*;
use dioxus_i18n::t;

const SB_JEANS_RS: &str = r##"use mps_formula::astrophysics::{jeans_length, jeans_mass};
use mps_formula::constants::M_SUN;

// ⟦10 K 的云，密度 1e-16 kg/m^3，平均分子量 2.33（H2 + He）。|A 10 K cloud at 1e-16 kg/m^3, mean molecular weight 2.33 (H2 + He).⟧
let m_j = jeans_mass(10.0, 1e-16, 2.33).expect("positive inputs");
let l_j = jeans_length(10.0, 1e-16, 2.33).expect("positive inputs");
println!("Jeans mass   {:.3e} kg = {:.2} Msun", m_j, m_j / M_SUN);
println!("Jeans length {:.3e} m  = {:.2} ly", l_j, l_j / 9.4607e15);
// ⟦2.36e30 kg = 1.19 Msun, 4.08e15 m = 0.43 ly|2.36e30 kg = 1.19 Msun, 4.08e15 m = 0.43 ly⟧"##;

const SB_MAIN_RS: &str = r##"use mps_formula::astrophysics::{
    main_sequence_lifetime, mass_luminosity_relation, mass_radius_relation,
};

let mass = 25.0;
let luminosity = mass_luminosity_relation(mass, 3.5).expect("positive inputs");
let radius = mass_radius_relation(mass).expect("positive mass");
let life = main_sequence_lifetime(mass).expect("positive mass");
println!("25 Msun: L = {luminosity:.0} Lsun, R = {radius:.2} Rsun");
println!("main sequence: {:.2} Myr", life / 1e6);
// ⟦L = 78125 Lsun, R = 13.13 Rsun, 3.20 Myr|L = 78125 Lsun, R = 13.13 Rsun, 3.20 Myr⟧"##;

const SB_SN_RS: &str = r##"use mps_formula::astrophysics::nickel56_decay_luminosity;
use mps_formula::constants::M_SUN;

let nickel = 0.4 * M_SUN;                 // ⟦0.4 Msun 的镍-56|0.4 Msun of nickel-56⟧
for days in [0.0, 50.0, 100.0] {
    let value = nickel56_decay_luminosity(nickel, days).expect("finite input");
    println!("day {days:.0}: {value:.3e}");
}
// ⟦3.102e43, 1.030e41, 3.419e38 -- 模型的能量收支，见注释|3.102e43, 1.030e41, 3.419e38 -- the model's energy budget, see the note⟧"##;

const SB_BH_RS: &str = r##"use mps_formula::astrophysics::ss73_disk_temperature;
use mps_formula::constants::{C, G, M_SUN};
use mps_formula::relativity::{
    gravitational_redshift, hawking_temperature, photon_sphere_radius, schwarzschild_isco,
};

let mass = 25.0 * M_SUN;
let rs = 2.0 * G * mass / (C * C);
let isco = schwarzschild_isco(mass, G).expect("positive inputs");
let photon = photon_sphere_radius(mass, G).expect("positive inputs");
let z = gravitational_redshift(mass, isco, G).expect("radius above the horizon");
let t_h = hawking_temperature(mass, G).expect("positive inputs");
println!("rs {:.2} km, photon {:.2} km, ISCO {:.2} km",
         rs / 1e3, photon / 1e3, isco / 1e3);
println!("redshift at ISCO {z:.4}, Hawking {t_h:.3e} K");

let m_dot = 1e-8 * M_SUN / (365.25 * 86400.0);   // ⟦1e-8 Msun/yr，换算为 kg/s|1e-8 Msun/yr in kg/s⟧
let t_disk = ss73_disk_temperature(mass, m_dot, 10.0 * rs, 3.0 * rs)
    .expect("valid radii");
println!("disk at 10 rs: {t_disk:.3e} K");
// ⟦rs 73.83 km, photon 110.75 km, ISCO 221.50 km|rs 73.83 km, photon 110.75 km, ISCO 221.50 km⟧
// ⟦z 0.2247, Hawking 2.468e-09 K, disk 1.491e6 K|z 0.2247, Hawking 2.468e-09 K, disk 1.491e6 K⟧"##;

const SB_WORLD_C: &str = r##"// ⟦黑洞是一个固定刚体，其质量注册为 n 体源。|The black hole is a fixed body whose mass is registered as an n-body source.⟧
// ⟦只用 cosmos.h：rigid_body.h 也 typedef 了 struct Bool，因此两个已发布|cosmos.h only: rigid_body.h also typedefs struct Bool, so the two published⟧
// ⟦头文件不能共用同一个翻译单元。|headers cannot share a translation unit.⟧
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define G_C   6.67430e-11
#define MSUN  1.98847e30
#define M_BH  (25.0 * MSUN)
#define C_C   299792458.0
#define RS    (2.0 * G_C * M_BH / (C_C * C_C))

int main(void) {
    // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧
    struct CosmosWorld *world = cosmos_world_create(0.5, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world failed\n"); return 1; }

    struct CosmosRigidBodyBuilder *hole = cosmos_fixed_body_builder(0.0, 0.0, 0.0);
    uint64_t bh = cosmos_world_insert_body_as_gravity_source(world, hole, M_BH);
    if (bh == 0) { printf("hole failed\n"); return 1; }

    // ⟦1000 rs 处的测试质量：v = sqrt(GM / r) = 6 703.6 km/s，周期 69.2 s。|A test mass at 1000 rs: v = sqrt(GM / r) = 6 703.6 km/s, period 69.2 s.⟧
    double r0 = 1000.0 * RS;
    double v0 = sqrt(G_C * M_BH / r0);
    uint64_t probe = cosmos_world_insert_body(world,
        cosmos_satellite_builder(1.0, r0, 0.0, 0.0, 0.0, v0, 0.0, 1000.0));
    if (probe == 0) { printf("probe failed\n"); return 1; }

    printf("rs %.3f km, r0 %.1f km, v0 %.1f km/s\n", RS / 1e3, r0 / 1e3, v0 / 1e3);"##;

const SB_WORLD_JNI: &str = r##"// ⟦StarBlackholeWorldJni.java -- 黑洞程序的世界部分。本页|StarBlackholeWorldJni.java -- the world half of the black-hole program. The⟧
// ⟦继续的轨道循环在 Java 中相同：用|orbit loop that continues on this page is the same in Java: read the probe⟧
// ⟦cosmosBodyTranslationOut / cosmosBodyLinvelOut 读取探测器，用|with cosmosBodyTranslationOut / cosmosBodyLinvelOut, advance with⟧
// ⟦cosmosWorldStep 推进，然后用 cosmosWorldDestroy(world) 销毁。|cosmosWorldStep, then cosmosWorldDestroy(world).⟧
package org.polaris2023.mps;

import static org.polaris2023.mps.MPSNative.*;

public final class StarBlackholeWorldJni {
    public static void main(String[] args) {
        System.load(args[0]);                        // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧

        final double G_C  = 6.67430e-11;
        final double MSUN = 1.98847e30;
        final double M_BH = 25.0 * MSUN;
        final double C_C  = 299792458.0;
        final double RS   = 2.0 * G_C * M_BH / (C_C * C_C);

        // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧
        long world = cosmosWorldCreate(0.5, 8, 0, 2, 1, 0.0);
        if (world < 0) throw new IllegalStateException("world failed");

        long hole = cosmosFixedBodyBuilder(0.0, 0.0, 0.0);
        long bh = cosmosWorldInsertBodyAsGravitySource(world, hole, M_BH);
        if (bh < 0) throw new IllegalStateException("hole failed");

        // ⟦1000 rs 处的测试质量：v = sqrt(GM / r) = 6 703.6 km/s，周期 69.2 s。|A test mass at 1000 rs: v = sqrt(GM / r) = 6 703.6 km/s, period 69.2 s.⟧
        double r0 = 1000.0 * RS;
        double v0 = Math.sqrt(G_C * M_BH / r0);
        long probe = cosmosWorldInsertBody(world,
                cosmosSatelliteBuilder(1.0, r0, 0.0, 0.0, 0.0, v0, 0.0, 1000.0));
        if (probe < 0) throw new IllegalStateException("probe failed");

        System.out.printf("rs %.3f km, r0 %.1f km, v0 %.1f km/s%n",
                RS / 1e3, r0 / 1e3, v0 / 1e3);
    }
}"##;

const SB_WORLD_FFM: &str = r##"// ⟦StarBlackholeWorldFfm.java -- 无绑定层的同样世界部分。轨道|StarBlackholeWorldFfm.java -- the same world half with no binding layer. The⟧
// ⟦循环继续使用 cosmos_world_step、cosmos_body_translation_out 和|orbit loop continues with cosmos_world_step, cosmos_body_translation_out and⟧
// ⟦cosmos_body_linvel_out，其句柄已在手中。|cosmos_body_linvel_out, whose handles are already in hand.⟧
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class StarBlackholeWorldFfm {
    static final Linker LINKER = Linker.nativeLinker();
    static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);   // ⟦struct Bool|struct Bool⟧
    static final double G_C  = 6.67430e-11;
    static final double MSUN = 1.98847e30;
    static final double M_BH = 25.0 * MSUN;
    static final double C_C  = 299792458.0;
    static final double RS   = 2.0 * G_C * M_BH / (C_C * C_C);

    static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor descriptor) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), descriptor);
    }

    public static void main(String[] args) throws Throwable {
        String probeLib = args[0];                  // ⟦mps_ffm.dll / libmps_ffm.so|mps_ffm.dll / libmps_ffm.so⟧
        String worldLib = args[1];                  // ⟦mps-jni 动态库：mps.dll / libmps.so|the mps-jni cdylib: mps.dll / libmps.so⟧

        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
            SymbolLookup lib   = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

            // ⟦先探测：struct Bool 是一字节，因此探测调用返回一个组|Probe first: struct Bool is one byte, so a probe call returns a group⟧
            // ⟦布局，且句柄以 arena 作为第一个参数。|layout and the handle takes the arena as its first argument.⟧
            MethodHandle supportsFfm = fn(probe, "abi_supports_ffm",
                    FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle fixedBodyBuilder = fn(lib, "cosmos_fixed_body_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle insertSource = fn(lib, "cosmos_world_insert_body_as_gravity_source",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_DOUBLE));
            MethodHandle satelliteBuilder = fn(lib, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle insertBody = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));

            // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(0.5, 8, 0, 2, 1, 0.0);
            if (world.address() == 0L) throw new IllegalStateException("world failed");

            MemorySegment hole = (MemorySegment) fixedBodyBuilder.invokeExact(0.0, 0.0, 0.0);
            long bh = (long) insertSource.invokeExact(world, hole, M_BH);
            if (bh == 0L) throw new IllegalStateException("hole failed");   // ⟦uint64：0 = 失败|uint64: 0 = failure⟧

            // ⟦1000 rs 处的测试质量：v = sqrt(GM / r) = 6 703.6 km/s，周期 69.2 s。|A test mass at 1000 rs: v = sqrt(GM / r) = 6 703.6 km/s, period 69.2 s.⟧
            double r0 = 1000.0 * RS;
            double v0 = Math.sqrt(G_C * M_BH / r0);
            MemorySegment probeBuilder = (MemorySegment) satelliteBuilder.invokeExact(
                    1.0, r0, 0.0, 0.0, 0.0, v0, 0.0, 1000.0);
            long probeBody = (long) insertBody.invokeExact(world, probeBuilder);
            if (probeBody == 0L) throw new IllegalStateException("probe failed");

            System.out.printf("rs %.3f km, r0 %.1f km, v0 %.1f km/s%n",
                    RS / 1e3, r0 / 1e3, v0 / 1e3);
        }
    }
}"##;

const SB_WORLD_RUST: &str = r##"// ⟦star_blackhole.rs -- 作为 Rust 宿主的同样世界部分：cosmos.h 是|star_blackhole.rs -- the same world half as a Rust host: cosmos.h is the⟧
// ⟦唯一契约，因此不透明句柄、按值传入的 Vec3 以及每个入口都在此|only contract, so the opaque handles, the by-value Vec3 and every entry are⟧
// ⟦声明。|declared here.⟧

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
struct CosmosWorld {
    _private: [u8; 0],
}

#[repr(C)]
struct CosmosRigidBodyBuilder {
    _private: [u8; 0],
}

unsafe extern "C" {
    fn cosmos_world_create(
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        orbit_integration: u32,
        verlet_substeps: u32,
        n_body_softening_sq: f64,
    ) -> *mut CosmosWorld;
    fn cosmos_fixed_body_builder(px: f64, py: f64, pz: f64) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body_as_gravity_source(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
        mass: f64,
    ) -> u64;
    fn cosmos_satellite_builder(
        mass: f64,
        px: f64,
        py: f64,
        pz: f64,
        vx: f64,
        vy: f64,
        vz: f64,
        radius: f64,
    ) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
    ) -> u64;
}

const G_C: f64 = 6.67430e-11;
const MSUN: f64 = 1.98847e30;
const M_BH: f64 = 25.0 * MSUN;
const C_C: f64 = 299792458.0;
const RS: f64 = 2.0 * G_C * M_BH / (C_C * C_C);

fn main() {
    unsafe {
        // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧
        let world = cosmos_world_create(0.5, 8, 0, 2, 1, 0.0);
        assert!(!world.is_null(), "world failed");

        let hole = cosmos_fixed_body_builder(0.0, 0.0, 0.0);
        let bh = cosmos_world_insert_body_as_gravity_source(world, hole, M_BH);
        assert_ne!(bh, 0, "hole failed");

        // ⟦1000 rs 处的测试质量：v = sqrt(GM / r) = 6 703.6 km/s，周期 69.2 s。|A test mass at 1000 rs: v = sqrt(GM / r) = 6 703.6 km/s, period 69.2 s.⟧
        let r0 = 1000.0 * RS;
        let v0 = (G_C * M_BH / r0).sqrt();
        let probe = cosmos_world_insert_body(
            world,
            cosmos_satellite_builder(1.0, r0, 0.0, 0.0, 0.0, v0, 0.0, 1000.0),
        );
        assert_ne!(probe, 0, "probe failed");

        println!(
            "rs {:.3} km, r0 {:.1} km, v0 {:.1} km/s",
            RS / 1e3,
            r0 / 1e3,
            v0 / 1e3
        );
    }
}"##;

const SB_ORBIT_C: &str = r##"    // ⟦1000 rs 处的两圈轨道（牛顿区：v0 为 c 的 2.24%）。|Two orbits at 1000 rs (Newtonian regime: v0 is 2.24 percent of c).⟧
    for (int step = 1; step <= 400; step++) {
        if (cosmos_world_step(world, 0.5) < 0) { printf("step failed\n"); return 1; }
        struct Vec3 p, v;
        cosmos_body_translation_out(world, probe, &p);
        cosmos_body_linvel_out(world, probe, &v);
        double r = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        double speed = sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        double energy = 0.5 * speed * speed - G_C * M_BH / r;   // ⟦比能量|specific energy⟧
        if (step % 100 == 0)
            printf("step %d: r %.1f km, v %.1f km/s, E %.6e\n",
                   step, r / 1e3, speed / 1e3, energy);
    }
    cosmos_world_destroy(world);
    return 0;
"##;

/// From a 25 solar-mass star to a black hole — a tutorial chapter.
pub fn StarBlackholeTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-star-blackhole", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("sb-tag") } }
                h1 { class: "page-title", { t!("sb-title") } }
                p { class: "page-desc", { t!("sb-desc") } }
            }
            div { class: "page-index", "T·32" }
        }

        div { class: "section-card",
            p { class: "p-lead", { t!("sb-intro") } }
        }

        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sb-s1-title") } }
            p { { t!("sb-s1-p1") } }
            pre { code { { crate::code_loc::loc(SB_JEANS_RS) } } }
            p { class: "p-muted", { t!("sb-s1-p2") } }
            p { class: "p-muted", { t!("sb-s1-p3") } }
        }

        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sb-s2-title") } }
            p { { t!("sb-s2-p1") } }
            pre { code { { crate::code_loc::loc(SB_MAIN_RS) } } }
            p { class: "p-muted", { t!("sb-s2-p2") } }
            p { class: "p-muted", { t!("sb-s2-p3") } }
        }

        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sb-s3-title") } }
            p { { t!("sb-s3-p1") } }
            p { class: "p-muted", { t!("sb-s3-p2") } }
        }

        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sb-s4-title") } }
            p { { t!("sb-s4-p1") } }
            pre { code { { crate::code_loc::loc(SB_SN_RS) } } }
            p { class: "p-muted", { t!("sb-s4-p2") } }
            aside { class: "callout callout-warn", { t!("sb-s4-note") } }
        }

        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sb-s5-title") } }
            p { { t!("sb-s5-p1") } }
            pre { code { { crate::code_loc::loc(SB_BH_RS) } } }
            p { class: "p-muted", { t!("sb-s5-p2") } }
            p { class: "p-muted", { t!("sb-s5-p3") } }
            p { class: "p-muted", { t!("sb-s5-p4") } }
        }

        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sb-s6-title") } }
            p { { t!("sb-s6-p1") } }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(SB_WORLD_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(SB_WORLD_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(SB_WORLD_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(SB_WORLD_RUST) } } }
            }
            p { class: "p-muted", { t!("sb-s6-p2") } }
            pre { code { { crate::code_loc::loc(SB_ORBIT_C) } } }
            p { class: "p-muted", { t!("sb-s6-p3") } }
            aside { class: "callout callout-warn", { t!("sb-s6-note") } }
        }

        div { class: "section-divider",
            h2 { class: "section-heading", { t!("sb-s7-title") } }
            p { class: "p-muted", { t!("sb-s7-p1") } }
        }

        }
    }
}
