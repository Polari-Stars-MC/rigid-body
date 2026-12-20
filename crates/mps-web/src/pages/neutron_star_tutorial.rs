//! A binary neutron star inspiral and the pulsar observables the formula layer
//! computes for the same two 1.4 solar-mass neutron stars.
//!
//! Prose lives in `i18n/locales/*.ftl` (`ns-*`); the Rust snippets mirror
//! `crates/mps-test/examples/neutron_star_binary_dump.rs`, and the complete
//! program is shown for C, the JNI host, the FFM host and Rust.

use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, never in an `rsx!` literal, so the
// braces in C or Java are not treated as format-string interpolations.

const NS_S1_RS: &str = r##"use std::f64::consts::PI;
use mps_cosmos::bodies::satellite_builder;
use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
use mps_cosmos::Vector;
use mps_formula::constants::{C, G, M_SUN};

// ⟦两颗 1.4 倍太阳质量的中子星；100 Hz 引力波频率 => 轨道频率 50 Hz。|Two 1.4 solar-mass neutron stars; f_gw = 100 Hz means f_orb = 50 Hz.⟧
let m = 1.4 * M_SUN;
let total = 2.0 * m;
let f_gw = 100.0;
let a0 = (G * total / (PI * f_gw * PI * f_gw)).cbrt();
let v = (G * total / a0).sqrt();
let r = a0 * m / total;
let v1 = v * m / total;
let a_isco = 6.0 * G * total / (C * C); // ⟦24.808 km|24.808 km⟧

// ⟦速度 Verlet：两个都在动的 n 体源用它才保持圆轨道；Yoshida4 会漂移（见黑洞教程）。|Velocity Verlet: with two moving n-body sources it holds the circular orbit; Yoshida4 drifts (see the black-hole chapter).⟧
let dt = 2.0e-5;
let mut world = CosmosWorld::new(CosmosWorldConfig {
    dt,
    orbit_integration: OrbitIntegration::Verlet,
    n_body_softening_sq: 0.0,
    ..Default::default()
});
let ns1 = world.insert_body_as_gravity_source(
    satellite_builder(m, Vector::new(r, 0.0, 0.0), Vector::new(0.0, v1, 0.0), 12_000.0),
    m,
);
let ns2 = world.insert_body_as_gravity_source(
    satellite_builder(m, Vector::new(-r, 0.0, 0.0), Vector::new(0.0, -v1, 0.0), 12_000.0),
    m,
);

let mut t = 0.0;
loop {
    let p1 = world.body_translation(ns1).expect("ns1 exists");
    let p2 = world.body_translation(ns2).expect("ns2 exists");
    let u1 = world.body_linvel(ns1).expect("ns1 exists");
    let u2 = world.body_linvel(ns2).expect("ns2 exists");
    let a = (p1 - p2).length();
    if a <= a_isco {
        break;
    }

    // ⟦圆轨道四极辐射：da/dt = -(64/5) G^3 m1 m2 M / (c^5 a^3)。|Circular quadrupole reaction: da/dt = -(64/5) G^3 m1 m2 M / (c^5 a^3).⟧
    let da_dt = -(64.0 / 5.0) * G.powi(3) * m * m * total / (C.powi(5) * a.powi(3));
    let damping = da_dt.abs() * dt / (2.0 * a);
    // ⟦缩小相对速度，并按等质量问题分回两颗星，总动量保持为零。|Scale the relative speed and split it back by mass, keeping total momentum zero.⟧
    let rel = (u1 - u2) * (1.0 - damping);
    world.set_body_linvel(ns1, rel * 0.5);
    world.set_body_linvel(ns2, rel * -0.5);
    let _ = world.step(dt);
    t += dt;
}
println!("stopped at {t:.6} s"); // ⟦2.158520 s；公式窗口 2.158117 s|2.158520 s; the formula window is 2.158117 s⟧"##;

const NS_S2_RS: &str = r##"use mps_formula::high_energy_astro::{
    pulsar_characteristic_age, pulsar_spin_down_luminosity, pulsar_surface_b_field,
};

// ⟦标准 1.4 倍太阳质量中子星：转动惯量 1e38 kg·m²，半径 12 km。|Canonical 1.4 Msun neutron star: moment of inertia 1e38 kg m^2, radius 12 km.⟧
let inertia = 1.0e38;
let radius = 12_000.0;

// ⟦蟹状星云脉冲星量级：P = 33 ms，Pdot = 4.2e-13 s/s。|Crab-like: P = 33 ms, Pdot = 4.2e-13 s/s.⟧
let period_ms = 33.0;
let pdot = 4.2e-13;
let age = pulsar_characteristic_age(period_ms, pdot).unwrap(); // 1.245e3 yr
let luminosity = pulsar_spin_down_luminosity(inertia, period_ms, pdot).unwrap(); // 4.614e31 W
let field = pulsar_surface_b_field(inertia, radius, period_ms, pdot).unwrap(); // 2.180e8 T
println!("age {age:.3e} yr, L {luminosity:.3e} W, B {field:.3e} T");

// ⟦回收毫秒脉冲星：P = 2 ms，Pdot = 1e-19 s/s。|Recycled millisecond pulsar: P = 2 ms, Pdot = 1e-19 s/s.⟧
let age_ms = pulsar_characteristic_age(2.0, 1.0e-19).unwrap(); // 3.169e8 yr
let lum_ms = pulsar_spin_down_luminosity(inertia, 2.0, 1.0e-19).unwrap(); // 4.935e28 W
let field_ms = pulsar_surface_b_field(inertia, radius, 2.0, 1.0e-19).unwrap(); // 2.619e4 T
println!("age {age_ms:.3e} yr, L {lum_ms:.3e} W, B {field_ms:.3e} T");"##;

const NS_S3_RS: &str = r##"use mps_formula::constants::{G, M_SUN};
use mps_formula::relativity::{gravitational_redshift, relativistic_doppler_longitudinal};

// ⟦表面引力红移 z = 1/sqrt(1 - 2GM/(Rc^2)) - 1；1.4 Msun、12 km 给出 0.23519。|Surface gravitational redshift z = 1/sqrt(1 - 2GM/(Rc^2)) - 1; 1.4 Msun and 12 km give 0.23519.⟧
let ns_mass = 1.4 * M_SUN;
let radius = 12_000.0;
let redshift = gravitational_redshift(ns_mass, radius, G).unwrap();
println!("z {redshift:.5}"); // 0.23519

// ⟦33 ms 脉冲星自转频率约 30.3 Hz；视线速度 v_los 时观测频率随之移动。|The 33 ms pulsar spins at about 30.3 Hz; its observed frequency shifts with v_los.⟧
let pulse_frequency = 1.0e3 / 33.0;
let v_los = 3.885e7; // ⟦接近过程的一个视线速度样本，m/s|a line-of-sight speed sample during the inspiral, m/s⟧
let approaching = true;
let observed = relativistic_doppler_longitudinal(pulse_frequency, v_los, approaching)
    .expect("v_los is below c");
println!("ratio {:.6}", observed / pulse_frequency); // ⟦1.139...；整段 0.873359 .. 1.13915|1.139...; the run spans 0.873359 .. 1.13915⟧"##;

const NS_MAIN_C: &str = r##"/* ⟦binary_neutron_star.c——两颗中子星作为 n 体源，100 Hz 圆轨道上运行 400 步。|binary_neutron_star.c - two neutron stars as n-body sources, 400 steps on the 100 Hz circular orbit.⟧
   构建：cc binary_neutron_star.c -lm -l:libmps.so（mps-jni cdylib）|Build: cc binary_neutron_star.c -lm -l:libmps.so  (the mps-jni cdylib)⟧ */
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define G_C   6.67430e-11
#define C_C   299792458.0
#define MSUN  1.98847e30
#define M1    (1.4 * MSUN)
#define M2    (1.4 * MSUN)
#define M_TOT (M1 + M2)
#define F_GW  100.0
#define DT    1.0e-5
#define R_NS  1.2e4
#define PI_C  3.14159265358979323846
#define MU0   (4.0 * PI_C * 1.0e-7)

int main(void) {
    /* ⟦没有公式 C 入口：开普勒转换与脉冲星诊断在这里内联写出。|No formula C entries: Kepler's conversion and the pulsar diagnostics are written inline here.⟧ */
    double pi_f = PI_C * F_GW;
    double a = cbrt(G_C * M_TOT / (pi_f * pi_f));
    double v = sqrt(G_C * M_TOT / a);
    double r1 = a * M2 / M_TOT;
    double r2 = a * M1 / M_TOT;
    double v1 = v * M2 / M_TOT;
    double v2 = v * M1 / M_TOT;
    printf("a0 %.3f km, v_rel %.3f km/s\n", a / 1e3, v / 1e3);

    /* ⟦dt、求解器迭代次数、ccd 子步、1 = Verlet（两个都在动的源）、verlet 子步、软化|dt, solver iterations, ccd substeps, 1 = Verlet (two moving sources), verlet substeps, softening⟧ */
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 1, 1, 0.0);
    if (world == NULL) { printf("world failed\n"); return 1; }
    uint64_t ns1 = cosmos_world_insert_body_as_gravity_source(world,
        cosmos_satellite_builder(M1, r1, 0.0, 0.0, 0.0, v1, 0.0, R_NS), M1);
    uint64_t ns2 = cosmos_world_insert_body_as_gravity_source(world,
        cosmos_satellite_builder(M2, -r2, 0.0, 0.0, 0.0, -v2, 0.0, R_NS), M2);
    if (ns1 == 0 || ns2 == 0) { printf("insert failed\n"); return 1; }

    for (int step = 1; step <= 400; step++) {
        if (cosmos_world_step(world, DT) < 0) { printf("step failed\n"); return 1; }
        if (step % 100 != 0) continue;
        struct Vec3 p1, p2, u1, u2;
        cosmos_body_translation_out(world, ns1, &p1);
        cosmos_body_translation_out(world, ns2, &p2);
        cosmos_body_linvel_out(world, ns1, &u1);
        cosmos_body_linvel_out(world, ns2, &u2);
        double dx = p1.x - p2.x, dy = p1.y - p2.y, dz = p1.z - p2.z;
        double wx = u1.x - u2.x, wy = u1.y - u2.y, wz = u1.z - u2.z;
        printf("step %d: sep %.3f km, v_rel %.3f km/s\n", step,
               sqrt(dx * dx + dy * dy + dz * dz) / 1e3,
               sqrt(wx * wx + wy * wy + wz * wz) / 1e3);
    }
    cosmos_world_destroy(world);

    /* ⟦脉冲星诊断：特征年龄、自转减速光度、偶极表面磁场与表面红移。|Pulsar diagnostics: characteristic age, spin-down luminosity, dipolar surface field and surface redshift.⟧ */
    double periods[2] = {33.0e-3, 2.0e-3};
    double pdots[2] = {4.2e-13, 1.0e-19};
    for (int i = 0; i < 2; i++) {
        double p = periods[i], pp = pdots[i];
        double age = p / (2.0 * pp) / 3.15576e7;
        double lum = 4.0 * PI_C * PI_C * 1.0e38 * pp / (p * p * p);
        double b = sqrt(3.0 * MU0 * C_C * C_C * C_C * 1.0e38 * p * pp
                        / (32.0 * pow(PI_C, 3.0) * pow(R_NS, 6.0)));
        printf("P %.0f ms: age %.3e yr, L %.3e W, B %.3e T\n", p * 1e3, age, lum, b);
    }
    printf("surface redshift %.5f\n",
           1.0 / sqrt(1.0 - 2.0 * G_C * M1 / (R_NS * C_C * C_C)) - 1.0);
    return 0;
}"##;

const NS_MAIN_JNI: &str = r##"// ⟦NeutronStarJni.java——通过已发布的 JNI 接口运行同一个世界。|NeutronStarJni.java - the same world through the published JNI surface.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class NeutronStarJni {
    private static final double G_C = 6.67430e-11;
    private static final double C_C = 299792458.0;
    private static final double MSUN = 1.98847e30;
    private static final double M1 = 1.4 * MSUN;
    private static final double M2 = 1.4 * MSUN;
    private static final double M_TOT = M1 + M2;
    private static final double F_GW = 100.0;
    private static final double DT = 1.0e-5;
    private static final double R_NS = 1.2e4;
    private static final double PI = Math.PI;
    private static final double MU0 = 4.0 * PI * 1.0e-7;

    private static double at(MemorySegment s, long offset) {
        return s.get(ValueLayout.JAVA_DOUBLE, offset);
    }

    public static void main(String[] args) {
        System.load(args[0]);                      // ⟦libmps.so / mps.dll|libmps.so / mps.dll⟧

        // ⟦没有 JNI 方法能访问引力波与脉冲星公式，所以这里内联所需闭式。|No JNI method reaches the GW and pulsar formulas, so the closed forms are written out here.⟧
        double piF = PI * F_GW;
        double a = Math.cbrt(G_C * M_TOT / (piF * piF));
        double v = Math.sqrt(G_C * M_TOT / a);
        double r1 = a * M2 / M_TOT;
        double r2 = a * M1 / M_TOT;
        double v1 = v * M2 / M_TOT;
        double v2 = v * M1 / M_TOT;
        System.out.printf("a0 %.3f km, v_rel %.3f km/s%n", a / 1e3, v / 1e3);

        long world = cosmosWorldCreate(DT, 8, 0, 1, 1, 0.0);
        if (world < 0) throw new IllegalStateException("world: " + abiLastErrorCode());
        long ns1 = cosmosWorldInsertBodyAsGravitySource(world,
                cosmosSatelliteBuilder(M1, r1, 0, 0, 0, v1, 0, R_NS), M1);
        long ns2 = cosmosWorldInsertBodyAsGravitySource(world,
                cosmosSatelliteBuilder(M2, -r2, 0, 0, 0, -v2, 0, R_NS), M2);
        if (ns1 < 0 || ns2 < 0) throw new IllegalStateException("insert: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p1 = arena.allocate(24), p2 = arena.allocate(24);
            MemorySegment u1 = arena.allocate(24), u2 = arena.allocate(24);
            for (int step = 1; step <= 400; step++) {
                if (cosmosWorldStep(world, DT) < 0)
                    throw new IllegalStateException("step " + step);
                if (step % 100 != 0) continue;
                cosmosBodyTranslationOut(world, ns1, p1.address());
                cosmosBodyTranslationOut(world, ns2, p2.address());
                cosmosBodyLinvelOut(world, ns1, u1.address());
                cosmosBodyLinvelOut(world, ns2, u2.address());
                double dx = at(p1, 0) - at(p2, 0);
                double dy = at(p1, 8) - at(p2, 8);
                double dz = at(p1, 16) - at(p2, 16);
                double wx = at(u1, 0) - at(u2, 0);
                double wy = at(u1, 8) - at(u2, 8);
                double wz = at(u1, 16) - at(u2, 16);
                System.out.printf("step %d: sep %.3f km, v_rel %.3f km/s%n", step,
                        Math.sqrt(dx * dx + dy * dy + dz * dz) / 1e3,
                        Math.sqrt(wx * wx + wy * wy + wz * wz) / 1e3);
            }
        } finally {
            cosmosWorldDestroy(world);
        }

        // ⟦诊断与 C 版相同：年龄、自转减速光度、偶极表面磁场和表面红移。|Same diagnostics as the C version: age, spin-down luminosity, dipolar surface field and surface redshift.⟧
        double[] periods = {33.0e-3, 2.0e-3};
        double[] pdots = {4.2e-13, 1.0e-19};
        for (int i = 0; i < 2; i++) {
            double p = periods[i], pp = pdots[i];
            double age = p / (2.0 * pp) / 3.15576e7;
            double lum = 4.0 * PI * PI * 1.0e38 * pp / (p * p * p);
            double b = Math.sqrt(3.0 * MU0 * C_C * C_C * C_C * 1.0e38 * p * pp
                    / (32.0 * Math.pow(PI, 3.0) * Math.pow(R_NS, 6.0)));
            System.out.printf("P %.0f ms: age %.3e yr, L %.3e W, B %.3e T%n",
                    p * 1e3, age, lum, b);
        }
        System.out.printf("surface redshift %.5f%n",
                1.0 / Math.sqrt(1.0 - 2.0 * G_C * M1 / (R_NS * C_C * C_C)) - 1.0);
    }
}"##;

const NS_MAIN_FFM: &str = r##"// ⟦NeutronStarFfm.java——通过 Linker、SymbolLookup 和 MemorySegment 运行同一个世界。|NeutronStarFfm.java - the same world through Linker, SymbolLookup and MemorySegment.⟧
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class NeutronStarFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 =
            MemoryLayout.structLayout(JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE);
    private static final double G_C = 6.67430e-11;
    private static final double C_C = 299792458.0;
    private static final double MSUN = 1.98847e30;
    private static final double M1 = 1.4 * MSUN;
    private static final double M2 = 1.4 * MSUN;
    private static final double M_TOT = M1 + M2;
    private static final double F_GW = 100.0;
    private static final double DT = 1.0e-5;
    private static final double R_NS = 1.2e4;
    private static final double PI = Math.PI;
    private static final double MU0 = 4.0 * PI * 1.0e-7;

    private static MethodHandle fn(SymbolLookup lookup, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lookup.find(name).orElseThrow(), fd);
    }

    private static double at(MemorySegment s, long offset) {
        return s.get(JAVA_DOUBLE, offset);
    }

    public static void main(String[] args) throws Throwable {
        System.load(args[0]);                        // ⟦与 JNI 宿主相同的 cdylib|the same cdylib as the JNI host⟧
        SymbolLookup lookup = SymbolLookup.loaderLookup();
        if ((byte) fn(lookup, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE))
                .invokeExact() == 0)
            throw new IllegalStateException("this cdylib is not FFM-capable");

        double piF = PI * F_GW;
        double a = Math.cbrt(G_C * M_TOT / (piF * piF));
        double v = Math.sqrt(G_C * M_TOT / a);
        double r1 = a * M2 / M_TOT;
        double r2 = a * M1 / M_TOT;
        double v1 = v * M2 / M_TOT;
        double v2 = v * M1 / M_TOT;

        MethodHandle sat = fn(lookup, "cosmos_satellite_builder",
                FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                        JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
        MethodHandle ins = fn(lookup, "cosmos_world_insert_body_as_gravity_source",
                FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_DOUBLE));

        try (Arena arena = Arena.ofConfined()) {
            // ⟦dt、求解器迭代次数、ccd 子步、1 = Verlet、verlet 子步、软化|dt, solver iterations, ccd substeps, 1 = Verlet, verlet substeps, softening⟧
            MemorySegment world = (MemorySegment) fn(lookup, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE))
                    .invokeExact(DT, 8, 0, 1, 1, 0.0);
            if (world.address() == 0L) throw new IllegalStateException("world failed");

            MemorySegment b1 = (MemorySegment) sat.invokeExact(M1, r1, 0.0, 0.0, 0.0, v1, 0.0, R_NS);
            MemorySegment b2 = (MemorySegment) sat.invokeExact(M2, -r2, 0.0, 0.0, 0.0, -v2, 0.0, R_NS);
            long ns1 = (long) ins.invokeExact(world, b1, M1);
            long ns2 = (long) ins.invokeExact(world, b2, M2);
            if (ns1 == 0L || ns2 == 0L) throw new IllegalStateException("insert failed");

            MethodHandle tr = fn(lookup, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle lv = fn(lookup, "cosmos_body_linvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle st = fn(lookup, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));

            MemorySegment p1 = arena.allocate(VEC3), p2 = arena.allocate(VEC3);
            MemorySegment u1 = arena.allocate(VEC3), u2 = arena.allocate(VEC3);
            for (int step = 1; step <= 400; step++) {
                if ((int) st.invokeExact(world, DT) < 0)
                    throw new IllegalStateException("step " + step);
                if (step % 100 != 0) continue;
                // ⟦struct Vec3 通过指针写出：每个输出参数一个地址。|struct Vec3 is written through a pointer: one address per out param.⟧
                tr.invokeExact(world, ns1, p1);
                tr.invokeExact(world, ns2, p2);
                lv.invokeExact(world, ns1, u1);
                lv.invokeExact(world, ns2, u2);
                double dx = at(p1, 0) - at(p2, 0);
                double dy = at(p1, 8) - at(p2, 8);
                double dz = at(p1, 16) - at(p2, 16);
                double wx = at(u1, 0) - at(u2, 0);
                double wy = at(u1, 8) - at(u2, 8);
                double wz = at(u1, 16) - at(u2, 16);
                System.out.printf("step %d: sep %.3f km, v_rel %.3f km/s%n", step,
                        Math.sqrt(dx * dx + dy * dy + dz * dz) / 1e3,
                        Math.sqrt(wx * wx + wy * wy + wz * wz) / 1e3);
            }
            fn(lookup, "cosmos_world_destroy", FunctionDescriptor.ofVoid(ADDRESS))
                    .invokeExact(world);
        }

        // ⟦诊断与 C 版相同：年龄、自转减速光度、偶极表面磁场和表面红移。|Same diagnostics as the C version: age, spin-down luminosity, dipolar surface field and surface redshift.⟧
        double[] periods = {33.0e-3, 2.0e-3};
        double[] pdots = {4.2e-13, 1.0e-19};
        for (int i = 0; i < 2; i++) {
            double p = periods[i], pp = pdots[i];
            double age = p / (2.0 * pp) / 3.15576e7;
            double lum = 4.0 * PI * PI * 1.0e38 * pp / (p * p * p);
            double b = Math.sqrt(3.0 * MU0 * C_C * C_C * C_C * 1.0e38 * p * pp
                    / (32.0 * Math.pow(PI, 3.0) * Math.pow(R_NS, 6.0)));
            System.out.printf("P %.0f ms: age %.3e yr, L %.3e W, B %.3e T%n",
                    p * 1e3, age, lum, b);
        }
        System.out.printf("surface redshift %.5f%n",
                1.0 / Math.sqrt(1.0 - 2.0 * G_C * M1 / (R_NS * C_C * C_C)) - 1.0);
    }
}"##;

const NS_MAIN_RUST: &str = r##"// ⟦neutron_star.rs——两颗中子星作为 n 体源，100 Hz 圆轨道 400 步，|neutron_star.rs - two neutron stars as n-body sources, 400 steps on the 100 Hz orbit,⟧
// ⟦通过 cosmos C ABI。  构建：rustc neutron_star.rs -L target/release|through the cosmos C ABI.  Build: rustc neutron_star.rs -L target/release⟧
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 { x: f64, y: f64, z: f64 }

// ⟦cosmos.h 在 Vec3 旁发布 struct Bool；下面没有入口接收标志。|cosmos.h publishes struct Bool beside Vec3; no entry below takes a flag.⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Bool { _0: u8 }

// ⟦句柄保持不透明：只有指针值跨越这个边界。|Handles stay opaque: only the pointer value crosses this boundary.⟧
#[repr(C)]
struct CosmosWorld { _private: [u8; 0] }
#[repr(C)]
struct CosmosRigidBodyBuilder { _private: [u8; 0] }

#[link(name = "mps")]
unsafe extern "C" {
    fn cosmos_world_create(dt: f64, solver_iterations: u32, ccd_substeps: u32,
                           orbit_integration: u32, verlet_substeps: u32,
                           n_body_softening_sq: f64) -> *mut CosmosWorld;
    fn cosmos_world_destroy(world: *mut CosmosWorld);
    fn cosmos_satellite_builder(mass: f64, px: f64, py: f64, pz: f64,
                                vx: f64, vy: f64, vz: f64,
                                radius: f64) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body_as_gravity_source(world: *mut CosmosWorld,
                                                  builder: *mut CosmosRigidBodyBuilder,
                                                  mass: f64) -> u64;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_translation_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
}

const G_C: f64 = 6.67430e-11;
const C_C: f64 = 299792458.0;
const MSUN: f64 = 1.98847e30;
const M1: f64 = 1.4 * MSUN;
const M2: f64 = 1.4 * MSUN;
const M_TOT: f64 = M1 + M2;
const F_GW: f64 = 100.0;
const DT: f64 = 1.0e-5;
const R_NS: f64 = 1.2e4;

fn main() {
    // ⟦SAFETY：世界 cdylib 在整个进程生命周期内已加载，并且下面每个句柄都来自本函数对世界的创建调用。|SAFETY: the world cdylib is loaded for the process lifetime, and every handle comes from a create call on this world in this function.⟧
    unsafe {
        // ⟦公式层没有 C 入口：开普勒转换与脉冲星诊断在这里内联写出。|No formula C entry exists; Kepler's conversion and the pulsar diagnostics are inlined here.⟧
        let pi_f = std::f64::consts::PI * F_GW;
        let a = (G_C * M_TOT / (pi_f * pi_f)).cbrt();
        let v = (G_C * M_TOT / a).sqrt();
        let r1 = a * M2 / M_TOT;
        let r2 = a * M1 / M_TOT;
        let v1 = v * M2 / M_TOT;
        let v2 = v * M1 / M_TOT;
        println!("a0 {:.3} km, v_rel {:.3} km/s", a / 1e3, v / 1e3);

        // ⟦1 = Verlet（两个都在动的 n 体源），8 次求解迭代，无 ccd、无软化。|1 = Verlet (two moving n-body sources), 8 solver iterations, no ccd, no softening.⟧
        let world = cosmos_world_create(DT, 8, 0, 1, 1, 0.0);
        if world.is_null() { eprintln!("world failed"); return; }
        let ns1 = cosmos_world_insert_body_as_gravity_source(
            world,
            cosmos_satellite_builder(M1, r1, 0.0, 0.0, 0.0, v1, 0.0, R_NS),
            M1,
        );
        let ns2 = cosmos_world_insert_body_as_gravity_source(
            world,
            cosmos_satellite_builder(M2, -r2, 0.0, 0.0, 0.0, -v2, 0.0, R_NS),
            M2,
        );
        if ns1 == 0 || ns2 == 0 { eprintln!("insert failed"); return; }

        for step in 1..=400 {
            if cosmos_world_step(world, DT) < 0 { eprintln!("step failed"); return; }
            if step % 100 != 0 { continue; }
            let (mut p1, mut p2, mut u1, mut u2) = (
                Vec3::default(), Vec3::default(), Vec3::default(), Vec3::default(),
            );
            cosmos_body_translation_out(world, ns1, &mut p1);
            cosmos_body_translation_out(world, ns2, &mut p2);
            cosmos_body_linvel_out(world, ns1, &mut u1);
            cosmos_body_linvel_out(world, ns2, &mut u2);
            let (dx, dy, dz) = (p1.x - p2.x, p1.y - p2.y, p1.z - p2.z);
            let (wx, wy, wz) = (u1.x - u2.x, u1.y - u2.y, u1.z - u2.z);
            println!("step {step}: sep {:.3} km, v_rel {:.3} km/s",
                     (dx * dx + dy * dy + dz * dz).sqrt() / 1e3,
                     (wx * wx + wy * wy + wz * wz).sqrt() / 1e3);
        }
        cosmos_world_destroy(world);

        // ⟦脉冲星诊断：特征年龄、自转减速光度、偶极表面磁场与表面红移。|Pulsar diagnostics: characteristic age, spin-down luminosity, dipolar surface field and surface redshift.⟧
        let pi = std::f64::consts::PI;
        let mu0 = 4.0 * pi * 1.0e-7;
        let inertia = 1.0e38;
        for (p, pp) in [(33.0e-3, 4.2e-13), (2.0e-3, 1.0e-19)] {
            let age = p / (2.0 * pp) / 3.15576e7;
            let lum = 4.0 * pi * pi * inertia * pp / (p * p * p);
            let b = (3.0 * mu0 * C_C.powi(3) * inertia * p * pp
                     / (32.0 * pi.powi(3) * R_NS.powi(6))).sqrt();
            println!("P {:.0} ms: age {:.3e} yr, L {:.3e} W, B {:.3e} T",
                     p * 1e3, age, lum, b);
        }
        let z = 1.0 / (1.0 - 2.0 * G_C * M1 / (R_NS * C_C * C_C)).sqrt() - 1.0;
        println!("surface redshift {z:.5}");
    }
}"##;

/// A binary neutron star inspiral — the quadrupole damping the example runs and
/// the pulsar observables the formula layer adds around the same two stars.
///
/// Prose lives in `i18n/locales/*.ftl` (`ns-*`); every C name below is the
/// generated `cosmos.h`, every Java name is the published JNI surface
/// (`MPSNative`), and every number is recomputed from the inputs shown.
pub fn NeutronStarTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-neutron-star", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ns-tag") } }
                h1 { class: "page-title", { t!("ns-title") } }
                p { class: "page-desc", { t!("ns-desc") } }
            }
            div { class: "page-index", "T·56" }
        }

        // ── 0. What is computed where ────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("ns-intro") } }
            aside { class: "callout callout-warn", { t!("ns-intro-note") } }
        }

        // ── 1. From 100 Hz to the ISCO ──────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ns-s1-title") } }
            p { { t!("ns-s1-p1") } }
            p { { t!("ns-s1-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(NS_S1_RS) } } }
            }
        }

        // ── 2. Pulsar spin-down diagnostics ─────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ns-s2-title") } }
            p { { t!("ns-s2-p1") } }
            p { class: "p-muted", { t!("ns-s2-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(NS_S2_RS) } } }
            }
        }

        // ── 3. Doppler timing and the surface redshift ──────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ns-s3-title") } }
            p { { t!("ns-s3-p1") } }
            p { class: "p-muted", { t!("ns-s3-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(NS_S3_RS) } } }
            }
        }

        // ── 4. The complete program, four hosts ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ns-s4-title") } }
            p { class: "p-lead", { t!("ns-s4-p1") } }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(NS_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(NS_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(NS_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(NS_MAIN_RUST) } } }
            }
            p { class: "p-muted", { t!("ns-s4-p2") } }
            p { class: "p-muted", { t!("ns-s4-p3") } }
            div { class: "callout-note",
                p { { t!("ns-s4-note") } }
            }
        }

        }
    }
}
