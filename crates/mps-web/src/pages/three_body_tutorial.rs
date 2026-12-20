//! A three-body figure-eight: three equal masses, a periodic orbit, and a
//! velocity-Verlet run that stays close to it over three periods.
//!
//! Prose lives in `i18n/locales/*.ftl` (`tb-*`); the example is
//! `crates/mps-test/examples/three_body_dump.rs`.

use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, never in an `rsx!` literal, so the
// braces in C or Java are not treated as format-string interpolations.

const TB_S1_RS: &str = r##"use mps_cosmos::bodies::satellite_builder;
use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
use mps_cosmos::Vector;
use mps_formula::constants::{AU, G, M_SUN};

// ⟦经典 8 字形解（G = m = 1）：三个等质量天体。|The classic figure-eight (G = m = 1): three equal masses.⟧
let x = [0.97000436, -0.97000436, 0.0];
let y = [-0.24308753, 0.24308753, 0.0];
let vx = [0.466203685, 0.466203685, -0.93240737];
let vy = [0.43236573, 0.43236573, -0.86473146];

// ⟦长度单位 0.01 AU：时间单位 5022.57 s（1.395 h），速度单位 297.851 km/s，周期 8.8256 h。|Length unit 0.01 AU: time unit 5022.57 s (1.395 h), velocity unit 297.851 km/s, period 8.8256 h.⟧
let length_unit = 0.01 * AU;
let time_unit = (length_unit * length_unit * length_unit / (G * M_SUN)).sqrt();
let velocity_unit = length_unit / time_unit;
let period = 6.32591398 * time_unit;
println!("period {:.4} h", period / 3_600.0); // 8.8256

let mut world = CosmosWorld::new(CosmosWorldConfig {
    dt: 5.0,
    orbit_integration: OrbitIntegration::Verlet,
    n_body_softening_sq: 0.0,
    ..Default::default()
});
let bodies = [0, 1, 2].map(|i| {
    world.insert_body_as_gravity_source(
        satellite_builder(
            M_SUN,
            Vector::new(x[i] * length_unit, y[i] * length_unit, 0.0),
            Vector::new(vx[i] * velocity_unit, vy[i] * velocity_unit, 0.0),
            1.0,
        ),
        M_SUN,
    )
});"##;

const TB_S2_RS: &str = r##"// ⟦无量纲能量与动量：E = 1/2 Σ|v_i|^2 - Σ 1/|r_i - r_j|，P = Σ v_i（G = m = 1）。|Dimensionless energy and momentum: E = 1/2 Σ|v_i|^2 - Σ 1/|r_i - r_j|, P = Σ v_i (G = m = 1).⟧
fn energy_momentum(pos: [Vector; 3], vel: [Vector; 3]) -> (f64, Vector) {
    let mut e = 0.0;
    let mut p = Vector::ZERO;
    for i in 0..3 {
        e += 0.5 * vel[i].length_squared();
        p += vel[i];
        for j in (i + 1)..3 {
            e -= 1.0 / (pos[i] - pos[j]).length();
        }
    }
    (e, p)
}

// ⟦3 个周期后名义运行 |ΔE| 约 1.54e-12、|P| 约 3.76e-14（dt = 5 s，19,064 步）。|After three periods the nominal run has |ΔE| about 1.54e-12 and |P| about 3.76e-14 (dt = 5 s, 19,064 steps).⟧"##;

const TB_S3_RS: &str = r##"// ⟦孪生世界：把第一个天体的 x 平移 1e-6 个长度单位（1.496 km），其余完全相同。|Twin world: shift the first body's x by 1e-6 length units (1.496 km), everything else identical.⟧
let shift = 1.0e-6;
let (mut shifted, _) = build_world(time_unit, shift);

// ⟦3 个周期 = 19,064 步（dt = 5 s）；两套位置的末态最大差 55.07 km。|Three periods = 19,064 steps (dt = 5 s); the final maximum position difference is 55.07 km.⟧
for _ in 0..19_064 {
    let _ = nominal.step(5.0);
    let _ = shifted.step(5.0);
}
// ⟦孪生世界的初始能量与名义解差 1.212e-6；末态 |ΔE| 约 1.4e-12。|The twin's initial energy differs by 1.212e-6 from the nominal orbit; its final |ΔE| is about 1.4e-12.⟧"##;

const TB_MAIN_C: &str = r##"/* ⟦three_body.c——三个等质量天体走 8 字形轨道，900 步 × 5 s，|three_body.c - three equal masses on the figure-eight, 900 steps x 5 s,⟧
   每 300 步打印一次能量与第一天体位置。|printing the energy and body 1 position every 300 steps.⟧
   构建：cc three_body.c -lm -l:libmps.so（mps-jni cdylib）|Build: cc three_body.c -lm -l:libmps.so  (the mps-jni cdylib) */
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define G_C   6.67430e-11
#define MSUN  1.98847e30
#define AU_C  1.495978707e11
#define LENGTH_UNIT (0.01 * AU_C)
#define DT    5.0

static double energy(const struct CosmosWorld *world, const uint64_t *bodies,
                     double v_unit, double *x1_km, double *y1_km) {
    double px[3], py[3], vx[3], vy[3];
    for (int i = 0; i < 3; i++) {
        struct Vec3 p, v;
        cosmos_body_translation_out(world, bodies[i], &p);
        cosmos_body_linvel_out(world, bodies[i], &v);
        px[i] = p.x / LENGTH_UNIT; py[i] = p.y / LENGTH_UNIT;
        vx[i] = v.x / v_unit;       vy[i] = v.y / v_unit;
    }
    *x1_km = px[0] * LENGTH_UNIT / 1e3;
    *y1_km = py[0] * LENGTH_UNIT / 1e3;
    double e = 0.0;
    for (int i = 0; i < 3; i++) {
        e += 0.5 * (vx[i] * vx[i] + vy[i] * vy[i]);
        for (int j = i + 1; j < 3; j++)
            e -= 1.0 / hypot(px[i] - px[j], py[i] - py[j]);
    }
    return e;
}

int main(void) {
    double time_unit = sqrt(LENGTH_UNIT * LENGTH_UNIT * LENGTH_UNIT / (G_C * MSUN));
    double v_unit = LENGTH_UNIT / time_unit;
    double x[3] = {0.97000436, -0.97000436, 0.0};
    double y[3] = {-0.24308753, 0.24308753, 0.0};
    double vx[3] = {0.466203685, 0.466203685, -0.93240737};
    double vy[3] = {0.43236573, 0.43236573, -0.86473146};

    /* ⟦dt、求解器迭代、ccd 子步、1 = Verlet、verlet 子步、软化|dt, solver iterations, ccd substeps, 1 = Verlet, verlet substeps, softening⟧ */
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 1, 1, 0.0);
    if (world == NULL) { printf("world failed\n"); return 1; }
    uint64_t bodies[3];
    for (int i = 0; i < 3; i++) {
        bodies[i] = cosmos_world_insert_body_as_gravity_source(world,
            cosmos_satellite_builder(MSUN, x[i] * LENGTH_UNIT, y[i] * LENGTH_UNIT, 0.0,
                                     vx[i] * v_unit, vy[i] * v_unit, 0.0, 1.0), MSUN);
        if (bodies[i] == 0) { printf("insert failed\n"); return 1; }
    }
    double x1, y1;
    printf("E0 %.12f\n", energy(world, bodies, v_unit, &x1, &y1));

    for (int step = 1; step <= 900; step++) {
        if (cosmos_world_step(world, DT) < 0) { printf("step failed\n"); return 1; }
        if (step % 300 != 0) continue;
        double e = energy(world, bodies, v_unit, &x1, &y1);
        printf("step %d: E %.12f, x1 %.1f km, y1 %.1f km\n", step, e, x1, y1);
    }
    cosmos_world_destroy(world);
    return 0;
}"##;

const TB_MAIN_JNI: &str = r##"// ⟦ThreeBodyJni.java——通过已发布的 JNI 接口运行同一个世界。|ThreeBodyJni.java - the same world through the published JNI surface.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class ThreeBodyJni {
    private static final double G_C = 6.67430e-11;
    private static final double MSUN = 1.98847e30;
    private static final double AU_C = 1.495978707e11;
    private static final double LENGTH_UNIT = 0.01 * AU_C;
    private static final double DT = 5.0;

    private static double at(MemorySegment s, long offset) {
        return s.get(ValueLayout.JAVA_DOUBLE, offset);
    }

    private static double energy(long world, long[] bodies, MemorySegment[] pos,
                                 MemorySegment[] vel, double vUnit, double[] x1y1) {
        double e = 0.0;
        double[] px = new double[3], py = new double[3];
        for (int i = 0; i < 3; i++) {
            cosmosBodyTranslationOut(world, bodies[i], pos[i].address());
            cosmosBodyLinvelOut(world, bodies[i], vel[i].address());
            px[i] = at(pos[i], 0) / LENGTH_UNIT;
            py[i] = at(pos[i], 8) / LENGTH_UNIT;
            double vx = at(vel[i], 0) / vUnit, vy = at(vel[i], 8) / vUnit;
            e += 0.5 * (vx * vx + vy * vy);
        }
        for (int i = 0; i < 3; i++)
            for (int j = i + 1; j < 3; j++)
                e -= 1.0 / Math.hypot(px[i] - px[j], py[i] - py[j]);
        x1y1[0] = at(pos[0], 0) / 1e3;
        x1y1[1] = at(pos[0], 8) / 1e3;
        return e;
    }

    public static void main(String[] args) {
        System.load(args[0]);                      // ⟦libmps.so / mps.dll|libmps.so / mps.dll⟧
        double timeUnit = Math.sqrt(LENGTH_UNIT * LENGTH_UNIT * LENGTH_UNIT / (G_C * MSUN));
        double vUnit = LENGTH_UNIT / timeUnit;
        double[] x = {0.97000436, -0.97000436, 0.0};
        double[] y = {-0.24308753, 0.24308753, 0.0};
        double[] vx = {0.466203685, 0.466203685, -0.93240737};
        double[] vy = {0.43236573, 0.43236573, -0.86473146};

        long world = cosmosWorldCreate(DT, 8, 0, 1, 1, 0.0);
        if (world < 0) throw new IllegalStateException("world: " + abiLastErrorCode());
        long[] bodies = new long[3];
        for (int i = 0; i < 3; i++) {
            bodies[i] = cosmosWorldInsertBodyAsGravitySource(world,
                    cosmosSatelliteBuilder(MSUN, x[i] * LENGTH_UNIT, y[i] * LENGTH_UNIT, 0.0,
                            vx[i] * vUnit, vy[i] * vUnit, 0.0, 1.0), MSUN);
            if (bodies[i] < 0) throw new IllegalStateException("insert: " + abiLastErrorCode());
        }

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment[] pos = {arena.allocate(24), arena.allocate(24), arena.allocate(24)};
            MemorySegment[] vel = {arena.allocate(24), arena.allocate(24), arena.allocate(24)};
            double[] x1y1 = new double[2];
            System.out.printf("E0 %.12f%n", energy(world, bodies, pos, vel, vUnit, x1y1));
            for (int step = 1; step <= 900; step++) {
                if (cosmosWorldStep(world, DT) < 0)
                    throw new IllegalStateException("step " + step);
                if (step % 300 != 0) continue;
                double e = energy(world, bodies, pos, vel, vUnit, x1y1);
                System.out.printf("step %d: E %.12f, x1 %.1f km, y1 %.1f km%n",
                        step, e, x1y1[0], x1y1[1]);
            }
        } finally {
            cosmosWorldDestroy(world);
        }
    }
}"##;

const TB_MAIN_FFM: &str = r##"// ⟦ThreeBodyFfm.java——通过 Linker、SymbolLookup 和 MemorySegment 运行同一个世界。|ThreeBodyFfm.java - the same world through Linker, SymbolLookup and MemorySegment.⟧
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class ThreeBodyFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 =
            MemoryLayout.structLayout(JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE);
    private static final double G_C = 6.67430e-11;
    private static final double MSUN = 1.98847e30;
    private static final double AU_C = 1.495978707e11;
    private static final double LENGTH_UNIT = 0.01 * AU_C;
    private static final double DT = 5.0;

    private static MethodHandle fn(SymbolLookup lookup, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lookup.find(name).orElseThrow(), fd);
    }

    private static double at(MemorySegment s, long offset) {
        return s.get(JAVA_DOUBLE, offset);
    }

    private static double energy(MethodHandle tr, MethodHandle lv, MemorySegment world,
                                 long[] bodies, MemorySegment[] pos, MemorySegment[] vel,
                                 double vUnit, double[] x1y1) throws Throwable {
        double e = 0.0;
        double[] px = new double[3], py = new double[3];
        for (int i = 0; i < 3; i++) {
            tr.invokeExact(world, bodies[i], pos[i]);
            lv.invokeExact(world, bodies[i], vel[i]);
            px[i] = at(pos[i], 0) / LENGTH_UNIT;
            py[i] = at(pos[i], 8) / LENGTH_UNIT;
            double vx = at(vel[i], 0) / vUnit, vy = at(vel[i], 8) / vUnit;
            e += 0.5 * (vx * vx + vy * vy);
        }
        for (int i = 0; i < 3; i++)
            for (int j = i + 1; j < 3; j++)
                e -= 1.0 / Math.hypot(px[i] - px[j], py[i] - py[j]);
        x1y1[0] = at(pos[0], 0) / 1e3;
        x1y1[1] = at(pos[0], 8) / 1e3;
        return e;
    }

    public static void main(String[] args) throws Throwable {
        System.load(args[0]);                        // ⟦与 JNI 宿主相同的 cdylib|the same cdylib as the JNI host⟧
        SymbolLookup lookup = SymbolLookup.loaderLookup();
        if ((byte) fn(lookup, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE))
                .invokeExact() == 0)
            throw new IllegalStateException("this cdylib is not FFM-capable");

        double timeUnit = Math.sqrt(LENGTH_UNIT * LENGTH_UNIT * LENGTH_UNIT / (G_C * MSUN));
        double vUnit = LENGTH_UNIT / timeUnit;
        double[] x = {0.97000436, -0.97000436, 0.0};
        double[] y = {-0.24308753, 0.24308753, 0.0};
        double[] vx = {0.466203685, 0.466203685, -0.93240737};
        double[] vy = {0.43236573, 0.43236573, -0.86473146};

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

            long[] bodies = new long[3];
            for (int i = 0; i < 3; i++) {
                MemorySegment b = (MemorySegment) sat.invokeExact(
                        MSUN, x[i] * LENGTH_UNIT, y[i] * LENGTH_UNIT, 0.0,
                        vx[i] * vUnit, vy[i] * vUnit, 0.0, 1.0);
                bodies[i] = (long) ins.invokeExact(world, b, MSUN);
                if (bodies[i] == 0L) throw new IllegalStateException("insert failed");
            }

            MethodHandle tr = fn(lookup, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle lv = fn(lookup, "cosmos_body_linvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle st = fn(lookup, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));

            MemorySegment[] pos = {arena.allocate(VEC3), arena.allocate(VEC3), arena.allocate(VEC3)};
            MemorySegment[] vel = {arena.allocate(VEC3), arena.allocate(VEC3), arena.allocate(VEC3)};
            double[] x1y1 = new double[2];
            System.out.printf("E0 %.12f%n",
                    energy(tr, lv, world, bodies, pos, vel, vUnit, x1y1));
            for (int step = 1; step <= 900; step++) {
                if ((int) st.invokeExact(world, DT) < 0)
                    throw new IllegalStateException("step " + step);
                if (step % 300 != 0) continue;
                double e = energy(tr, lv, world, bodies, pos, vel, vUnit, x1y1);
                System.out.printf("step %d: E %.12f, x1 %.1f km, y1 %.1f km%n",
                        step, e, x1y1[0], x1y1[1]);
            }
            fn(lookup, "cosmos_world_destroy", FunctionDescriptor.ofVoid(ADDRESS))
                    .invokeExact(world);
        }
    }
}"##;

const TB_MAIN_RUST: &str = r##"// ⟦three_body.rs——三个等质量天体走 8 字形轨道，900 步 × 5 s，|three_body.rs - three equal masses on the figure-eight, 900 steps x 5 s,⟧
// ⟦通过 cosmos C ABI。  构建：rustc three_body.rs -L target/release|through the cosmos C ABI.  Build: rustc three_body.rs -L target/release⟧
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
const MSUN: f64 = 1.98847e30;
const AU_C: f64 = 1.495978707e11;
const LENGTH_UNIT: f64 = 0.01 * AU_C;
const DT: f64 = 5.0;

unsafe fn energy(world: *const CosmosWorld, bodies: &[u64; 3], v_unit: f64) -> (f64, f64, f64) {
    let mut px = [0.0; 3];
    let mut py = [0.0; 3];
    let mut e = 0.0;
    for i in 0..3 {
        let mut p = Vec3::default();
        let mut v = Vec3::default();
        cosmos_body_translation_out(world, bodies[i], &mut p);
        cosmos_body_linvel_out(world, bodies[i], &mut v);
        px[i] = p.x / LENGTH_UNIT;
        py[i] = p.y / LENGTH_UNIT;
        let vx = v.x / v_unit;
        let vy = v.y / v_unit;
        e += 0.5 * (vx * vx + vy * vy);
    }
    for i in 0..3 {
        for j in (i + 1)..3 {
            e -= 1.0 / ((px[i] - px[j]).powi(2) + (py[i] - py[j]).powi(2)).sqrt();
        }
    }
    (e, px[0] * LENGTH_UNIT / 1e3, py[0] * LENGTH_UNIT / 1e3)
}

fn main() {
    // ⟦SAFETY：世界 cdylib 在整个进程生命周期内已加载，并且下面每个句柄都来自本函数对世界的创建调用。|SAFETY: the world cdylib is loaded for the process lifetime, and every handle comes from a create call on this world in this function.⟧
    unsafe {
        let time_unit = (LENGTH_UNIT * LENGTH_UNIT * LENGTH_UNIT / (G_C * MSUN)).sqrt();
        let v_unit = LENGTH_UNIT / time_unit;
        let x = [0.97000436, -0.97000436, 0.0];
        let y = [-0.24308753, 0.24308753, 0.0];
        let vx = [0.466203685, 0.466203685, -0.93240737];
        let vy = [0.43236573, 0.43236573, -0.86473146];

        // ⟦dt、求解器迭代次数、ccd 子步、1 = Verlet、verlet 子步、软化|dt, solver iterations, ccd substeps, 1 = Verlet, verlet substeps, softening⟧
        let world = cosmos_world_create(DT, 8, 0, 1, 1, 0.0);
        if world.is_null() { eprintln!("world failed"); return; }
        let mut bodies = [0u64; 3];
        for i in 0..3 {
            bodies[i] = cosmos_world_insert_body_as_gravity_source(
                world,
                cosmos_satellite_builder(
                    MSUN, x[i] * LENGTH_UNIT, y[i] * LENGTH_UNIT, 0.0,
                    vx[i] * v_unit, vy[i] * v_unit, 0.0, 1.0,
                ),
                MSUN,
            );
            if bodies[i] == 0 { eprintln!("insert failed"); return; }
        }
        let (e0, _, _) = energy(world, &bodies, v_unit);
        println!("E0 {e0:.12}");
        for step in 1..=900 {
            if cosmos_world_step(world, DT) < 0 { eprintln!("step failed"); return; }
            if step % 300 != 0 { continue; }
            let (e, x1, y1) = energy(world, &bodies, v_unit);
            println!("step {step}: E {e:.12}, x1 {x1:.1} km, y1 {y1:.1} km");
        }
        cosmos_world_destroy(world);
    }
}"##;

/// A three-body figure-eight: equal masses, a periodic orbit and the engine's
/// Verlet step holding it over three periods, plus a 1e-6 perturbation twin.
///
/// Prose lives in `i18n/locales/*.ftl` (`tb-*`); the example is
/// `crates/mps-test/examples/three_body_dump.rs`.
pub fn ThreeBodyTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-three-body", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tb-tag") } }
                h1 { class: "page-title", { t!("tb-title") } }
                p { class: "page-desc", { t!("tb-desc") } }
            }
            div { class: "page-index", "T·57" }
        }

        // ── 0. What is computed where ────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("tb-intro") } }
            aside { class: "callout callout-warn", { t!("tb-intro-note") } }
        }

        // ── 1. The initial conditions and the units ─────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tb-s1-title") } }
            p { { t!("tb-s1-p1") } }
            p { class: "p-muted", { t!("tb-s1-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TB_S1_RS) } } }
            }
        }

        // ── 2. Energy, momentum, and the integrator ─────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tb-s2-title") } }
            p { { t!("tb-s2-p1") } }
            p { class: "p-muted", { t!("tb-s2-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TB_S2_RS) } } }
            }
        }

        // ── 3. A 1e-6 shift after three periods ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tb-s3-title") } }
            p { { t!("tb-s3-p1") } }
            p { class: "p-muted", { t!("tb-s3-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(TB_S3_RS) } } }
            }
        }

        // ── 4. The complete program, four hosts ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("tb-s4-title") } }
            p { class: "p-lead", { t!("tb-s4-p1") } }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(TB_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(TB_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(TB_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(TB_MAIN_RUST) } } }
            }
            p { class: "p-muted", { t!("tb-s4-p2") } }
            p { class: "p-muted", { t!("tb-s4-p3") } }
            div { class: "callout-note",
                p { { t!("tb-s4-note") } }
            }
        }

        }
    }
}
