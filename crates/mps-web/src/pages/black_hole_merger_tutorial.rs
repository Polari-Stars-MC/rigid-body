use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, never in an `rsx!` literal: a
// literal inside `rsx!` is parsed as a format string, so the braces in C or
// Java would start an interpolation. Interpolating the constant renders it
// verbatim.

const BM_S1_RS: &str = r##"use mps_formula::constants::{C, G, M_SUN};
use mps_formula::relativity::chirp_mass;

// ⟦36 + 29 个太阳质量：两个视界的半径分别为 106.320 km 和 85.647 km。|36 + 29 solar masses: the two horizons are 106.320 km and 85.647 km in radius.⟧
let m1 = 36.0 * M_SUN;
let m2 = 29.0 * M_SUN;
let mc = chirp_mass(m1, m2).expect("both masses positive");

// ⟦M_c = (m1 m2)^(3/5) / (m1 + m2)^(1/5)，等同于 M_c = M eta^(3/5)。|M_c = (m1 m2)^(3/5) / (m1 + m2)^(1/5), which is the same as M_c = M eta^(3/5).⟧
println!("M_c {:.6e} kg = {:.4} Msun", mc, mc / M_SUN);
println!("eta {:.5}", m1 * m2 / ((m1 + m2) * (m1 + m2)));
println!("G M_c / c^3 {:.6e} s", G * mc / (C * C * C));
// ⟦M_c 5.586717e31 kg = 28.0956 Msun, eta 0.24710, G M_c / c^3 1.383886e-4 s|M_c 5.586717e31 kg = 28.0956 Msun, eta 0.24710, G M_c / c^3 1.383886e-4 s⟧"##;

const BM_S2_RS: &str = r##"use mps_formula::constants::{C, G, M_SUN};

// ⟦公式层没有入口将 f_gw 转换为间距，因此本页使用|No entry in the formula layer turns f_gw into a separation, so the page uses⟧
// ⟦开普勒第三定律：f_gw = 2 f_orb = (1 / pi) sqrt(G M / a^3)。|Kepler's third law: f_gw = 2 f_orb = (1 / pi) sqrt(G M / a^3).⟧
let m1 = 36.0 * M_SUN;
let m2 = 29.0 * M_SUN;
let m_tot = m1 + m2;
let f_gw = 20.0;
let pi_f = std::f64::consts::PI * f_gw;
let a = (G * m_tot / (pi_f * pi_f)).cbrt();
let v = (G * m_tot / a).sqrt();

// ⟦质心按质量反比分割间距。|The barycentre splits the separation in the inverse mass ratio.⟧
println!("a {:.3} km, v_rel {:.3} km/s = {:.5} c", a / 1e3, v / 1e3, v / C);
println!("r1 {:.3} km, r2 {:.3} km", a * m2 / m_tot / 1e3, a * m1 / m_tot / 1e3);
println!("v1 {:.3} km/s, v2 {:.3} km/s, P {:.4} s",
         v * m2 / m_tot / 1e3, v * m1 / m_tot / 1e3, 2.0 / f_gw);
// ⟦a 1297.656 km, v_rel 81534.109 km/s = 0.27197 c|a 1297.656 km, v_rel 81534.109 km/s = 0.27197 c⟧
// ⟦r1 578.954 km, r2 718.702 km, v1 36376.756 km/s, v2 45157.353 km/s, P 0.1000 s|r1 578.954 km, r2 718.702 km, v1 36376.756 km/s, v2 45157.353 km/s, P 0.1000 s⟧"##;

const BM_S3_RS: &str = r##"use mps_formula::constants::M_SUN;
use mps_formula::relativity::{
    chirp_mass, gw_frequency_derivative, gw_inspiral_time_to_coalescence,
};

let mc = chirp_mass(36.0 * M_SUN, 29.0 * M_SUN).expect("positive masses");
let dfdt = gw_frequency_derivative(20.0, mc).expect("positive f and M_c");
let tc = gw_inspiral_time_to_coalescence(mc, 20.0).expect("positive f and M_c");
let tc_isco = gw_inspiral_time_to_coalescence(mc, 67.6468).expect("positive f and M_c");

println!("df/dt {:.4} Hz/s", dfdt);
println!("t_c {:.6} s, at the ISCO {:.6} s", tc, tc_isco);
println!("cycles (8/5) f t_c {:.4}", 1.6 * 20.0 * tc);
// ⟦df/dt 8.8711 Hz/s，t_c 0.845441 s，在 ISCO 处 0.032797 s|df/dt 8.8711 Hz/s, t_c 0.845441 s, at the ISCO 0.032797 s⟧
// ⟦周期数 27.0541，即引力波周期两倍下的 13.5271 圈轨道|cycles 27.0541, which is 13.5271 orbits at twice the GW period⟧"##;

const BM_S4_RS: &str = r##"use mps_formula::constants::{C, M_SUN, PARSEC};
use mps_formula::relativity::{chirp_mass, gw_inspiral_snr, gw_strain_amplitude};

let mc = chirp_mass(36.0 * M_SUN, 29.0 * M_SUN).expect("positive masses");
let d = 410.0e6 * PARSEC;                        // ⟦410 Mpc 换算为米|410 Mpc in metres⟧

// ⟦h = (4 / d) (G M_c / c^2)^(5/3) (pi f)^(2/3)|h = (4 / d) (G M_c / c^2)^(5/3) (pi f)^(2/3)⟧
let h = gw_strain_amplitude(d, mc, 20.0).expect("positive inputs");

// ⟦探测器约定将 2/3 次幂放在 pi f / c 上，而不是 pi f 上，因此|The detector convention puts the 2/3 power on pi f / c, not on pi f, so the⟧
// ⟦文献中的应变是该入口除以 c^(2/3) = 447933.766。|literature strain is this entry divided by c^(2/3) = 447933.766.⟧
let h_det = h / (C * C).cbrt();
let rho = gw_inspiral_snr(h_det, 20.0, 400.0, 1.0e-46).expect("valid band");

println!("h {:.6e}, divided by c^(2/3) {:.6e}", h, h_det);
println!("rho {:.2} at 410 Mpc, {:.2} at 820 Mpc", rho, rho / 2.0);
// ⟦h 2.484547e-16，除以 c^(2/3) 后为 5.546683e-22|h 2.484547e-16, divided by c^(2/3) 5.546683e-22⟧
// ⟦410 Mpc 处 rho 1081.25，820 Mpc 处 540.62|rho 1081.25 at 410 Mpc, 540.62 at 820 Mpc⟧"##;

const BM_WORLD_C: &str = r##"/* ⟦两个黑洞都是 n 体源，因此这一对会相互吸引，引擎|Both holes are n-body sources, so the pair pulls on itself and the engine⟧
   ⟦用已有的单极力积分二体问题。|integrates the two-body problem with the monopole force it already has.⟧ */
struct CosmosWorld *world = cosmos_world_create(1.0e-3, 8, 0, 2, 1, 0.0);
if (world == NULL) { printf("world failed\n"); return 1; }

/* ⟦半径只设置惯量（2/5 m r^2）：不创建碰撞体|radius only sets the inertia (2/5 m r^2): no collider is created⟧ */
uint64_t bh1 = cosmos_world_insert_body_as_gravity_source(world,
    cosmos_satellite_builder(M1, r1, 0.0, 0.0, 0.0, v1, 0.0, rs1), M1);
uint64_t bh2 = cosmos_world_insert_body_as_gravity_source(world,
    cosmos_satellite_builder(M2, -r2, 0.0, 0.0, 0.0, -v2, 0.0, rs2), M2);
if (bh1 == 0 || bh2 == 0) { printf("insert failed\n"); return 1; }

/* ⟦400 步、每步 1 ms：0.1 s 轨道每圈 100 步，共四圈。|400 steps of 1 ms: 100 steps per 0.1 s orbit, four orbits.⟧ */
for (int step = 1; step <= 400; step++) {
    if (cosmos_world_step(world, DT) < 0) { printf("step failed\n"); return 1; }
    if (step % 100 != 0) continue;
    struct Vec3 p1, p2, u1, u2;
    cosmos_body_translation_out(world, bh1, &p1);
    cosmos_body_translation_out(world, bh2, &p2);
    cosmos_body_linvel_out(world, bh1, &u1);
    cosmos_body_linvel_out(world, bh2, &u2);
    double dx = p1.x - p2.x, dy = p1.y - p2.y, dz = p1.z - p2.z;
    double wx = u1.x - u2.x, wy = u1.y - u2.y, wz = u1.z - u2.z;
    double bx = (M1 * p1.x + M2 * p2.x) / M_TOT;
    printf("step %d: sep %.3f km, v_rel %.3f km/s, bx %.1e m\n",
           step, sqrt(dx * dx + dy * dy + dz * dz) / 1e3,
           sqrt(wx * wx + wy * wy + wz * wz) / 1e3, bx);
}
/* ⟦每次打印的期望值：sep 1297.656 km、v_rel 81534.109 km/s、bx 在舍入误差内为 0 m|expected at every print: sep 1297.656 km, v_rel 81534.109 km/s, bx 0 m to roundoff⟧ */"##;

const BM_MAIN_C: &str = r##"/* ⟦binary_merger.c——两个黑洞作为 n 体源，20 Hz 下四圈轨道。|binary_merger.c - two black holes as n-body sources, four orbits at 20 Hz.⟧
   ⟦构建：cc binary_merger.c -lm -l:libmps.so（mps-jni cdylib）|Build: cc binary_merger.c -lm -l:libmps.so  (the mps-jni cdylib)⟧ */
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define G_C   6.67430e-11
#define C_C   299792458.0
#define MSUN  1.98847e30
#define M1    (36.0 * MSUN)
#define M2    (29.0 * MSUN)
#define M_TOT (M1 + M2)
#define F_GW  20.0
#define DT    1.0e-3
#define PI_C  3.14159265358979323846

int main(void) {
    /* ⟦公式层没有入口将 f_gw 转换为间距，因此这里由开普勒第三定律|No formula entry turns f_gw into a separation, so Kepler's third law does⟧
       ⟦完成：f_gw = 2 f_orb = (1 / pi) sqrt(G M / a^3)。|it here: f_gw = 2 f_orb = (1 / pi) sqrt(G M / a^3).⟧ */
    double pi_f = PI_C * F_GW;
    double a = cbrt(G_C * M_TOT / (pi_f * pi_f));
    double v = sqrt(G_C * M_TOT / a);
    double rs1 = 2.0 * G_C * M1 / (C_C * C_C);
    double rs2 = 2.0 * G_C * M2 / (C_C * C_C);
    double r1 = a * M2 / M_TOT;         /* ⟦质心分割，质量反比|barycentre split, inverse mass ratio⟧ */
    double r2 = a * M1 / M_TOT;
    double v1 = v * M2 / M_TOT;
    double v2 = v * M1 / M_TOT;
    printf("a %.3f km = %.4f horizon radii, v_rel %.3f km/s = %.5f c\n",
           a / 1e3, a / (rs1 + rs2), v / 1e3, v / C_C);

    /* ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧ */
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world failed\n"); return 1; }

    /* ⟦半径只设置惯量（2/5 m r^2）：不创建碰撞体。|The radius only sets the inertia (2/5 m r^2): no collider is created.⟧ */
    uint64_t bh1 = cosmos_world_insert_body_as_gravity_source(world,
        cosmos_satellite_builder(M1, r1, 0.0, 0.0, 0.0, v1, 0.0, rs1), M1);
    uint64_t bh2 = cosmos_world_insert_body_as_gravity_source(world,
        cosmos_satellite_builder(M2, -r2, 0.0, 0.0, 0.0, -v2, 0.0, rs2), M2);
    if (bh1 == 0 || bh2 == 0) { printf("insert failed\n"); return 1; }

    /* ⟦400 步、每步 1 ms：0.1 s 轨道每圈 100 步，共四圈。|400 steps of 1 ms: 100 steps per 0.1 s orbit, four orbits.⟧ */
    for (int step = 1; step <= 400; step++) {
        if (cosmos_world_step(world, DT) < 0) { printf("step failed\n"); return 1; }
        if (step % 100 != 0) continue;
        struct Vec3 p1, p2, u1, u2;
        cosmos_body_translation_out(world, bh1, &p1);
        cosmos_body_translation_out(world, bh2, &p2);
        cosmos_body_linvel_out(world, bh1, &u1);
        cosmos_body_linvel_out(world, bh2, &u2);
        double dx = p1.x - p2.x, dy = p1.y - p2.y, dz = p1.z - p2.z;
        double wx = u1.x - u2.x, wy = u1.y - u2.y, wz = u1.z - u2.z;
        double bx = (M1 * p1.x + M2 * p2.x) / M_TOT;
        printf("step %d: sep %.3f km, v_rel %.3f km/s, bx %.1e m\n",
               step, sqrt(dx * dx + dy * dy + dz * dz) / 1e3,
               sqrt(wx * wx + wy * wy + wz * wz) / 1e3, bx);
    }
    cosmos_world_destroy(world);
    return 0;
}"##;

const BM_MAIN_JNI: &str = r##"// ⟦BinaryJni.java——通过已发布的 JNI 接口运行同一个世界。|BinaryJni.java - the same world through the published JNI surface.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class BinaryJni {
    private static final double G_C = 6.67430e-11;
    private static final double C_C = 299792458.0;
    private static final double MSUN = 1.98847e30;
    private static final double M1 = 36.0 * MSUN;
    private static final double M2 = 29.0 * MSUN;
    private static final double M_TOT = M1 + M2;
    private static final double F_GW = 20.0;
    private static final double DT = 1.0e-3;

    private static double at(MemorySegment s, long offset) {
        return s.get(ValueLayout.JAVA_DOUBLE, offset);
    }

    public static void main(String[] args) {
        System.load(args[0]);                      // ⟦libmps.so / mps.dll|libmps.so / mps.dll⟧

        // ⟦没有 JNI 方法能访问这五个引力波入口，因此这个程序所需的|No JNI method reaches the five GW entries, so the one closed form this⟧
        // ⟦唯一闭式（开普勒转换）在这里写出。|program needs (the Kepler conversion) is written out here.⟧
        double piF = Math.PI * F_GW;
        double a = Math.cbrt(G_C * M_TOT / (piF * piF));
        double v = Math.sqrt(G_C * M_TOT / a);
        double rs1 = 2.0 * G_C * M1 / (C_C * C_C);
        double rs2 = 2.0 * G_C * M2 / (C_C * C_C);
        double r1 = a * M2 / M_TOT;
        double r2 = a * M1 / M_TOT;
        double v1 = v * M2 / M_TOT;
        double v2 = v * M1 / M_TOT;
        System.out.printf("a %.3f km, v_rel %.3f km/s%n", a / 1e3, v / 1e3);

        long world = cosmosWorldCreate(DT, 8, 0, 2, 1, 0.0);
        if (world < 0) throw new IllegalStateException("world: " + abiLastErrorCode());
        long bh1 = cosmosWorldInsertBodyAsGravitySource(world,
                cosmosSatelliteBuilder(M1, r1, 0, 0, 0, v1, 0, rs1), M1);
        long bh2 = cosmosWorldInsertBodyAsGravitySource(world,
                cosmosSatelliteBuilder(M2, -r2, 0, 0, 0, -v2, 0, rs2), M2);
        if (bh1 < 0 || bh2 < 0) throw new IllegalStateException("insert: " + abiLastErrorCode());

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p1 = arena.allocate(24), p2 = arena.allocate(24);
            MemorySegment u1 = arena.allocate(24), u2 = arena.allocate(24);
            for (int step = 1; step <= 400; step++) {
                if (cosmosWorldStep(world, DT) < 0)
                    throw new IllegalStateException("step " + step);
                if (step % 100 != 0) continue;
                cosmosBodyTranslationOut(world, bh1, p1.address());
                cosmosBodyTranslationOut(world, bh2, p2.address());
                cosmosBodyLinvelOut(world, bh1, u1.address());
                cosmosBodyLinvelOut(world, bh2, u2.address());
                double dx = at(p1, 0) - at(p2, 0);
                double dy = at(p1, 8) - at(p2, 8);
                double dz = at(p1, 16) - at(p2, 16);
                double wx = at(u1, 0) - at(u2, 0);
                double wy = at(u1, 8) - at(u2, 8);
                double wz = at(u1, 16) - at(u2, 16);
                double bx = (M1 * at(p1, 0) + M2 * at(p2, 0)) / M_TOT;
                System.out.printf("step %d: sep %.3f km, v_rel %.3f km/s, bx %.1e m%n",
                        step, Math.sqrt(dx * dx + dy * dy + dz * dz) / 1e3,
                        Math.sqrt(wx * wx + wy * wy + wz * wz) / 1e3, bx);
            }
        } finally {
            cosmosWorldDestroy(world);
        }
    }
}"##;

const BM_MAIN_FFM: &str = r##"// ⟦BinaryFfm.java——通过 Linker、SymbolLookup 和 MemorySegment 运行同一个世界。|BinaryFfm.java - the same world through Linker, SymbolLookup and MemorySegment.⟧
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class BinaryFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 =
            MemoryLayout.structLayout(JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE);
    private static final double G_C = 6.67430e-11;
    private static final double C_C = 299792458.0;
    private static final double MSUN = 1.98847e30;
    private static final double M1 = 36.0 * MSUN;
    private static final double M2 = 29.0 * MSUN;
    private static final double M_TOT = M1 + M2;
    private static final double F_GW = 20.0;
    private static final double DT = 1.0e-3;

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

        double piF = Math.PI * F_GW;
        double a = Math.cbrt(G_C * M_TOT / (piF * piF));
        double v = Math.sqrt(G_C * M_TOT / a);
        double rs1 = 2.0 * G_C * M1 / (C_C * C_C);
        double rs2 = 2.0 * G_C * M2 / (C_C * C_C);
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
            // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps,⟧
            // ⟦软化：六个标量，没有按值传递的结构体。|softening: six scalars, no struct by value.⟧
            MemorySegment world = (MemorySegment) fn(lookup, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE))
                    .invokeExact(DT, 8, 0, 2, 1, 0.0);
            if (world.address() == 0L) throw new IllegalStateException("world failed");

            MemorySegment b1 = (MemorySegment) sat.invokeExact(M1, r1, 0.0, 0.0, 0.0, v1, 0.0, rs1);
            MemorySegment b2 = (MemorySegment) sat.invokeExact(M2, -r2, 0.0, 0.0, 0.0, -v2, 0.0, rs2);
            long bh1 = (long) ins.invokeExact(world, b1, M1);
            long bh2 = (long) ins.invokeExact(world, b2, M2);
            if (bh1 == 0L || bh2 == 0L) throw new IllegalStateException("insert failed");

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
                tr.invokeExact(world, bh1, p1);
                tr.invokeExact(world, bh2, p2);
                lv.invokeExact(world, bh1, u1);
                lv.invokeExact(world, bh2, u2);
                double dx = at(p1, 0) - at(p2, 0);
                double dy = at(p1, 8) - at(p2, 8);
                double dz = at(p1, 16) - at(p2, 16);
                double wx = at(u1, 0) - at(u2, 0);
                double wy = at(u1, 8) - at(u2, 8);
                double wz = at(u1, 16) - at(u2, 16);
                System.out.printf("step %d: sep %.3f km, v_rel %.3f km/s%n",
                        step, Math.sqrt(dx * dx + dy * dy + dz * dz) / 1e3,
                        Math.sqrt(wx * wx + wy * wy + wz * wz) / 1e3);
            }
            fn(lookup, "cosmos_world_destroy", FunctionDescriptor.ofVoid(ADDRESS))
                    .invokeExact(world);
        }
    }
}"##;

const BM_MAIN_RUST: &str = r##"// ⟦binary_merger.rs——两个黑洞作为 n 体源，20 Hz 下四圈轨道，|binary_merger.rs - two black holes as n-body sources, four orbits at 20 Hz,⟧
// ⟦通过 cosmos C ABI。  构建：rustc binary_merger.rs -L target/release|through the cosmos C ABI.  Build: rustc binary_merger.rs -L target/release⟧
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
const M1: f64 = 36.0 * MSUN;
const M2: f64 = 29.0 * MSUN;
const M_TOT: f64 = M1 + M2;
const F_GW: f64 = 20.0;
const DT: f64 = 1.0e-3;

fn main() {
    // ⟦SAFETY：世界 cdylib 在整个进程生命周期内已加载，并且|SAFETY: the world cdylib is loaded for the process lifetime, and every⟧
    // ⟦下面的每个句柄都来自此函数中对该世界的创建调用。|handle below comes from a create call on this world in this function.⟧
    unsafe {
        // ⟦公式层没有入口将 f_gw 转换为间距，因此开普勒第三定律|No formula entry turns f_gw into a separation, so Kepler's third law⟧
        // ⟦在这里完成：f_gw = 2 f_orb = (1 / pi) sqrt(G M / a^3)。|does it here: f_gw = 2 f_orb = (1 / pi) sqrt(G M / a^3).⟧
        let pi_f = std::f64::consts::PI * F_GW;
        let a = (G_C * M_TOT / (pi_f * pi_f)).cbrt();
        let v = (G_C * M_TOT / a).sqrt();
        let rs1 = 2.0 * G_C * M1 / (C_C * C_C);
        let rs2 = 2.0 * G_C * M2 / (C_C * C_C);
        let r1 = a * M2 / M_TOT;            // ⟦质心分割，质量反比|barycentre split, inverse mass ratio⟧
        let r2 = a * M1 / M_TOT;
        let v1 = v * M2 / M_TOT;
        let v2 = v * M1 / M_TOT;
        println!("a {:.3} km = {:.4} horizon radii, v_rel {:.3} km/s = {:.5} c",
                 a / 1e3, a / (rs1 + rs2), v / 1e3, v / C_C);

        // ⟦dt、求解器迭代次数、ccd 子步、2 = Yoshida4、verlet 子步、软化|dt, solver iterations, ccd substeps, 2 = Yoshida4, verlet substeps, softening⟧
        let world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
        if world.is_null() { println!("world failed"); return; }

        // ⟦半径只设置惯量（2/5 m r^2）：不创建碰撞体。|The radius only sets the inertia (2/5 m r^2): no collider is created.⟧
        let bh1 = cosmos_world_insert_body_as_gravity_source(
            world, cosmos_satellite_builder(M1, r1, 0.0, 0.0, 0.0, v1, 0.0, rs1), M1);
        let bh2 = cosmos_world_insert_body_as_gravity_source(
            world, cosmos_satellite_builder(M2, -r2, 0.0, 0.0, 0.0, -v2, 0.0, rs2), M2);
        if bh1 == 0 || bh2 == 0 {
            println!("insert failed");
            cosmos_world_destroy(world);
            return;
        }

        let (mut p1, mut p2) = (Vec3::default(), Vec3::default());
        let (mut u1, mut u2) = (Vec3::default(), Vec3::default());

        // ⟦400 步、每步 1 ms：0.1 s 轨道每圈 100 步，共四圈。|400 steps of 1 ms: 100 steps per 0.1 s orbit, four orbits.⟧
        for step in 1..=400 {
            if cosmos_world_step(world, DT) < 0 { println!("step failed"); break; }
            if step % 100 != 0 { continue; }
            cosmos_body_translation_out(world, bh1, &mut p1);
            cosmos_body_translation_out(world, bh2, &mut p2);
            cosmos_body_linvel_out(world, bh1, &mut u1);
            cosmos_body_linvel_out(world, bh2, &mut u2);
            let (dx, dy, dz) = (p1.x - p2.x, p1.y - p2.y, p1.z - p2.z);
            let (wx, wy, wz) = (u1.x - u2.x, u1.y - u2.y, u1.z - u2.z);
            let bx = (M1 * p1.x + M2 * p2.x) / M_TOT;
            println!("step {}: sep {:.3} km, v_rel {:.3} km/s, bx {:.1e} m",
                     step, (dx * dx + dy * dy + dz * dz).sqrt() / 1e3,
                     (wx * wx + wy * wy + wz * wz).sqrt() / 1e3, bx);
        }

        cosmos_world_destroy(world);
    }
}"##;

const BM_S7_RS: &str = r##"// ⟦每步读出相对位置与相对速度，按圆轨道四极辐射把相对速度乘 1 - |da/dt| dt / (2a)。|Each step reads the relative position and speed, then scales the relative speed by 1 - |da/dt| dt / (2a).⟧
let a = (p1 - p2).length();
let f_gw = (G * m_tot / (a * a * a)).sqrt() / PI;
let strain = gw_strain_amplitude(distance, m_chirp, f_gw).unwrap_or(0.0) / (C * C).cbrt();
writeln!(out, "{t:.6},{:.3},{:.3},{:.6e},{:.3},{:.3},{:.3},{:.3},{:.3}",
    a / 1e3, f_gw, strain, p1.x / 1e3, p1.y / 1e3, p2.x / 1e3, p2.y / 1e3, v_rel / 1e3)?;
if a <= a_isco { break; }

// ⟦圆轨道四极辐射：da/dt = -(64/5) G^3 m1 m2 M / (c^5 a^3)；|Circular quadrupole reaction: da/dt = -(64/5) G^3 m1 m2 M / (c^5 a^3);⟧
// ⟦按比例缩小相对速度，并按质量比重新分配，总动量保持为零。|scale the relative speed down and split it by mass ratio, keeping total momentum zero.⟧
let da_dt = -(64.0 / 5.0) * G.powi(3) * m1 * m2 * m_tot / (C.powi(5) * a.powi(3));
let damping = da_dt.abs() * DT / (2.0 * a);
let rel_vel = (u1 - u2) * (1.0 - damping);
world.set_body_linvel(bh1, rel_vel * (m2 / m_tot));
world.set_body_linvel(bh2, rel_vel * (-m1 / m_tot));
let _ = world.step(DT);
t += DT;"##;

/// A binary black hole merger — the inspiral the formula layer predicts and the
/// orbit the engine actually integrates.
///
/// Prose lives in `i18n/locales/*.ftl` (`bm-*`); every C name below is the
/// generated `cosmos.h`, every Java name is the published JNI surface
/// (`MPSNative`), and every number is recomputed from the inputs shown.
pub fn BlackHoleMergerTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-black-hole-merger", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("bm-tag") } }
                h1 { class: "page-title", { t!("bm-title") } }
                p { class: "page-desc", { t!("bm-desc") } }
            }
            div { class: "page-index", "T·49" }
        }

        // ── 0. What is computed where ───────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("bm-intro") } }
            aside { class: "callout callout-warn", { t!("bm-intro-note") } }
        }

        // ── 1. Two masses, one chirp mass ───────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bm-s1-title") } }
            p { { t!("bm-s1-p1") } }
            pre { code { { crate::code_loc::loc(BM_S1_RS) } } }
            p { class: "p-muted", { t!("bm-s1-p2") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("bm-s1-t1-h1") } }
                        th { { t!("bm-s1-t1-h2") } }
                        th { { t!("bm-s1-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("bm-s1-t1-r1c1") } }
                            td { { t!("bm-s1-t1-r1c2") } }
                            td { { t!("bm-s1-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("bm-s1-t1-r2c1") } }
                            td { { t!("bm-s1-t1-r2c2") } }
                            td { { t!("bm-s1-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("bm-s1-t1-r3c1") } }
                            td { { t!("bm-s1-t1-r3c2") } }
                            td { { t!("bm-s1-t1-r3c3") } }
                        }
                        tr {
                            td { { t!("bm-s1-t1-r4c1") } }
                            td { { t!("bm-s1-t1-r4c2") } }
                            td { { t!("bm-s1-t1-r4c3") } }
                        }
                        tr {
                            td { { t!("bm-s1-t1-r5c1") } }
                            td { { t!("bm-s1-t1-r5c2") } }
                            td { { t!("bm-s1-t1-r5c3") } }
                        }
                        tr {
                            td { { t!("bm-s1-t1-r6c1") } }
                            td { { t!("bm-s1-t1-r6c2") } }
                            td { { t!("bm-s1-t1-r6c3") } }
                        }
                    }
                }
            }
            aside { class: "callout callout-warn", { t!("bm-s1-note") } }
        }

        // ── 2. The orbit at a start frequency ───────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bm-s2-title") } }
            p { { t!("bm-s2-p1") } }
            pre { code { { crate::code_loc::loc(BM_S2_RS) } } }
            p { class: "p-muted", { t!("bm-s2-p2") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("bm-s2-t1-h1") } }
                        th { { t!("bm-s2-t1-h2") } }
                        th { { t!("bm-s2-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("bm-s2-t1-r1c1") } }
                            td { { t!("bm-s2-t1-r1c2") } }
                            td { { t!("bm-s2-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("bm-s2-t1-r2c1") } }
                            td { { t!("bm-s2-t1-r2c2") } }
                            td { { t!("bm-s2-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("bm-s2-t1-r3c1") } }
                            td { { t!("bm-s2-t1-r3c2") } }
                            td { { t!("bm-s2-t1-r3c3") } }
                        }
                        tr {
                            td { { t!("bm-s2-t1-r4c1") } }
                            td { { t!("bm-s2-t1-r4c2") } }
                            td { { t!("bm-s2-t1-r4c3") } }
                        }
                        tr {
                            td { { t!("bm-s2-t1-r5c1") } }
                            td { { t!("bm-s2-t1-r5c2") } }
                            td { { t!("bm-s2-t1-r5c3") } }
                        }
                    }
                }
            }
            aside { class: "callout callout-warn", { t!("bm-s2-note") } }
        }

        // ── 3. The frequency derivative and the time to coalescence ─────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bm-s3-title") } }
            p { { t!("bm-s3-p1") } }
            pre { code { { crate::code_loc::loc(BM_S3_RS) } } }
            p { class: "p-muted", { t!("bm-s3-p2") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("bm-s3-t1-h1") } }
                        th { { t!("bm-s3-t1-h2") } }
                        th { { t!("bm-s3-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("bm-s3-t1-r1c1") } }
                            td { { t!("bm-s3-t1-r1c2") } }
                            td { { t!("bm-s3-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("bm-s3-t1-r2c1") } }
                            td { { t!("bm-s3-t1-r2c2") } }
                            td { { t!("bm-s3-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("bm-s3-t1-r3c1") } }
                            td { { t!("bm-s3-t1-r3c2") } }
                            td { { t!("bm-s3-t1-r3c3") } }
                        }
                        tr {
                            td { { t!("bm-s3-t1-r4c1") } }
                            td { { t!("bm-s3-t1-r4c2") } }
                            td { { t!("bm-s3-t1-r4c3") } }
                        }
                        tr {
                            td { { t!("bm-s3-t1-r5c1") } }
                            td { { t!("bm-s3-t1-r5c2") } }
                            td { { t!("bm-s3-t1-r5c3") } }
                        }
                    }
                }
            }
            aside { class: "callout callout-warn", { t!("bm-s3-note") } }
        }

        // ── 4. Strain at a distance, and the inspiral SNR ───────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bm-s4-title") } }
            p { { t!("bm-s4-p1") } }
            pre { code { { crate::code_loc::loc(BM_S4_RS) } } }
            p { class: "p-muted", { t!("bm-s4-p2") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("bm-s4-t1-h1") } }
                        th { { t!("bm-s4-t1-h2") } }
                        th { { t!("bm-s4-t1-h3") } }
                    } }
                    tbody {
                        tr {
                            td { { t!("bm-s4-t1-r1c1") } }
                            td { { t!("bm-s4-t1-r1c2") } }
                            td { { t!("bm-s4-t1-r1c3") } }
                        }
                        tr {
                            td { { t!("bm-s4-t1-r2c1") } }
                            td { { t!("bm-s4-t1-r2c2") } }
                            td { { t!("bm-s4-t1-r2c3") } }
                        }
                        tr {
                            td { { t!("bm-s4-t1-r3c1") } }
                            td { { t!("bm-s4-t1-r3c2") } }
                            td { { t!("bm-s4-t1-r3c3") } }
                        }
                        tr {
                            td { { t!("bm-s4-t1-r4c1") } }
                            td { { t!("bm-s4-t1-r4c2") } }
                            td { { t!("bm-s4-t1-r4c3") } }
                        }
                        tr {
                            td { { t!("bm-s4-t1-r5c1") } }
                            td { { t!("bm-s4-t1-r5c2") } }
                            td { { t!("bm-s4-t1-r5c3") } }
                        }
                    }
                }
            }
            aside { class: "callout callout-warn", { t!("bm-s4-note") } }
        }

        // ── 5. The world: two sources that pull on each other ───────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bm-s5-title") } }
            p { { t!("bm-s5-p1") } }
            p { class: "p-muted", { t!("bm-s5-p2") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(BM_WORLD_C) } } }
            }
            p { class: "p-muted", { t!("bm-s5-p3") } }
            aside { class: "callout callout-warn", { t!("bm-s5-note") } }
        }

        // ── 6. The complete program, four hosts ─────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bm-s6-title") } }
            p { class: "p-lead", { t!("bm-s6-p1") } }
            div { class: "code-lang-group",
                pre { "data-lang": "c", code { { crate::code_loc::loc(BM_MAIN_C) } } }
                pre { "data-lang": "jni", code { { crate::code_loc::loc(BM_MAIN_JNI) } } }
                pre { "data-lang": "ffm", code { { crate::code_loc::loc(BM_MAIN_FFM) } } }
                pre { "data-lang": "rust", code { { crate::code_loc::loc(BM_MAIN_RUST) } } }
            }
            p { class: "p-muted", { t!("bm-s6-p2") } }
            p { class: "p-muted", { t!("bm-s6-p3") } }
            div { class: "callout-note",
                p { { t!("bm-s6-p4") } }
            }
        }


        // ── 7. From the circular orbit to the ISCO ─────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("bm-s7-title") } }
            p { { t!("bm-s7-p1") } }
            div { class: "code-block",
                pre { code { { crate::code_loc::loc(BM_S7_RS) } } }
            }
            p { class: "p-muted", { t!("bm-s7-p2") } }
            p { class: "p-muted", { t!("bm-s7-p3") } }
            div { class: "callout-note",
                p { { t!("bm-s7-note") } }
            }
        }

        }
    }
}
