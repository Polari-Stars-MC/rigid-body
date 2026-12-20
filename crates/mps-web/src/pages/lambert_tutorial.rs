use dioxus::prelude::*;
use dioxus_i18n::t;

// The C program is one translation unit against cosmos.h only: rigid_body.h
// typedefs struct Bool as well, so the two published headers cannot share a
// translation unit, and the Lambert solver has no C exit at all. The solve is
// therefore the Rust block below, and the C program flies the arc it printed -
// the impulse components are the solver's own output, not a second derivation.
//
// The snippets live in module-level constants: a literal inside `rsx!` is
// parsed as a format string, so every brace in C or Java would start an
// interpolation. Interpolating the constant as an expression renders verbatim.

const LB_PLAN_RUST: &str = r##"use mps_formula::celestial_data::EARTH_GM;
use mps_formula::ffi::Vec3;
use mps_formula::spaceflight::lambert_universal_variable;

// ⟦下面 C 程序飞行的几何：7 000 km 圆上的一个目标，以及|The geometry the C program below flies: a target on the 7 000 km circle and⟧
// ⟦同一圆上落后它 20 deg 的拦截器，要在 1 800 s 内拦截。|an interceptor 20 deg behind it on the same circle, with 1 800 s to intercept.⟧
let r_t = 7.0e6;
let behind = 20.0_f64.to_radians();
let tof = 1800.0;

// ⟦瞄准点是解析的：目标所在圆前进 n_t tof，所以|The aim point is analytic: the target's circle advances by n_t tof, so the⟧
// ⟦弧线终止于 111.1775 deg，跨度为 131.1775 deg。|arc ends at 111.1775 deg and spans 131.1775 deg.⟧
let n_t = (EARTH_GM / (r_t * r_t * r_t)).sqrt();
let theta = n_t * tof;
let r1 = Vec3 { x: r_t * behind.cos(), y: -r_t * behind.sin(), z: 0.0 };
let r2 = Vec3 { x: r_t * theta.cos(), y: r_t * theta.sin(), z: 0.0 };
let v_circ = (EARTH_GM / r_t).sqrt();

// ⟦求解：两个位置向量、一个飞行时间、一个 mu。Prograde true|The solve: two position vectors, one time of flight, one mu. Prograde true⟧
// ⟦走短弧（131.1775 deg）；false 走长弧（228.8225 deg）|takes the short way (131.1775 deg); false takes the long way (228.8225 deg)⟧
// ⟦经过同样的两个点，这是一条不同且昂贵得多的弧。|through the same two points, which is a different and far more expensive arc.⟧
let (v1, v2) = lambert_universal_variable(r1, r2, tof, EARTH_GM, true)
    .expect("the short-way arc converges");
let (v1_long, _) = lambert_universal_variable(r1, r2, tof, EARTH_GM, false)
    .expect("the long-way arc converges too");

// ⟦Vec3 是普通的 repr(C) 结构体，所以算术直接写出。这个冲量|Vec3 is a plain repr(C) struct, so the arithmetic is written out. The impulse⟧
// ⟦是 v1 减去拦截器已有的圆轨道速度；速度差|is v1 minus the circular velocity the interceptor already owns; the speed⟧
// ⟦本身只是其中的沿迹分量。|change alone is only the along-track part of it.⟧
let speed = |v: Vec3| (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
let dvx = v1.x - v_circ * behind.sin();
let dvy = v1.y - v_circ * behind.cos();
let dv = (dvx * dvx + dvy * dvy).sqrt();
let dv_long = ((v1_long.x - v_circ * behind.sin()).powi(2)
    + (v1_long.y - v_circ * behind.cos()).powi(2)).sqrt();

println!("n_t {n_t:.10e} rad/s, target travel {:.4} deg", theta.to_degrees());
println!("v1 ({:.4}, {:.4}) m/s, |v1| {:.4}", v1.x, v1.y, speed(v1));
println!("v2 ({:.4}, {:.4}) m/s, |v2| {:.4}", v2.x, v2.y, speed(v2));
println!("impulse {dv:.4} m/s, speed-only {:.4} m/s", speed(v2) - v_circ);
println!("long way {dv_long:.4} m/s");

// ⟦n_t 1.0780076125e-3 rad/s，目标行进 111.1775 deg|n_t 1.0780076125e-3 rad/s, target travel 111.1775 deg⟧
// ⟦v1 (1499.2994, 7793.8783) m/s，/v1/ 7936.7775|v1 (1499.2994, 7793.8783) m/s, /v1/ 7936.7775⟧
// ⟦v2 (-7761.4217, -1659.1476) m/s，/v2/ 7936.7775|v2 (-7761.4217, -1659.1476) m/s, /v2/ 7936.7775⟧
// ⟦冲量 1289.9395 m/s，仅速度变化 390.7242 m/s|impulse 1289.9395 m/s, speed-only 390.7242 m/s⟧
// ⟦长弧 14837.6362 m/s|long way 14837.6362 m/s⟧
"##;

const LB_MAIN_C: &str = r##"/* ⟦lambert.c —— 一个 Lambert 拦截器：一次冲量把拦截器送上|lambert.c - a Lambert interceptor: one impulse puts the interceptor on the⟧
   ⟦二体解规划出的转移弧，到达是测量得到的，而不是|transfer arc a two-body solve planned, and the arrival is measured rather⟧
   ⟦假设的。构建：cc lambert.c -lm -l:libmps.so|than assumed. Build: cc lambert.c -lm -l:libmps.so⟧
⟦|⟧
   ⟦仅包含 cosmos.h：rigid_body.h 也 typedef struct Bool，所以两个|cosmos.h only: rigid_body.h typedefs struct Bool as well, so the two⟧
   ⟦已发布的头文件不能共用一个翻译单元。求解是本页|published headers cannot share a translation unit. The solve is the Rust⟧
   ⟦的 Rust 代码块；本程序飞行它打印出的弧。|block on this page; this program flies the arc it printed.⟧ */
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU        3.986004415e14       /* ⟦m^3/s^2，EARTH_GM|m^3/s^2, EARTH_GM⟧ */
#define R_T       7.0e6                /* ⟦m，目标所在圆|m, the target's circle⟧ */
#define BEHIND    0.34906585039886590  /* ⟦rad，落后目标 20 deg|rad, 20 deg behind the target⟧ */
#define TOF       1800.0               /* ⟦s，规划的飞行时间|s, the planned time of flight⟧ */
#define DT        1.0                  /* ⟦s，一次世界步和一次点火步|s, one world step and one burn step⟧ */
#define ISP       300.0                /* ⟦s|s⟧ */
#define G0        9.80665              /* ⟦m/s^2，标准重力|m/s^2, standard gravity⟧ */
#define M_DRY     600.0                /* ⟦kg|kg⟧ */
#define M_PROP    900.0                /* ⟦kg|kg⟧ */
#define M_TGT     4000.0               /* ⟦kg|kg⟧ */
#define MISS_MAX  100.0                /* ⟦m，到达检查|m, the arrival check⟧ */

/* ⟦规划：拦截器起点处的 Lambert 出发速度，|The plan: the Lambert departure velocity at the interceptor's start point,⟧
   ⟦由本页的公式代码块针对这一确切几何打印。|printed by the formula block on this page for this exact geometry.⟧ */
#define V1X 1499.299417
#define V1Y 7793.878289
#define V1Z 0.0

/* ⟦一次冲量 (dvx, dvy, dvz)。对点火步求逆，使其|One impulse of (dvx, dvy, dvz). The burn step is inverted so that its⟧
   ⟦平均质量规则恰好产生这个 delta-v：consumed = m dv / (Isp g0 +|average-mass rule buys exactly this delta-v: consumed = m dv / (Isp g0 +⟧
   ⟦dv / 2)，一步内的质量流就是该消耗量除以 dt。|dv / 2), and the mass flow over one step is that consumption over dt.⟧ */
static int burn(struct CosmosWorld *w, uint64_t body, double dvx, double dvy,
                double dvz, double *mass)
{
    double dv = sqrt(dvx * dvx + dvy * dvy + dvz * dvz);
    struct Vec3 dir = { dvx, dvy, dvz };    /* ⟦在入口内部归一化|normalised inside the entry⟧ */
    if (!(dv > 0.0)) return 0;
    double m = cosmos_body_mass(w, body);
    if (!(m > M_DRY)) return 0;
    double consumed = m * dv / (ISP * G0 + 0.5 * dv);
    if (consumed > m - M_DRY) consumed = m - M_DRY;
    return cosmos_apply_body_burn(w, body, M_DRY, ISP, consumed / DT, dir, DT,
                                  mass) == 0;
}

int main(void)
{
    /* ⟦1. 一个世界，地球作为唯一的场：0 阶是点质量，所以|1. One world, Earth as the only field: degree 0 is a point mass, so the⟧
          ⟦二体弧就是全部动力学。|two-body arc is the whole dynamics.⟧ */
    struct CosmosWorld *w = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (w == NULL) return 1;
    if (!cosmos_world_set_central_body(w, 3)) return 1;   /* ⟦Earth|Earth⟧ */
    if (cosmos_world_add_celestial(w, 3, 0) < 0) return 1;

    /* ⟦2. 目标沿 7 000 km 圆运行；拦截器在同一圆上落后它|2. The target runs the 7 000 km circle; the interceptor trails it by⟧
          ⟦20 deg 且速度相同，所以滑行永远无法缩小|20 deg on the same circle at the same speed, so a coast never closes⟧
          ⟦差距 —— 只有这条弧能。|the gap - the arc is the only thing that can.⟧ */
    double v_t = sqrt(MU / R_T);
    uint64_t target = cosmos_world_insert_body(w,
        cosmos_satellite_builder(M_TGT, R_T, 0.0, 0.0, 0.0, v_t, 0.0, 5.0));
    uint64_t interceptor = cosmos_world_insert_body(w,
        cosmos_satellite_builder(M_DRY + M_PROP, R_T * cos(BEHIND),
            -R_T * sin(BEHIND), 0.0, v_t * sin(BEHIND), v_t * cos(BEHIND), 0.0,
            5.0));
    if (target == 0 || interceptor == 0) return 1;

    /* ⟦3. 瞄准点是目标将要到达的位置，而不是它现在的位置：它的|3. The aim point is where the target will be, not where it is: its⟧
          ⟦圆前进 n_t TOF，所以 r2 不需要前瞻状态。|circle advances by n_t TOF, so r2 needs no lookahead state.⟧ */
    double n_t = 0.0;
    if (cosmos_mean_motion(MU, R_T, &n_t) != 0) return 1;
    double th = n_t * TOF;
    struct Vec3 r2 = { R_T * cos(th), R_T * sin(th), 0.0 };

    /* ⟦4. 一次冲量进入弧线，相对刚体实际拥有的速度|4. One impulse onto the arc, measured against the velocity the body⟧
          ⟦来度量：求解器规划了 v1，点火器施加 v1 - v_now。|actually has: the solver planned v1, the burner adds v1 - v_now.⟧ */
    struct Vec3 v_now, v1 = { V1X, V1Y, V1Z };
    if (cosmos_body_linvel_out(w, interceptor, &v_now) != 1) return 1;
    double ax = v1.x - v_now.x, ay = v1.y - v_now.y, az = v1.z - v_now.z;
    double mass = M_DRY + M_PROP;
    if (!burn(w, interceptor, ax, ay, az, &mass)) return 1;
    printf("aim %.0f %.0f m, target travel %.4f deg, burn %.3f m/s,"
           " mass %.2f kg\n", r2.x, r2.y, th * 57.29577951308232,
           sqrt(ax * ax + ay * ay + az * az), mass);

    /* ⟦5. 滑行规划的飞行时间，然后测量脱靶量，这是|5. Coast the planned time of flight, then measure the miss, which is the⟧
          ⟦本程序对求解做出的唯一断言。|only claim this program makes about the solve.⟧ */
    for (int i = 0; i < (int)(TOF / DT + 0.5); i++)
        if (cosmos_world_step(w, DT) < 0) return 1;

    struct Vec3 pc, pt;
    if (cosmos_body_translation_out(w, interceptor, &pc) != 1) return 1;
    if (cosmos_body_translation_out(w, target, &pt) != 1) return 1;
    double rx = pc.x - pt.x, ry = pc.y - pt.y, rz = pc.z - pt.z;
    double miss = sqrt(rx * rx + ry * ry + rz * rz);
    printf("arrival miss %.3f m (limit %.0f)\n", miss, MISS_MAX);
    cosmos_world_destroy(w);
    if (miss > MISS_MAX) {
        printf("intercept failed\n");
        return 1;
    }
    printf("intercept ok\n");
    return 0;
}
"##;

const LB_MAIN_JNI: &str = r##"// ⟦LambertIntercept.java —— 通过 JNI 接口的同样拦截。|LambertIntercept.java - the same intercept through the JNI surface.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class LambertIntercept {
    private static final double MU = 3.986004415e14;            // ⟦EARTH_GM，m^3/s^2|EARTH_GM, m^3/s^2⟧
    private static final double R_T = 7.0e6;                    // ⟦m，目标所在圆|m, the target's circle⟧
    private static final double BEHIND = 0.34906585039886590;   // ⟦rad，20 deg|rad, 20 deg⟧
    private static final double TOF = 1800.0;                   // ⟦s|s⟧
    private static final double DT = 1.0;                       // ⟦s|s⟧
    private static final double V1X = 1499.299417;              // ⟦规划，m/s|the plan, m/s⟧
    private static final double V1Y = 7793.878289;
    private static final double M_AFTER = 960.5720;             // ⟦kg，在 1289.94 m/s 点火之后|kg, after the 1289.94 m/s burn⟧
    private static final double LIMIT = 100.0;                  // ⟦m|m⟧

    public static void main(String[] args) {
        System.load(args[0]);                                   // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧

        // ⟦JNI 侧失败时句柄为 -1，因为 0 是真实的刚体|Handles are -1 on failure on the JNI side, because 0 is a real body⟧
        // ⟦句柄；C 入口返回 NULL，由这一层转换。|handle; the C entry returns NULL and the layer translates it.⟧
        long world = cosmosWorldCreate(DT, 8, 0, 2, 1, 0.0);
        if (world == -1) throw new IllegalStateException("world creation failed");
        if (!cosmosWorldSetCentralBody(world, 3)) throw new IllegalStateException("no Earth");
        if (cosmosWorldAddCelestial(world, 3, 0) < 0) throw new IllegalStateException("no field");

        double vT = Math.sqrt(MU / R_T);
        long target = cosmosWorldInsertBody(world,
                cosmosSatelliteBuilder(4000.0, R_T, 0.0, 0.0, 0.0, vT, 0.0, 5.0));
        // ⟦JNI 接口没有发布点火入口，也没有为 cosmos 刚体|The JNI surface publishes no burn entry and no velocity setter for a⟧
        // ⟦发布速度设置器，所以规划放到接受速度的地方：builder。|cosmos body, so the plan goes where a velocity is accepted: the builder.⟧
        // ⟦以 v1 插入到拦截器位置的刚体，是一个已经|A body inserted with v1 at the interceptor's position is a body that has⟧
        // ⟦点过火的刚体，而二体弧从不读取它的质量。|already burned, and the two-body arc never reads its mass.⟧
        long interceptor = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(M_AFTER,
                R_T * Math.cos(BEHIND), -R_T * Math.sin(BEHIND), 0.0,
                V1X, V1Y, 0.0, 5.0));
        if (target == -1 || interceptor == -1) throw new IllegalStateException("insert failed");

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24);               // ⟦Vec3 = 3 x f64|Vec3 = 3 x f64⟧
            for (int i = 0; i < (int) (TOF / DT + 0.5); i++) {
                if (cosmosWorldStep(world, DT) < 0) throw new IllegalStateException("step");
            }
            if (cosmosBodyTranslationOut(world, interceptor, p.address()) != 1)
                throw new IllegalStateException("read interceptor");
            double px = p.get(ValueLayout.JAVA_DOUBLE, 0);
            double py = p.get(ValueLayout.JAVA_DOUBLE, 8);
            if (cosmosBodyTranslationOut(world, target, p.address()) != 1)
                throw new IllegalStateException("read target");
            double miss = Math.hypot(px - p.get(ValueLayout.JAVA_DOUBLE, 0),
                                     py - p.get(ValueLayout.JAVA_DOUBLE, 8));
            System.out.printf("arrival miss %.3f m%n", miss);
            if (miss > LIMIT) throw new IllegalStateException("intercept failed");
            System.out.println("intercept ok");
        } finally {
            cosmosWorldDestroy(world);
        }
    }
}
"##;

const LB_MAIN_FFM: &str = r##"// ⟦LambertInterceptFfm.java —— 同样的拦截，通过 java.lang.foreign 调用 C 符号。|LambertInterceptFfm.java - the same intercept, C symbols through java.lang.foreign.⟧
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;

import static java.lang.foreign.ValueLayout.*;

public final class LambertInterceptFfm {
    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));

    private static final double MU = 3.986004415e14;
    private static final double R_T = 7.0e6;
    private static final double BEHIND = 0.34906585039886590;
    private static final double TOF = 1800.0, DT = 1.0;
    private static final double V1X = 1499.299417, V1Y = 7793.878289;
    private static final double M0 = 1500.0, M_DRY = 600.0, ISP = 300.0, G0 = 9.80665;
    private static final double LIMIT = 100.0;

    private static MethodHandle find(SymbolLookup lookup, String symbol,
                                     MemoryLayout result, MemoryLayout... args) {
        return LINKER.downcallHandle(
                lookup.find(symbol).orElseThrow(() -> new IllegalStateException("missing " + symbol)),
                FunctionDescriptor.of(result, args));
    }

    public static void main(String[] args) throws Throwable {
        System.load(args[0]);        // ⟦libmps：cosmos 入口、探测入口和点火入口|libmps: the cosmos entries, the probe, and the burn⟧

        SymbolLookup lookup = SymbolLookup.loaderLookup();
        // ⟦struct Bool 占一个字节，并在整数返回寄存器中返回。|struct Bool is one byte and arrives in the integer return register.⟧
        if ((byte) find(lookup, "abi_supports_ffm", JAVA_BYTE).invokeExact() == 0)
            throw new IllegalStateException("abi_supports_ffm() is false");

        MethodHandle worldCreate = find(lookup, "cosmos_world_create", ADDRESS,
                JAVA_DOUBLE, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_DOUBLE);
        MethodHandle setCentral = find(lookup, "cosmos_world_set_central_body", JAVA_BYTE,
                ADDRESS, JAVA_INT);
        MethodHandle addCelestial = find(lookup, "cosmos_world_add_celestial", JAVA_INT,
                ADDRESS, JAVA_INT, JAVA_INT);
        MethodHandle satellite = find(lookup, "cosmos_satellite_builder", ADDRESS,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE);
        MethodHandle insertBody = find(lookup, "cosmos_world_insert_body", JAVA_LONG,
                ADDRESS, ADDRESS);
        MethodHandle linvelOut = find(lookup, "cosmos_body_linvel_out", JAVA_INT,
                ADDRESS, JAVA_LONG, ADDRESS);
        MethodHandle translationOut = find(lookup, "cosmos_body_translation_out", JAVA_INT,
                ADDRESS, JAVA_LONG, ADDRESS);
        MethodHandle step = find(lookup, "cosmos_world_step", JAVA_INT,
                ADDRESS, JAVA_DOUBLE);
        // ⟦struct Vec3 按值传递，所以方向是一个 24 字节的组。|struct Vec3 travels by value, so the direction is a 24-byte group.⟧
        MethodHandle burn = find(lookup, "cosmos_apply_body_burn", JAVA_INT,
                ADDRESS, JAVA_LONG, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                VEC3, JAVA_DOUBLE, ADDRESS);
        MethodHandle destroy = LINKER.downcallHandle(
                lookup.find("cosmos_world_destroy").orElseThrow(),
                FunctionDescriptor.ofVoid(ADDRESS));

        MemorySegment world = (MemorySegment) worldCreate.invokeExact(DT, 8, 0, 2, 1, 0.0);
        if (world.address() == 0) throw new IllegalStateException("world creation failed");
        try (Arena arena = Arena.ofConfined()) {
            if ((byte) setCentral.invokeExact(world, 3) == 0)
                throw new IllegalStateException("no Earth");
            if ((int) addCelestial.invokeExact(world, 3, 0) < 0)
                throw new IllegalStateException("no field");

            double vT = Math.sqrt(MU / R_T);
            MemorySegment targetBuilder = (MemorySegment) satellite.invokeExact(
                    4000.0, R_T, 0.0, 0.0, 0.0, vT, 0.0, 5.0);
            long target = (long) insertBody.invokeExact(world, targetBuilder);
            MemorySegment interceptorBuilder = (MemorySegment) satellite.invokeExact(M0,
                    R_T * Math.cos(BEHIND), -R_T * Math.sin(BEHIND), 0.0,
                    vT * Math.sin(BEHIND), vT * Math.cos(BEHIND), 0.0, 5.0);
            long interceptor = (long) insertBody.invokeExact(world, interceptorBuilder);
            // ⟦C 契约在插入失败时返回 0；JNI 层必须|The C contract answers 0 for a failed insert; the JNI layer has to⟧
            // ⟦把它转换为 -1，因为 0 在这里是合法的打包句柄。|translate that to -1, because 0 is a legitimate packed handle here.⟧
            if (target == 0 || interceptor == 0) throw new IllegalStateException("insert failed");

            // ⟦v1 - v_now，然后对点火步的平均质量规则求逆，使|v1 - v_now, then the burn step's average-mass rule inverted, so the⟧
            // ⟦冲量以 m/s 计价并被精确实现。|impulse is sized in m/s and bought exactly.⟧
            MemorySegment out = arena.allocate(24);
            if ((int) linvelOut.invokeExact(world, interceptor, out) != 1)
                throw new IllegalStateException("read velocity");
            double dvx = V1X - out.get(JAVA_DOUBLE, 0);
            double dvy = V1Y - out.get(JAVA_DOUBLE, 8);
            double dv = Math.hypot(dvx, dvy);
            double consumed = M0 * dv / (ISP * G0 + 0.5 * dv);
            MemorySegment v = arena.allocate(VEC3);
            v.set(JAVA_DOUBLE, 0, dvx);
            v.set(JAVA_DOUBLE, 8, dvy);
            v.set(JAVA_DOUBLE, 16, 0.0);
            MemorySegment massOut = arena.allocate(8);
            if ((int) burn.invokeExact(world, interceptor, M_DRY, ISP, consumed / DT,
                    v, DT, massOut) != 0)
                throw new IllegalStateException("burn rejected");

            for (int i = 0; i < (int) (TOF / DT + 0.5); i++)
                if ((int) step.invokeExact(world, DT) < 0) throw new IllegalStateException("step");

            if ((int) translationOut.invokeExact(world, interceptor, out) != 1)
                throw new IllegalStateException("read interceptor");
            double px = out.get(JAVA_DOUBLE, 0), py = out.get(JAVA_DOUBLE, 8);
            if ((int) translationOut.invokeExact(world, target, out) != 1)
                throw new IllegalStateException("read target");
            double miss = Math.hypot(px - out.get(JAVA_DOUBLE, 0),
                                     py - out.get(JAVA_DOUBLE, 8));
            System.out.printf("burn %.3f m/s, mass %.3f kg, arrival miss %.3f m%n",
                    dv, massOut.get(JAVA_DOUBLE, 0), miss);
            if (miss > LIMIT) throw new IllegalStateException("intercept failed");
            System.out.println("intercept ok");
        } finally {
            destroy.invokeExact(world);
        }
    }
}
"##;

const LB_MAIN_RUST: &str = r##"// ⟦lambert_intercept.rs —— 从 Rust 对 C ABI 实现同样的拦截。|lambert_intercept.rs - the same intercept against the C ABI from Rust.⟧
// ⟦Lambert 求解是上面的公式代码块；这个宿主飞行它|The Lambert solve is the formula block above; this host flies the arc it⟧
// ⟦打印出的弧，并使用 JNI 接口无法表达的点火。|printed, with the burn the JNI surface cannot express.⟧
//⟦|⟧
// ⟦构建：cargo build --release -p mps-jni|Build: cargo build --release -p mps-jni⟧
//        ⟦rustc lambert_intercept.rs --edition 2024 -L target/release -lmps|rustc lambert_intercept.rs --edition 2024 -L target/release -lmps⟧

#[derive(Clone, Copy)]
#[repr(C)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

#[repr(C)]
struct CosmosWorld {
    _opaque: [u8; 0],
}

#[repr(C)]
struct CosmosRigidBodyBuilder {
    _opaque: [u8; 0],
}

unsafe extern "C" {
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
    fn cosmos_mean_motion(gm: f64, semi_major_axis: f64, out: *mut f64) -> u32;
    fn cosmos_body_mass(world: *const CosmosWorld, body: u64) -> f64;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_body_translation_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_apply_body_burn(world: *mut CosmosWorld, body: u64, dry_mass: f64,
                              isp: f64, mass_flow: f64, direction: Vec3, dt: f64,
                              out_mass: *mut f64) -> u32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_world_destroy(world: *mut CosmosWorld);
}

const MU: f64 = 3.986_004_415e14;               // ⟦EARTH_GM，m^3/s^2|EARTH_GM, m^3/s^2⟧
const R_T: f64 = 7.0e6;                         // ⟦m，目标所在圆|m, the target's circle⟧
const BEHIND: f64 = 0.349_065_850_398_865_9;    // ⟦rad，20 deg|rad, 20 deg⟧
const TOF: f64 = 1800.0;                        // ⟦s|s⟧
const DT: f64 = 1.0;                            // ⟦s|s⟧
const ISP: f64 = 300.0;
const G0: f64 = 9.806_65;
const M_DRY: f64 = 600.0;
const M_PROP: f64 = 900.0;
const M_TGT: f64 = 4000.0;
const MISS_MAX: f64 = 100.0;
const V1X: f64 = 1499.299_417;                  // ⟦规划，m/s|the plan, m/s⟧
const V1Y: f64 = 7793.878_289;

// ⟦一次冲量 (dvx, dvy, dvz)。对点火步的平均质量规则|One impulse of (dvx, dvy, dvz). The burn step's average-mass rule is⟧
// ⟦求逆，使冲量被精确实现：|inverted so the impulse is bought exactly:⟧
//   ⟦consumed = m dv / (Isp g0 + dv / 2).|consumed = m dv / (Isp g0 + dv / 2).⟧
fn burn(world: *mut CosmosWorld, body: u64, dvx: f64, dvy: f64, dvz: f64,
        mass: &mut f64) -> bool {
    let dv = (dvx * dvx + dvy * dvy + dvz * dvz).sqrt();
    if !(dv > 0.0) {
        return false;
    }
    let m = unsafe { cosmos_body_mass(world, body) };
    if !(m > M_DRY) {
        return false;
    }
    let mut consumed = m * dv / (ISP * G0 + 0.5 * dv);
    if consumed > m - M_DRY {
        consumed = m - M_DRY;
    }
    let direction = Vec3 { x: dvx, y: dvy, z: dvz };   // ⟦在入口内部归一化|normalised inside the entry⟧
    unsafe {
        cosmos_apply_body_burn(world, body, M_DRY, ISP, consumed / DT, direction, DT, mass) == 0
    }
}

fn main() {
    unsafe {
        // ⟦一个世界，地球作为唯一的场：0 阶是点质量。|One world, Earth as the only field: degree 0 is a point mass.⟧
        let world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
        if world.is_null() {
            panic!("world creation failed");
        }
        if cosmos_world_set_central_body(world, 3) == 0 {     // ⟦Earth|Earth⟧
            panic!("no Earth");
        }
        if cosmos_world_add_celestial(world, 3, 0) < 0 {
            panic!("no field");
        }

        // ⟦目标和拦截器在同一圆上互相跟随。|The target and the interceptor trail each other on the same circle.⟧
        let v_t = (MU / R_T).sqrt();
        let target = cosmos_world_insert_body(world, cosmos_satellite_builder(
            M_TGT, R_T, 0.0, 0.0, 0.0, v_t, 0.0, 5.0));
        let interceptor = cosmos_world_insert_body(world, cosmos_satellite_builder(
            M_DRY + M_PROP, R_T * BEHIND.cos(), -R_T * BEHIND.sin(), 0.0,
            v_t * BEHIND.sin(), v_t * BEHIND.cos(), 0.0, 5.0));
        if target == 0 || interceptor == 0 {
            panic!("insert failed");
        }

        // ⟦瞄准点是目标将要到达的位置，而不是它现在的位置。|The aim point is where the target will be, not where it is.⟧
        let mut n_t = 0.0;
        if cosmos_mean_motion(MU, R_T, &mut n_t) != 0 {
            panic!("mean motion");
        }
        let th = n_t * TOF;
        let r2 = Vec3 { x: R_T * th.cos(), y: R_T * th.sin(), z: 0.0 };

        // ⟦v1 - v_now，相对刚体实际拥有的速度来度量。|v1 - v_now, measured against the velocity the body actually has.⟧
        let mut v_now = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        if cosmos_body_linvel_out(world, interceptor, &mut v_now) != 1 {
            panic!("read velocity");
        }
        let (ax, ay, az) = (V1X - v_now.x, V1Y - v_now.y, 0.0 - v_now.z);
        let mut mass = M_DRY + M_PROP;
        if !burn(world, interceptor, ax, ay, az, &mut mass) {
            panic!("burn rejected");
        }
        println!("aim {:.0} {:.0} m, target travel {:.4} deg, burn {:.3} m/s, mass {:.2} kg",
                 r2.x, r2.y, th.to_degrees(),
                 (ax * ax + ay * ay + az * az).sqrt(), mass);

        // ⟦滑行规划的飞行时间，然后测量脱靶量。|Coast the planned time of flight, then measure the miss.⟧
        for _ in 0..(TOF / DT + 0.5) as u32 {
            if cosmos_world_step(world, DT) < 0 {
                panic!("step");
            }
        }
        let mut pc = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        let mut pt = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        if cosmos_body_translation_out(world, interceptor, &mut pc) != 1 {
            panic!("read interceptor");
        }
        if cosmos_body_translation_out(world, target, &mut pt) != 1 {
            panic!("read target");
        }
        let (rx, ry, rz) = (pc.x - pt.x, pc.y - pt.y, pc.z - pt.z);
        let miss = (rx * rx + ry * ry + rz * rz).sqrt();
        println!("arrival miss {:.3} m (limit {:.0})", miss, MISS_MAX);

        cosmos_world_destroy(world);
        if miss > MISS_MAX {
            println!("intercept failed");
            std::process::exit(1);
        }
        println!("intercept ok");
    }
}"##;

/// Lambert intercept - one impulse onto a transfer arc solved from two positions.
///
/// Prose lives in `i18n/locales/*.ftl` (`lb-*`); the code lives in the constants
/// above, so no snippet passes through the i18n pipeline. The C program is
/// cosmos-only and the Lambert solve is the Rust block, because `cosmos.h` and
/// `rigid_body.h` both typedef `struct Bool` and the solver has no C exit.
pub fn LambertTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-lambert", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("lb-tag") } }
                h1 { class: "page-title", { t!("lb-title") } }
                p { class: "page-desc", { t!("lb-desc") } }
            }
            div { class: "page-index", "T·52" }
        }

            // ── Page intro ─────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("lb-intro") } }
            }

            // ── 1. The time-of-flight equation ─────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("lb-s1-title") } }
                p { class: "p-lead", { t!("lb-s1-p1") } }
                p { class: "p-muted", { t!("lb-s1-p2") } }
                p { class: "p-muted", { t!("lb-s1-p3") } }
                p { class: "p-muted", { t!("lb-s1-p4") } }
                div { class: "callout-note",
                    p { { t!("lb-s1-note") } }
                }
            }

            // ── 2. The worked intercept ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("lb-s2-title") } }
                p { class: "p-lead", { t!("lb-s2-p1") } }

                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("lb-s2-th1") } }
                            th { { t!("lb-s2-th2") } }
                            th { { t!("lb-s2-th3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("lb-s2-r1") } }
                                td { "131.1775 deg" }
                                td { "acos(r1 . r2 / (r1 r2))" }
                            }
                            tr {
                                td { { t!("lb-s2-r2") } }
                                td { "111.1775 deg, 1.940413702 rad" }
                                td { "n_t TOF" }
                            }
                            tr {
                                td { { t!("lb-s2-r3") } }
                                td { "(1499.2994, 7793.8783) m/s" }
                                td { "lambert_universal_variable" }
                            }
                            tr {
                                td { { t!("lb-s2-r4") } }
                                td { "1289.9395 m/s" }
                                td { "|v1 - v_now|" }
                            }
                            tr {
                                td { { t!("lb-s2-r5") } }
                                td { "(-7761.4217, -1659.1476) m/s" }
                                td { "lambert_universal_variable" }
                            }
                            tr {
                                td { { t!("lb-s2-r6") } }
                                td { "7832065 m, e 0.1899422" }
                                td { "vis-viva and the conic" }
                            }
                            tr {
                                td { { t!("lb-s2-r7") } }
                                td { "14.286 m" }
                                td { "1.8e-3 s times 7936.7775 m/s" }
                            }
                        }
                    }
                }

                p { class: "p-muted", { t!("lb-s2-p2") } }
                p { class: "p-muted", { t!("lb-s2-p3") } }
                p { class: "p-muted", { t!("lb-s2-p4") } }
            }

            // ── 3. The formula-layer solve ─────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("lb-s3-title") } }
                p { class: "p-lead", { t!("lb-s3-p1") } }
                p { class: "p-muted", { t!("lb-s3-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(LB_PLAN_RUST) } } }
                }
                p { class: "p-muted", { t!("lb-s3-p3") } }
                p { class: "p-muted", { t!("lb-s3-p4") } }
            }

            // ── 4. The burn and the miss, three hosts ──────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("lb-s4-title") } }
                p { class: "p-lead", { t!("lb-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(LB_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(LB_MAIN_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(LB_MAIN_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(LB_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("lb-s4-p2") } }
                p { class: "p-muted", { t!("lb-s4-p3") } }
                p { class: "p-muted", { t!("lb-s4-p4") } }
                div { class: "callout-note",
                    p { { t!("lb-s4-note") } }
                }
            }

            // ── 5. Pitfalls ────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("lb-s5-title") } }
                ul { class: "ul-plain",
                    li { { t!("lb-s5-li-1") } }
                    li { { t!("lb-s5-li-2") } }
                    li { { t!("lb-s5-li-3") } }
                    li { { t!("lb-s5-li-4") } }
                    li { { t!("lb-s5-li-5") } }
                    li { { t!("lb-s5-li-6") } }
                    li { { t!("lb-s5-li-7") } }
                }
            }

        }
    }
}
