use dioxus::prelude::*;
use dioxus_i18n::t;

// The code stays in module-level constants, never in an `rsx!` literal: a
// literal inside `rsx!` is parsed as a format string, so a brace in C would
// start an interpolation. Interpolating the constant renders it verbatim.

const RE_S2_C1: &str = r##"/* ⟦在 (0, R_E + 400 km, 0) 处顺行沿 -x，因此逆行是 +x。|Prograde at (0, R_E + 400 km, 0) runs along -x, so retrograde is +x.⟧ */
struct Vec3 retro = { 1.0, 0.0, 0.0 };
double m_plan = 0.0;
struct Vec3 dv = { 0.0, 0.0, 0.0 };

/* ⟦规划侧对应：以 18.2 kg/s 点火 12 s，只返回质量和 delta-v，不涉及物体。|Planning twin: a 12 s burn at 18.2 kg/s returns mass and delta-v, no body.⟧ */
if (cosmos_rocket_burn_step(m, M_DRY, ISP, 18.2, retro, 12.0, &m_plan, &dv) != 0)
    return 1;                    /* ⟦m_plan = 5 982.0 kg, dv = (105.3, 0, 0) m/s|m_plan = 5 982.0 kg, dv = (105.3, 0, 0) m/s⟧ */

/* ⟦应用侧对应：同一段点火分成 24 步、每步 0.5 s，写入物体。|Applied twin: the same burn in 24 steps of 0.5 s, written onto the body.⟧
   ⟦各次之间不推进世界：12 s 的弧段作为一个冲量分 24|No world step between them: the 12 s arc is applied as one impulse in 24⟧
   ⟦质量块完成。若要让其成为有限时长点火，可在其间插入 cosmos_world_step。|mass chunks. Interleave cosmos_world_step to fly it as a finite burn.⟧ */
for (int i = 0; i < 24; i++)
    if (cosmos_apply_body_burn(world, body, M_DRY, ISP, 18.2, retro, DT, &m) != 0)
        return 1;"##;

const RE_S3_C2: &str = r##"/* ⟦一个世界，地球为中心天体，强制使用地球剖面。|One world, Earth as the central body, the terrestrial profile forced.⟧ */
struct CosmosWorld *world = cosmos_world_create(DT, 8, 1, 1, 1, 0.0);
cosmos_world_set_central_body(world, 3);          /* ⟦3 = 地球：基准|3 = Earth: the datum⟧ */
cosmos_world_set_atmosphere_model(world, COSMOS_ATMOSPHERE_EARTH);

/* ⟦用 Cd 和面积，而不是 beta：阻力路径会计算密度和力。|Cd and area, not beta: the drag path evaluates the density and the force.⟧ */
uint64_t body = cosmos_world_insert_body(world,
    cosmos_satellite_builder(M_DRY + M_PROP, 0.0, R_E + 400000.0, 0.0,
                             -7668.6, 0.0, 0.0, R_NOSE));
cosmos_world_set_perturbation(world, body, CD, AREA, 1,
                              0.0, 0.0, 0, 0.0, 0.0, 0.0, 0, 0.0, 0.0, 0);

/* ⟦阻力路径将读取的密度，为上面的表格采样一次。|The density the drag path will read, sampled once for the table above.⟧ */
double rho = 0.0;
struct Bool ok = space_standard_atmosphere_density(400000.0, &rho);
if (!ok._0) return 1;             /* ⟦低于 -5 000 m 或非有限值：rho 不变|below -5 000 m or non-finite: rho untouched⟧ */"##;

const RE_S4_C3: &str = r##"/* ⟦观测行：基准面、共转大气、q 和热流。|The watch line: the datum, the co-rotating air, q and the flux.⟧ */
struct Vec3 p, v, wind, rel;
cosmos_body_translation_out(world, body, &p);
cosmos_body_linvel_out(world, body, &v);

double alt = sqrt(p.x * p.x + p.y * p.y + p.z * p.z) - R_E;
wind.x = -OMEGA * p.y;            /* ⟦大气随行星转动|the atmosphere turns with the planet⟧ */
wind.y =  OMEGA * p.x;
wind.z =  0.0;
rel.x = v.x - wind.x;
rel.y = v.y - wind.y;
rel.z = v.z - wind.z;

double v_rel = sqrt(rel.x * rel.x + rel.y * rel.y + rel.z * rel.z);
space_standard_atmosphere_density(alt, &rho);   /* ⟦阻力路径自己的模型|the drag path's own model⟧ */
double q    = 0.5 * rho * v_rel * v_rel;                            /* ⟦Pa|Pa⟧ */
double flux = 1.83e-4 * sqrt(rho / R_NOSE) * v_rel * v_rel * v_rel; /* ⟦W/m^2|W/m^2⟧ */"##;

const RE_S5_C4: &str = r##"/* ⟦悬停撞击：a = v^2/(2h) + g0，使飞行器保持在 v^2 = 2 a h，|Hover-slam: a = v^2/(2h) + g0 keeps the vehicle on v^2 = 2 a h,⟧
   ⟦因此 h -> 0 与 v -> 0 同步，无论下降途中阻力做了什么。|so h -> 0 and v -> 0 together, whatever the drag did on the way down.⟧ */
if (alt < LAND_H && alt > 0.1 && speed > 0.05) {
    double a_req = speed * speed / (2.0 * alt) + G0;   /* ⟦24.5 m/s^2，在 200 m 处|24.5 m/s^2 at 200 m⟧ */
    double mdot  = m * a_req / (ISP * G0);             /* ⟦49.8 kg/s，5 982.0 kg 时|49.8 kg/s at 5 982.0 kg⟧ */
    struct Vec3 up = { -v.x / speed, -v.y / speed, -v.z / speed };
    cosmos_apply_body_burn(world, body, M_DRY, ISP, mdot, up, DT, &m);
}"##;

const RE_S6_C5: &str = r##"/* ⟦reentry.c - 仅通过 C ABI 让一个返回舱从 400 km 轨道到静止。|reentry.c - one capsule from a 400 km orbit to rest, on the C ABI alone.⟧
   ⟦构建：cc reentry.c -lm -l:libmps.so   （mps-jni / mps-ffm cdylib）|Build: cc reentry.c -lm -l:libmps.so   (the mps-jni / mps-ffm cdylib)⟧ */
#include "rigid_body.h"
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU       3.986004415e14  /* ⟦m^3/s^2，EARTH_GM：表格的起点|m^3/s^2, EARTH_GM: where the table starts⟧ */
#define R_E      6.3781363e6     /* ⟦m，EARTH_EQ_RADIUS = 高度基准|m, EARTH_EQ_RADIUS = the altitude datum⟧ */
#define OMEGA    7.292115e-5     /* ⟦rad/s，EARTH_ROTATION_RATE|rad/s, EARTH_ROTATION_RATE⟧ */
#define G0       9.80665
#define DT       0.5             /* ⟦s|s⟧ */
#define M_DRY    5000.0          /* ⟦kg|kg⟧ */
#define M_PROP   1200.0          /* ⟦kg|kg⟧ */
#define CD       1.3
#define AREA     12.5664         /* ⟦m^2 = pi * 2^2：直径 4 m 的返回舱|m^2 = pi * 2^2: a 4 m capsule⟧ */
#define R_NOSE   2.0             /* ⟦m|m⟧ */
#define ISP      300.0           /* ⟦s|s⟧ */
#define MDOT_DEO 18.2            /* ⟦kg/s 持续 12 s：218 kg，105.3 m/s|kg/s for 12 s: 218 kg, 105.3 m/s⟧ */
#define LAND_H   200.0           /* ⟦m，着陆点火触发高度|m, the landing-burn trigger⟧ */

int main(void) {
    double m = M_DRY + M_PROP;            /* ⟦6 200.0 kg|6 200.0 kg⟧ */
    double t = 0.0, alt = 0.0, rho = 0.0;
    double speed = 0.0, v_rel = 0.0;
    struct Vec3 p, v, wind, rel;
    int n = 0;

    /* ⟦1. 世界：地球引力场、1976 年美国标准大气、0.5 s。|1. The world: Earth's field, the US Standard Atmosphere 1976, 0.5 s.⟧ */
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 1, 1, 1, 0.0);
    if (world == NULL) return 1;
    cosmos_world_set_central_body(world, 3);             /* ⟦3 = 地球|3 = Earth⟧ */
    cosmos_world_set_atmosphere_model(world, COSMOS_ATMOSPHERE_EARTH);

    /* ⟦2. 返回舱：400 km 圆轨道，在 (0, R_E+400 km, 0) 处沿 -x 顺行。|2. The capsule: 400 km circular, prograde along -x at (0, R_E+400 km, 0).⟧ */
    uint64_t body = cosmos_world_insert_body(world,
        cosmos_satellite_builder(m, 0.0, R_E + 400000.0, 0.0,
                                 -7668.6, 0.0, 0.0, R_NOSE));
    if (body == 0) return 1;

    /* ⟦3. 阻力：Cd 和面积；世界以基准面测量高度。|3. Drag: Cd and area; the world measures the altitude against the datum.⟧ */
    cosmos_world_set_perturbation(world, body, CD, AREA, 1,
                                  0.0, 0.0, 0, 0.0, 0.0, 0.0, 0, 0.0, 0.0, 0);

    /* ⟦4. 离轨点火：24 步、每步 0.5 s、18.2 kg/s，一次冲量。|4. The deorbit burn: 24 steps of 0.5 s at 18.2 kg/s, one impulse.⟧ */
    struct Vec3 retro = { 1.0, 0.0, 0.0 };
    for (int i = 0; i < 24; i++)
        if (cosmos_apply_body_burn(world, body, M_DRY, ISP, MDOT_DEO, retro, DT, &m) != 0)
            return 1;
    printf("entry mass %.1f kg, beta %.1f kg/m^2\n", m, m / (CD * AREA));

    /* ⟦5. 下降：读取、观测、着陆、步进。|5. Descent: read, watch, land, step.⟧ */
    printf("      t        alt        rho        q     flux    v_rel\n");
    printf("      s         km     kg/m^3      kPa  MW/m^2      m/s\n");
    for (;;) {
        if (cosmos_body_translation_out(world, body, &p) != 1) return 1;
        if (cosmos_body_linvel_out(world, body, &v) != 1) return 1;

        alt   = sqrt(p.x * p.x + p.y * p.y + p.z * p.z) - R_E;
        speed = sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        wind.x = -OMEGA * p.y;
        wind.y =  OMEGA * p.x;
        wind.z =  0.0;
        rel.x = v.x - wind.x;
        rel.y = v.y - wind.y;
        rel.z = v.z - wind.z;
        v_rel = sqrt(rel.x * rel.x + rel.y * rel.y + rel.z * rel.z);

        if (alt <= 0.0 || t > 4000.0) break;

        space_standard_atmosphere_density(alt, &rho);
        double q    = 0.5 * rho * v_rel * v_rel;
        double flux = 1.83e-4 * sqrt(rho / R_NOSE) * v_rel * v_rel * v_rel;

        if (++n % 60 == 0 || alt < LAND_H)
            printf("%7.0f %10.1f %10.3e %9.3f %7.3f %8.1f\n",
                   t, alt / 1000.0, rho, q / 1000.0, flux / 1.0e6, v_rel);

        if (alt < LAND_H && alt > 0.1 && speed > 0.05) {
            double a_req = speed * speed / (2.0 * alt) + G0;  /* ⟦悬停撞击|hover-slam⟧ */
            double mdot  = m * a_req / (ISP * G0);            /* ⟦推力 / 排气|thrust / exhaust⟧ */
            struct Vec3 up = { -v.x / speed, -v.y / speed, -v.z / speed };
            if (cosmos_apply_body_burn(world, body, M_DRY, ISP, mdot, up, DT, &m) != 0)
                return 1;
        }

        int32_t rc = cosmos_world_step(world, DT);  /* ⟦500 = Stepped(0.5 s)|500 = Stepped(0.5 s)⟧ */
        if (rc < -1) return 1;                      /* ⟦-2..-4 = 跳过|-2..-4 = skipped⟧ */
        t += DT;
    }

    printf("landed: t %.1f s, altitude %.2f m, speed %.2f m/s, mass %.1f kg\n",
           t, alt, speed, m);
    cosmos_world_destroy(world);
    return 0;
}"##;

// Java 22 FFM: the same descent, each cosmos entry looked up by its C symbol.
const RE_S6_C5_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** ⟦一个返回舱从 400 km 轨道到静止，没有绑定层。|One capsule from a 400 km orbit to rest, with no binding layer.⟧ */
public final class ReentryFfm {
    private static final double MU    = 3.986004415e14;
    private static final double R_E   = 6.3781363e6;
    private static final double OMEGA = 7.292115e-5;
    private static final double G0    = 9.80665;
    private static final double DT    = 0.5;
    private static final double M_DRY = 5000.0;
    private static final double M_PROP = 1200.0;
    private static final double CD    = 1.3;
    private static final double AREA  = 12.5664;
    private static final double R_NOSE = 2.0;
    private static final double ISP   = 300.0;
    private static final double MDOT_DEO = 18.2;
    private static final double LAND_H = 200.0;

    private static final Linker LINKER = Linker.nativeLinker();
    private static final MemoryLayout VEC3 = MemoryLayout.structLayout(
            JAVA_DOUBLE.withName("x"), JAVA_DOUBLE.withName("y"), JAVA_DOUBLE.withName("z"));

    private static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    private static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(JAVA_DOUBLE, 0, x);
        v.set(JAVA_DOUBLE, 8, y);
        v.set(JAVA_DOUBLE, 16, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle setCentral = fn(lib, "cosmos_world_set_central_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle setAtmosphere = fn(lib, "cosmos_world_set_atmosphere_model",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle satellite = fn(lib, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle insertBody = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle setPerturbation = fn(lib, "cosmos_world_set_perturbation",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_INT,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_INT));
            // ⟦struct Vec3 按值传递：方向是一个 24 字节的组。|struct Vec3 travels by value: the direction is a 24-byte group.⟧
            MethodHandle burn = fn(lib, "cosmos_apply_body_burn",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, VEC3, JAVA_DOUBLE, ADDRESS));
            MethodHandle translationOut = fn(lib, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle linvelOut = fn(lib, "cosmos_body_linvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle density = fn(lib, "space_standard_atmosphere_density",
                    FunctionDescriptor.of(JAVA_BYTE, JAVA_DOUBLE, ADDRESS));
            MethodHandle step = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));
            MethodHandle lastError = fn(lib, "last_error_code", FunctionDescriptor.of(JAVA_INT));
            MethodHandle destroy = fn(lib, "cosmos_world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));

            double m = M_DRY + M_PROP;
            double t = 0.0, alt = 0.0, rho = 0.0, speed = 0.0, vRel = 0.0;
            int n = 0;

            // ⟦1. 世界：地球引力场、1976 年美国标准大气、0.5 s。|1. The world: Earth's field, the US Standard Atmosphere 1976, 0.5 s.⟧
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(
                    DT, 8, 1, 1, 1, 0.0);
            if (world.address() == 0) throw new IllegalStateException("world");
            if ((byte) setCentral.invokeExact(world, 3) == 0)
                throw new IllegalStateException("no Earth");
            if ((byte) setAtmosphere.invokeExact(world, 0) == 0)   // ⟦COSMOS_ATMOSPHERE_EARTH|COSMOS_ATMOSPHERE_EARTH⟧
                throw new IllegalStateException("atmosphere");

            // ⟦2. 返回舱：400 km 圆轨道，在 (0, R_E+400 km, 0) 处沿 -x 顺行。|2. The capsule: 400 km circular, prograde along -x at (0, R_E+400 km, 0).⟧
            long body = (long) insertBody.invokeExact(world,
                    (MemorySegment) satellite.invokeExact(m, 0.0, R_E + 400000.0, 0.0,
                            -7668.6, 0.0, 0.0, R_NOSE));
            if (body == 0L) throw new IllegalStateException("insert");

            // ⟦3. 阻力：Cd 和面积；世界以基准面测量高度。|3. Drag: Cd and area; the world measures the altitude against the datum.⟧
            if ((byte) setPerturbation.invokeExact(world, body,
                    CD, AREA, 1, 0.0, 0.0, 0, 0.0, 0.0, 0.0, 0, 0.0, 0.0, 0) == 0)
                throw new IllegalStateException("perturbation");

            // ⟦4. 离轨点火：24 步、每步 0.5 s、18.2 kg/s，一次冲量。|4. The deorbit burn: 24 steps of 0.5 s at 18.2 kg/s, one impulse.⟧
            MemorySegment retro = vec(arena, 1.0, 0.0, 0.0);
            MemorySegment massOut = arena.allocate(8);
            for (int i = 0; i < 24; i++) {
                if ((int) burn.invokeExact(world, body, M_DRY, ISP, MDOT_DEO,
                        retro, DT, massOut) != 0)
                    throw new IllegalStateException("deorbit burn");
                m = massOut.get(JAVA_DOUBLE, 0);
            }
            System.out.printf("entry mass %.1f kg, beta %.1f kg/m^2%n", m, m / (CD * AREA));

            // ⟦5. 下降：读取、观测、着陆、步进。|5. Descent: read, watch, land, step.⟧
            MemorySegment p = arena.allocate(24, 8);
            MemorySegment v = arena.allocate(24, 8);
            MemorySegment rhoOut = arena.allocate(8);
            System.out.println("      t        alt        rho        q     flux    v_rel");
            System.out.println("      s         km     kg/m^3      kPa  MW/m^2      m/s");
            while (true) {
                if ((int) translationOut.invokeExact(world, body, p) != 1)
                    throw new IllegalStateException("translation");
                if ((int) linvelOut.invokeExact(world, body, v) != 1)
                    throw new IllegalStateException("velocity");

                double px = p.get(JAVA_DOUBLE, 0);
                double py = p.get(JAVA_DOUBLE, 8);
                double pz = p.get(JAVA_DOUBLE, 16);
                double vx = v.get(JAVA_DOUBLE, 0);
                double vy = v.get(JAVA_DOUBLE, 8);
                double vz = v.get(JAVA_DOUBLE, 16);

                alt = Math.sqrt(px * px + py * py + pz * pz) - R_E;
                speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
                double wx = -OMEGA * py;
                double wy = OMEGA * px;
                double relX = vx - wx, relY = vy - wy, relZ = vz;
                vRel = Math.sqrt(relX * relX + relY * relY + relZ * relZ);

                if (alt <= 0.0 || t > 4000.0) break;

                // ⟦struct Bool 是一个字节；被拒绝的高度会使 rho 保持不变。|struct Bool is one byte; a refused altitude leaves rho untouched.⟧
                if ((byte) density.invokeExact(alt, rhoOut) != 0)
                    rho = rhoOut.get(JAVA_DOUBLE, 0);
                double q = 0.5 * rho * vRel * vRel;
                double flux = 1.83e-4 * Math.sqrt(rho / R_NOSE) * vRel * vRel * vRel;

                if (++n % 60 == 0 || alt < LAND_H)
                    System.out.printf("%7.0f %10.1f %10.3e %9.3f %7.3f %8.1f%n",
                            t, alt / 1000.0, rho, q / 1000.0, flux / 1.0e6, vRel);

                if (alt < LAND_H && alt > 0.1 && speed > 0.05) {
                    double aReq = speed * speed / (2.0 * alt) + G0;   // ⟦悬停撞击|hover-slam⟧
                    double mdot = m * aReq / (ISP * G0);
                    MemorySegment up = vec(arena, -vx / speed, -vy / speed, -vz / speed);
                    if ((int) burn.invokeExact(world, body, M_DRY, ISP, mdot,
                            up, DT, massOut) != 0)
                        throw new IllegalStateException("landing burn");
                    m = massOut.get(JAVA_DOUBLE, 0);
                }

                int rc = (int) step.invokeExact(world, DT);   // ⟦500 = Stepped(0.5 s)|500 = Stepped(0.5 s)⟧
                if (rc < -1) throw new IllegalStateException("step " + rc
                        + " (" + (int) lastError.invokeExact() + ")");
                t += DT;
            }

            System.out.printf("landed: t %.1f s, altitude %.2f m, speed %.2f m/s, mass %.1f kg%n",
                    t, alt, speed, m);
            destroy.invokeExact(world);
        }
    }
}"##;

const RE_S6_C5_RUST: &str = r##"// ⟦reentry.rs -- 在已发布 C ABI 上的同一次下降：`#[repr(C)]` Vec3/Bool|reentry.rs -- the same descent on the published C ABI: `#[repr(C)]` Vec3/Bool⟧
// ⟦以及来自 rigid_body.h 和 cosmos.h 的 `unsafe extern "C"` 声明。|mirrors and `unsafe extern "C"` declarations from rigid_body.h and cosmos.h.⟧
use std::ffi::{c_char, c_void, CStr};

const R_E: f64 = 6.3781363e6;      // ⟦m，EARTH_EQ_RADIUS = 高度基准|m, EARTH_EQ_RADIUS = the altitude datum⟧
const OMEGA: f64 = 7.292115e-5;    // ⟦rad/s，EARTH_ROTATION_RATE|rad/s, EARTH_ROTATION_RATE⟧
const G0: f64 = 9.80665;
const DT: f64 = 0.5;               // ⟦s|s⟧
const M_DRY: f64 = 5_000.0;        // ⟦kg|kg⟧
const M_PROP: f64 = 1_200.0;       // ⟦kg|kg⟧
const CD: f64 = 1.3;
const AREA: f64 = 12.5664;         // ⟦m^2 = pi * 2^2：直径 4 m 的返回舱|m^2 = pi * 2^2: a 4 m capsule⟧
const R_NOSE: f64 = 2.0;           // ⟦m|m⟧
const ISP: f64 = 300.0;            // ⟦s|s⟧
const MDOT_DEO: f64 = 18.2;        // ⟦kg/s 持续 12 s：218 kg，105.3 m/s|kg/s for 12 s: 218 kg, 105.3 m/s⟧
const LAND_H: f64 = 200.0;         // ⟦m，着陆点火触发高度|m, the landing-burn trigger⟧
const COSMOS_ATMOSPHERE_EARTH: i32 = 0;

/// ⟦struct Vec3 { double x, y, z; }|struct Vec3 { double x, y, z; }⟧
#[repr(C)]
#[derive(Clone, Copy)]
struct Vec3 { x: f64, y: f64, z: f64 }

/// ⟦struct Bool { uint8_t _0; } -- 一个字节，按值传入和返回。|struct Bool { uint8_t _0; } -- one byte, passed and returned by value.⟧
#[repr(C)]
struct Bool { _0: u8 }

unsafe extern "C" {
    fn cosmos_world_create(
        dt: f64,
        solver_iterations: u32,
        ccd_substeps: u32,
        orbit_integration: u32,
        verlet_substeps: u32,
        n_body_softening_sq: f64,
    ) -> *mut c_void;
    fn cosmos_world_destroy(world: *mut c_void);
    fn cosmos_world_set_central_body(world: *mut c_void, id: i32) -> u8;
    fn cosmos_world_set_atmosphere_model(world: *mut c_void, model: i32) -> u8;

    fn cosmos_satellite_builder(
        mass: f64,
        px: f64,
        py: f64,
        pz: f64,
        vx: f64,
        vy: f64,
        vz: f64,
        radius: f64,
    ) -> *mut c_void;
    fn cosmos_world_insert_body(world: *mut c_void, builder: *mut c_void) -> u64;
    fn cosmos_world_set_perturbation(
        world: *mut c_void,
        body: u64,
        drag_coefficient: f64,
        area: f64,
        enable_drag: i32,
        reflectivity: f64,
        optical_area: f64,
        enable_solar: i32,
        solar_wind_proton_density: f64,
        solar_wind_speed: f64,
        solar_wind_area: f64,
        enable_solar_wind: i32,
        friction_background_density: f64,
        friction_coulomb_log: f64,
        enable_dynamical_friction: i32,
    ) -> u8;
    // ⟦struct Vec3 按值传递：方向是一个 24 字节的组。|struct Vec3 travels by value: the direction is a 24-byte group.⟧
    fn cosmos_apply_body_burn(
        world: *mut c_void,
        body: u64,
        dry_mass: f64,
        isp: f64,
        mass_flow: f64,
        direction: Vec3,
        dt: f64,
        out_mass: *mut f64,
    ) -> u32;
    fn cosmos_body_translation_out(world: *const c_void, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_body_linvel_out(world: *const c_void, body: u64, out: *mut Vec3) -> i32;
    fn space_standard_atmosphere_density(altitude_m: f64, out: *mut f64) -> Bool;
    fn cosmos_world_step(world: *mut c_void, dt: f64) -> i32;

    fn last_error_code() -> u32;
    fn last_error_message() -> *const c_char;
}

/// ⟦cosmos ABI 通过线程局部错误槽报告失败。|The cosmos ABI reports failure through the thread-local error slot.⟧
fn fail(context: &str) -> ! {
    let code = unsafe { last_error_code() };
    let message = unsafe { CStr::from_ptr(last_error_message()) };
    panic!("{context}: {} (code {code})", message.to_string_lossy());
}

fn main() {
    unsafe {
        let mut m = M_DRY + M_PROP;   // ⟦6 200.0 kg|6 200.0 kg⟧
        let mut t = 0.0f64;
        let mut alt = 0.0f64;
        let mut rho = 0.0f64;
        let mut speed = 0.0f64;
        let mut v_rel = 0.0f64;
        let mut n = 0u64;
        let mut p = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
        let mut v = Vec3 { x: 0.0, y: 0.0, z: 0.0 };

        // ⟦1. 世界：地球引力场、1976 年美国标准大气、0.5 s。|1. The world: Earth's field, the US Standard Atmosphere 1976, 0.5 s.⟧
        let world = cosmos_world_create(DT, 8, 1, 1, 1, 0.0);
        if world.is_null() {
            fail("cosmos_world_create");
        }
        if cosmos_world_set_central_body(world, 3) == 0 {
            fail("central body"); // ⟦3 = 地球|3 = Earth⟧
        }
        if cosmos_world_set_atmosphere_model(world, COSMOS_ATMOSPHERE_EARTH) == 0 {
            fail("atmosphere");
        }

        // ⟦2. 返回舱：400 km 圆轨道，在 (0, R_E+400 km, 0) 处沿 -x 顺行。|2. The capsule: 400 km circular, prograde along -x at (0, R_E+400 km, 0).⟧
        let body = cosmos_world_insert_body(
            world,
            cosmos_satellite_builder(m, 0.0, R_E + 400_000.0, 0.0, -7_668.6, 0.0, 0.0, R_NOSE),
        );
        if body == 0 {
            fail("insert");
        }

        // ⟦3. 阻力：Cd 和面积；世界以基准面测量高度。|3. Drag: Cd and area; the world measures the altitude against the datum.⟧
        if cosmos_world_set_perturbation(
            world, body, CD, AREA, 1, 0.0, 0.0, 0, 0.0, 0.0, 0.0, 0, 0.0, 0.0, 0,
        ) == 0
        {
            fail("perturbation");
        }

        // ⟦4. 离轨点火：24 步、每步 0.5 s、18.2 kg/s，一次冲量。|4. The deorbit burn: 24 steps of 0.5 s at 18.2 kg/s, one impulse.⟧
        let retro = Vec3 { x: 1.0, y: 0.0, z: 0.0 };
        for _ in 0..24 {
            if cosmos_apply_body_burn(world, body, M_DRY, ISP, MDOT_DEO, retro, DT, &mut m) != 0 {
                fail("deorbit burn");
            }
        }
        println!("entry mass {m:.1} kg, beta {:.1} kg/m^2", m / (CD * AREA));

        // ⟦5. 下降：读取、观测、着陆、步进。|5. Descent: read, watch, land, step.⟧
        println!("      t        alt        rho        q     flux    v_rel");
        println!("      s         km     kg/m^3      kPa  MW/m^2      m/s");
        loop {
            if cosmos_body_translation_out(world, body, &mut p) != 1 {
                fail("translation");
            }
            if cosmos_body_linvel_out(world, body, &mut v) != 1 {
                fail("velocity");
            }

            alt = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt() - R_E;
            speed = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
            let wx = -OMEGA * p.y;           // ⟦大气随行星转动|the atmosphere turns with the planet⟧
            let wy = OMEGA * p.x;
            let rel_x = v.x - wx;
            let rel_y = v.y - wy;
            let rel_z = v.z;
            v_rel = (rel_x * rel_x + rel_y * rel_y + rel_z * rel_z).sqrt();

            if alt <= 0.0 || t > 4000.0 {
                break;
            }

            // ⟦struct Bool 是一个字节；被拒绝的高度会使 rho 保持不变。|struct Bool is one byte; a refused altitude leaves rho untouched.⟧
            let mut sampled = rho;
            if space_standard_atmosphere_density(alt, &mut sampled)._0 != 0 {
                rho = sampled;
            }
            let q = 0.5 * rho * v_rel * v_rel;
            let flux = 1.83e-4 * (rho / R_NOSE).sqrt() * v_rel * v_rel * v_rel;

            n += 1;
            if n % 60 == 0 || alt < LAND_H {
                println!(
                    "{t:7.0} {:10.1} {:10.3e} {:9.3} {:7.3} {v_rel:8.1}",
                    alt / 1000.0,
                    rho,
                    q / 1000.0,
                    flux / 1.0e6
                );
            }

            if alt < LAND_H && alt > 0.1 && speed > 0.05 {
                let a_req = speed * speed / (2.0 * alt) + G0; // ⟦悬停撞击|hover-slam⟧
                let mdot = m * a_req / (ISP * G0);
                let up = Vec3 { x: -v.x / speed, y: -v.y / speed, z: -v.z / speed };
                if cosmos_apply_body_burn(world, body, M_DRY, ISP, mdot, up, DT, &mut m) != 0 {
                    fail("landing burn");
                }
            }

            let rc = cosmos_world_step(world, DT); // ⟦500 = Stepped(0.5 s)|500 = Stepped(0.5 s)⟧
            if rc < -1 {
                fail("step"); // ⟦-2..-4 = 跳过|-2..-4 = skipped⟧
            }
            t += DT;
        }

        println!(
            "landed: t {t:.1} s, altitude {alt:.2} m, speed {speed:.2} m/s, mass {m:.1} kg"
        );
        cosmos_world_destroy(world);
    }
}"##;

/// A capsule re-enters from a 400 km orbit and lands — the whole descent on the
/// published C ABI.
///
/// Prose lives in `i18n/locales/*.ftl` (`re-*`); every C name below is the
/// generated header's (`rigid_body.h`, `cosmos.h`) and every constant is the
/// engine's (`EARTH_GM`, `EARTH_EQ_RADIUS`, `EARTH_ROTATION_RATE`).
pub fn ReentryTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-reentry", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("re-tag") } }
                h1 { class: "page-title", { t!("re-title") } }
                p { class: "page-desc", { t!("re-desc") } }
            }
            div { class: "page-index", "T·22" }
        }

            // ── 1. What this page does ─────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("re-s1-p1") } }
            }

            // ── 2. The orbit and the retro burn ────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("re-s2-title") } }
                p { class: "p-lead", { t!("re-s2-p1") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("re-s2-t1-h1") } }
                            th { { t!("re-s2-t1-h2") } }
                            th { { t!("re-s2-t1-h3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("re-s2-t1-r1c1") } }
                                td { { t!("re-s2-t1-r1c2") } }
                                td { { t!("re-s2-t1-r1c3") } }
                            }
                            tr {
                                td { { t!("re-s2-t1-r2c1") } }
                                td { { t!("re-s2-t1-r2c2") } }
                                td { { t!("re-s2-t1-r2c3") } }
                            }
                            tr {
                                td { { t!("re-s2-t1-r3c1") } }
                                td { { t!("re-s2-t1-r3c2") } }
                                td { { t!("re-s2-t1-r3c3") } }
                            }
                            tr {
                                td { { t!("re-s2-t1-r4c1") } }
                                td { { t!("re-s2-t1-r4c2") } }
                                td { { t!("re-s2-t1-r4c3") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("re-s2-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RE_S2_C1) } } }
                }
                p { class: "p-muted", { t!("re-s2-p3") } }
            }

            // ── 3. Density: table up high, layer chain down low ────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("re-s3-title") } }
                p { class: "p-lead", { t!("re-s3-p1") } }
                p { class: "p-muted", { t!("re-s3-p2") } }
                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("re-s3-t1-h1") } }
                            th { { t!("re-s3-t1-h2") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("re-s3-t1-r1c1") } }
                                td { { t!("re-s3-t1-r1c2") } }
                            }
                            tr {
                                td { { t!("re-s3-t1-r2c1") } }
                                td { { t!("re-s3-t1-r2c2") } }
                            }
                            tr {
                                td { { t!("re-s3-t1-r3c1") } }
                                td { { t!("re-s3-t1-r3c2") } }
                            }
                            tr {
                                td { { t!("re-s3-t1-r4c1") } }
                                td { { t!("re-s3-t1-r4c2") } }
                            }
                            tr {
                                td { { t!("re-s3-t1-r5c1") } }
                                td { { t!("re-s3-t1-r5c2") } }
                            }
                        }
                    }
                }
                p { class: "p-muted", { t!("re-s3-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RE_S3_C2) } } }
                }
                p { class: "p-muted", { t!("re-s3-p4") } }
            }

            // ── 4. Drag, dynamic pressure, heating proxy ───────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("re-s4-title") } }
                p { class: "p-lead", { t!("re-s4-p1") } }
                p { class: "p-muted", { t!("re-s4-p2") } }
                p { class: "p-muted", { t!("re-s4-p3") } }
                p { class: "p-muted", { t!("re-s4-p4") } }
                p { class: "p-muted", { t!("re-s4-p5") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RE_S4_C3) } } }
                }
                p { class: "p-muted", { t!("re-s4-p6") } }
            }

            // ── 5. The landing burn ────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("re-s5-title") } }
                p { class: "p-lead", { t!("re-s5-p1") } }
                p { class: "p-muted", { t!("re-s5-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RE_S5_C4) } } }
                }
                p { class: "p-muted", { t!("re-s5-p3") } }
            }

            // ── 6. The complete descent program ────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("re-s6-title") } }
                p { class: "p-lead", { t!("re-s6-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(RE_S6_C5) } } }
                    // No JNI frame: cosmos_apply_body_burn and space_standard_atmosphere_density have no MPSNative entry.
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(RE_S6_C5_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(RE_S6_C5_RUST) } } }
                }
                p { class: "p-muted", { t!("re-s6-p2") } }
            }

        }
    }
}
