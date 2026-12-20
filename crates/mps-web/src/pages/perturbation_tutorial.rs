use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets are C against cosmos.h and live in module-level constants: a
// literal inside `rsx!` is parsed as a format string, so every brace in C would
// start an interpolation. Interpolating the constant as an expression renders
// the text verbatim.

const PT_WORLD_C: &str = r##"// ⟦每个阶数一个世界：dt 10 s、8 次求解迭代、无 CCD、模式 2 = Yoshida4、|One world per degree: dt 10 s, 8 solver iterations, no CCD, mode 2 = Yoshida4,⟧
// ⟦一个子步，无 n 体软化。|one substep, no n-body softening.⟧
struct CosmosWorld *w = cosmos_world_create(DT_STEP, 8, 0, 2, 1, 0.0);
if (w == NULL) return 1;

// ⟦两次设置地球：中心天体（阻力和诊断参考）以及引力场。|Earth twice: the central body (drag and diagnostic reference) and the field.⟧
if (!cosmos_world_set_central_body(w, 3)) return fail(w);
// ⟦阶数是请求：引力场将其限制在地球自身的 max_degree，即 8。|The degree is a request: the field caps it at Earth's own max_degree, 8.⟧
if (cosmos_world_add_celestial(w, 3, (uint32_t)degree) < 0) return fail(w);

// ⟦探测器从近心点出发，速度为该 2.0e7 m 轨道的活力公式速度。|The probe starts at periapsis, at the vis-viva speed of a 2.0e7 m orbit.⟧
double rp = A_ORBIT * (1.0 - E_ORBIT);
double vp = sqrt(MU_EARTH * (2.0 / rp - 1.0 / A_ORBIT));
uint64_t probe = cosmos_world_insert_body(w, cosmos_satellite_builder(
        PROBE_KG, rp, 0.0, 0.0, 0.0, vp * cos(INC_RAD), vp * sin(INC_RAD), 10.0));
if (probe == 0) return fail(w);"##;

const PT_THIRD_C: &str = r##"// ⟦月球：其自身轨道上的动态物体，然后成为点源。|The Moon: a dynamic body on its own orbit, then a point source.⟧
// ⟦add_n_body 接收一个已插入的物体，以及以 kg 为单位的质量。|add_n_body takes a body that is already inserted, plus the mass in kg.⟧
double m_moon = MU_MOON / G_SI;
uint64_t moon = cosmos_world_insert_body(w, cosmos_satellite_builder(
        m_moon, MOON_A, 0.0, 0.0, 0.0, sqrt(MU_EARTH / MOON_A), 0.0, MOON_R));
if (moon == 0) return fail(w);
if (!cosmos_world_add_n_body(w, moon, m_moon)) return fail(w);

// ⟦太阳：固定在 +x 上的 1 AU 处，一次调用完成插入和注册。|The Sun: fixed at 1 AU on +x, inserted and registered in one call.⟧
double m_sun = MU_SUN / G_SI;
if (cosmos_world_insert_body_as_gravity_source(w,
        cosmos_fixed_body_builder(AU_M, 0.0, 0.0), m_sun) == 0) {
    return fail(w);
}"##;

const PT_ELEMENTS_C: &str = r##"// ⟦读回探测器，并从其状态重建轨道根数。|Read the probe back and rebuild the elements from its state.⟧
// ⟦1 = 成功，0 = 读取失败。|1 = ok, 0 = a read failed.⟧
static int measure(struct CosmosWorld *w, uint64_t probe, Orbit *o) {
    struct Vec3 p, v, ev;
    if (cosmos_body_translation_out(w, probe, &p) != 1) return 0;
    if (cosmos_body_linvel_out(w, probe, &v) != 1) return 0;
    // ⟦0 = ERR_OK。该向量指向近心点，其长度为 e。|0 = ERR_OK. The vector points at periapsis and its length is e.⟧
    if (cosmos_eccentricity_vector(p.x, p.y, p.z, v.x, v.y, v.z, MU_EARTH, &ev) != 0) return 0;

    double r  = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    double v2 = v.x * v.x + v.y * v.y + v.z * v.z;
    double hx = p.y * v.z - p.z * v.y;
    double hy = p.z * v.x - p.x * v.z;
    double hz = p.x * v.y - p.y * v.x;
    double h  = sqrt(hx * hx + hy * hy + hz * hz);
    double nm = sqrt(hx * hx + hy * hy);              // ⟦/z_hat x h/|/z_hat x h/⟧
    double e  = sqrt(ev.x * ev.x + ev.y * ev.y + ev.z * ev.z);

    o->a      = 1.0 / (2.0 / r - v2 / MU_EARTH);      // ⟦活力公式，解析|vis-viva, analytic⟧
    o->energy = 0.5 * v2 - MU_EARTH / r;              // ⟦比能，解析|specific energy, analytic⟧
    o->e      = e;
    double ci = hz / h;                               // ⟦acos 前先钳制|clamp before acos⟧
    if (ci > 1.0) ci = 1.0;
    if (ci < -1.0) ci = -1.0;
    o->inc    = acos(ci);
    o->raan   = atan2(hx, -hy);                       // ⟦交点线是 (-hy, hx, 0)|the node line is (-hy, hx, 0)⟧

    if (e > 1e-12 && nm > 1e-12) {
        // ⟦cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat|cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat⟧
        double nx = -hy / nm, ny = hx / nm;
        double ex = ev.x / e, ey = ev.y / e, ez = ev.z / e;
        double ux = hx / h, uy = hy / h, uz = hz / h;
        double sinw = (ny * ez) * ux + (-nx * ez) * uy + (nx * ey - ny * ex) * uz;
        double cosw = nx * ex + ny * ey;
        o->argp = atan2(sinw, cosw);
    } else {
        o->argp = 0.0;
    }
    return 1;
}"##;

const PT_RATES_C: &str = r##"// ⟦解析：mps-formula spaceflight::perturbation::sgp4_j2_secular_rates，|ANALYTIC: mps-formula spaceflight::perturbation::sgp4_j2_secular_rates,⟧
//   ⟦n        = sqrt(gm / a^3)                       (cosmos_mean_motion)|n        = sqrt(gm / a^3)                       (cosmos_mean_motion)⟧
//   ⟦p        = a (1 - e^2)|p        = a (1 - e^2)⟧
//   ⟦raan_dot = -1.5  J2 n (Re/p)^2 cos i|raan_dot = -1.5  J2 n (Re/p)^2 cos i⟧
//   ⟦argp_dot =  0.75 J2 n (Re/p)^2 (5 cos^2 i - 1)|argp_dot =  0.75 J2 n (Re/p)^2 (5 cos^2 i - 1)⟧
// ⟦同样的两行代码也以 space_sgp4_j2_secular_rates 发布在|The same two lines are published as space_sgp4_j2_secular_rates in⟧
// ⟦rigid_body.h；该头文件不能与 cosmos.h 共享翻译单元|rigid_body.h; that header cannot share a translation unit with cosmos.h⟧
// ⟦（两者都定义 struct Bool），所以写在这里。|(both define struct Bool), so they are written here.⟧
double n_mm = 0.0;
if (cosmos_mean_motion(MU_EARTH, A_ORBIT, &n_mm) != 0) return fail(w);  // ⟦0 = ERR_OK|0 = ERR_OK⟧

double pp   = A_ORBIT * (1.0 - E_ORBIT * E_ORBIT);
double j2f  = 1.5 * J2_EARTH * n_mm * pow(R_EQ / pp, 2.0);
double r_an = -j2f * cos(INC_RAD);
double w_an =  0.75 * J2_EARTH * n_mm * pow(R_EQ / pp, 2.0)
               * (5.0 * cos(INC_RAD) * cos(INC_RAD) - 1.0);"##;

const PT_LOOP_C: &str = r##"// ⟦运行并在过程中累计变化量。|Fly the run and accumulate what changed.⟧
Orbit start, prev, now;
if (!measure(w, probe, &start)) return fail(w);
prev = start;

double raan_arc = 0.0, argp_arc = 0.0;
double da_max = 0.0, de_max = 0.0, err_max = 0.0, err_last = 0.0;
int steps = DAYS * DAY_STEPS;

for (int s = 0; s < steps; s++) {
    // ⟦-2 非有限值，-3 非正数，-4 超过 10 s 上限：未推进任何时间。|-2 non-finite, -3 non-positive, -4 above the 10 s cap: nothing advanced.⟧
    int rc = cosmos_world_step(w, DT_STEP);
    if (rc == -2 || rc == -3 || rc == -4) return fail(w);
    if (!measure(w, probe, &now)) return fail(w);

    // ⟦展开两个角度：跨过环绕点的差值不是旋转。|Unwrap both angles: a difference across the wrap is not a rotation.⟧
    raan_arc += wrap(now.raan - prev.raan);
    argp_arc += wrap(now.argp - prev.argp);
    prev = now;

    double da = fabs(now.a - start.a) / start.a;
    if (da > da_max) da_max = da;
    double de = fabs(now.e - start.e);
    if (de > de_max) de_max = de;
    double err = fabs(now.energy - start.energy) / fabs(start.energy);
    if (err > err_max) err_max = err;
    err_last = err;
}"##;

const PT_RUN_C: &str = r##"// ⟦长时间运行中的轨道摄动：球谐阶数、第三体、能量界限。|Orbital perturbations over a long run: harmonic degree, third bodies, energy bound.⟧
// ⟦仅包含 cosmos.h。轨道根数重建和两条解析 J2 速率|Includes cosmos.h only. The element reconstruction and the two analytic J2 rates⟧
// ⟦内联写出，因为发布它们的入口（space_state_to_elements、|are written inline, because the exits that publish them (space_state_to_elements,⟧
// ⟦space_sgp4_j2_secular_rates）位于 rigid_body.h 中，而它不能共享一个|space_sgp4_j2_secular_rates) live in rigid_body.h, which cannot share a⟧
// ⟦与 cosmos.h 共享翻译单元：两个头文件都定义了 struct Bool。|translation unit with cosmos.h: both headers define struct Bool.⟧
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU_EARTH   3.986004415e14         // ⟦m^3/s^2，EARTH_GM|m^3/s^2, EARTH_GM⟧
#define R_EQ       6378136.3              // ⟦m，EARTH_EQ_RADIUS|m, EARTH_EQ_RADIUS⟧
#define J2_EARTH   0.00108262668355       // ⟦EARTH_J2|EARTH_J2⟧
#define MU_MOON    4.9028e12              // ⟦m^3/s^2，MOONS[0].gm|m^3/s^2, MOONS[0].gm⟧
#define MU_SUN     1.3271244004193938e20  // ⟦m^3/s^2，SUN_GM|m^3/s^2, SUN_GM⟧
#define G_SI       6.6743e-11             // ⟦m^3/(kg s^2)，constants.rs 的 G|m^3/(kg s^2), constants.rs G⟧
#define AU_M       1.495978707e11         // ⟦m，constants.rs 的 AU|m, constants.rs AU⟧
#define MOON_A     3.844e8                // ⟦m，MOONS[0].semi_major_axis|m, MOONS[0].semi_major_axis⟧
#define MOON_R     1737400.0              // ⟦m，MOONS[0].radius|m, MOONS[0].radius⟧
#define A_ORBIT    2.0e7                  // ⟦m，3.1 个地球半径|m, 3.1 Earth radii⟧
#define E_ORBIT    0.01                   // ⟦测试轨道的偏心率|eccentricity of the test orbit⟧
#define INC_RAD    0.7853981633974483     // ⟦rad，45 度|rad, 45 deg⟧
#define DT_STEP    10.0                   // ⟦s，ABI 上限|s, the ABI cap⟧
#define DAY_STEPS  8640                   // ⟦DT_STEP 下一天内的步数|steps in one day at DT_STEP⟧
#define DAYS       10                     // ⟦每次运行的长度|length of every run⟧
#define PROBE_KG   1000.0                 // ⟦kg|kg⟧

static const double PI = 3.141592653589793;

typedef struct {
    double a, e, inc, raan, argp, energy;
} Orbit;

// ⟦销毁世界并返回 "failed"，使错误路径不会泄漏它。|Destroy the world and answer "failed", so no error path leaks it.⟧
static int fail(struct CosmosWorld *w) {
    cosmos_world_destroy(w);
    return 1;
}

// ⟦将角度差保持在 (-pi, pi] 内。|Keep an angle difference inside (-pi, pi].⟧
static double wrap(double d) {
    while (d >  PI) d -= 2.0 * PI;
    while (d <= -PI) d += 2.0 * PI;
    return d;
}

// ⟦读回探测器，并从其状态重建轨道根数。|Read the probe back and rebuild the elements from its state.⟧
// ⟦1 = 成功，0 = 读取失败。|1 = ok, 0 = a read failed.⟧
static int measure(struct CosmosWorld *w, uint64_t probe, Orbit *o) {
    struct Vec3 p, v, ev;
    if (cosmos_body_translation_out(w, probe, &p) != 1) return 0;
    if (cosmos_body_linvel_out(w, probe, &v) != 1) return 0;
    // ⟦0 = ERR_OK。该向量指向近心点，其长度为 e。|0 = ERR_OK. The vector points at periapsis and its length is e.⟧
    if (cosmos_eccentricity_vector(p.x, p.y, p.z, v.x, v.y, v.z, MU_EARTH, &ev) != 0) return 0;

    double r  = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    double v2 = v.x * v.x + v.y * v.y + v.z * v.z;
    double hx = p.y * v.z - p.z * v.y;
    double hy = p.z * v.x - p.x * v.z;
    double hz = p.x * v.y - p.y * v.x;
    double h  = sqrt(hx * hx + hy * hy + hz * hz);
    double nm = sqrt(hx * hx + hy * hy);              // ⟦/z_hat x h/|/z_hat x h/⟧
    double e  = sqrt(ev.x * ev.x + ev.y * ev.y + ev.z * ev.z);

    o->a      = 1.0 / (2.0 / r - v2 / MU_EARTH);      // ⟦活力公式，解析|vis-viva, analytic⟧
    o->energy = 0.5 * v2 - MU_EARTH / r;              // ⟦比能，解析|specific energy, analytic⟧
    o->e      = e;
    double ci = hz / h;                               // ⟦acos 前先钳制|clamp before acos⟧
    if (ci > 1.0) ci = 1.0;
    if (ci < -1.0) ci = -1.0;
    o->inc    = acos(ci);
    o->raan   = atan2(hx, -hy);                       // ⟦交点线是 (-hy, hx, 0)|the node line is (-hy, hx, 0)⟧

    if (e > 1e-12 && nm > 1e-12) {
        // ⟦cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat|cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat⟧
        double nx = -hy / nm, ny = hx / nm;
        double ex = ev.x / e, ey = ev.y / e, ez = ev.z / e;
        double ux = hx / h, uy = hy / h, uz = hz / h;
        double sinw = (ny * ez) * ux + (-nx * ez) * uy + (nx * ey - ny * ex) * uz;
        double cosw = nx * ex + ny * ey;
        o->argp = atan2(sinw, cosw);
    } else {
        o->argp = 0.0;
    }
    return 1;
}

// ⟦一次运行：构建世界、飞行它、打印变化。|One run: build the world, fly it, print what changed.⟧
// ⟦0 = 成功，1 = 失败。|0 = ok, 1 = failed.⟧
static int run(const char *label, int degree, int third_bodies, int integration) {
    // ⟦dt 10 s、8 次求解迭代、无 CCD、积分序数、1 个子步、|dt 10 s, 8 solver iterations, no CCD, the integration ordinal, 1 substep,⟧
    // ⟦无 n 体软化。|no n-body softening.⟧
    struct CosmosWorld *w = cosmos_world_create(
            DT_STEP, 8, 0, (uint32_t)integration, 1, 0.0);
    if (w == NULL) return 1;

    // ⟦两次设置地球：用于诊断的中心天体，以及 `degree` 阶引力场。|Earth twice: the central body for the diagnostics, the field at `degree`.⟧
    if (!cosmos_world_set_central_body(w, 3)) return fail(w);
    // ⟦阶数是请求：引力场将其限制在地球自身的 max_degree，即 8。|The degree is a request: the field caps it at Earth's own max_degree, 8.⟧
    if (cosmos_world_add_celestial(w, 3, (uint32_t)degree) < 0) return fail(w);

    // ⟦探测器从近心点出发，速度为该 2.0e7 m 轨道的活力公式速度。|The probe starts at periapsis, at the vis-viva speed of a 2.0e7 m orbit.⟧
    double rp = A_ORBIT * (1.0 - E_ORBIT);
    double vp = sqrt(MU_EARTH * (2.0 / rp - 1.0 / A_ORBIT));
    uint64_t probe = cosmos_world_insert_body(w, cosmos_satellite_builder(
            PROBE_KG, rp, 0.0, 0.0, 0.0,
            vp * cos(INC_RAD), vp * sin(INC_RAD), 10.0));
    if (probe == 0) return fail(w);

    if (third_bodies) {
        double m_moon = MU_MOON / G_SI;
        uint64_t moon = cosmos_world_insert_body(w, cosmos_satellite_builder(
                m_moon, MOON_A, 0.0, 0.0, 0.0,
                sqrt(MU_EARTH / MOON_A), 0.0, MOON_R));
        if (moon == 0) return fail(w);
        if (!cosmos_world_add_n_body(w, moon, m_moon)) return fail(w);

        double m_sun = MU_SUN / G_SI;
        if (cosmos_world_insert_body_as_gravity_source(w,
                cosmos_fixed_body_builder(AU_M, 0.0, 0.0), m_sun) == 0) {
            return fail(w);
        }
    }

    Orbit start, prev, now;
    if (!measure(w, probe, &start)) return fail(w);
    prev = start;

    double raan_arc = 0.0, argp_arc = 0.0;
    double da_max = 0.0, de_max = 0.0, err_max = 0.0, err_last = 0.0;
    int steps = DAYS * DAY_STEPS;

    for (int s = 0; s < steps; s++) {
        // ⟦-2 非有限值，-3 非正数，-4 超过 10 s 上限：未推进任何时间。|-2 non-finite, -3 non-positive, -4 above the 10 s cap: nothing advanced.⟧
        int rc = cosmos_world_step(w, DT_STEP);
        if (rc == -2 || rc == -3 || rc == -4) return fail(w);
        if (!measure(w, probe, &now)) return fail(w);

        raan_arc += wrap(now.raan - prev.raan);
        argp_arc += wrap(now.argp - prev.argp);
        prev = now;

        double da = fabs(now.a - start.a) / start.a;
        if (da > da_max) da_max = da;
        double de = fabs(now.e - start.e);
        if (de > de_max) de_max = de;
        double err = fabs(now.energy - start.energy) / fabs(start.energy);
        if (err > err_max) err_max = err;
        err_last = err;
    }

    double seconds = (double)steps * DT_STEP;
    double per_day = 86400.0 / seconds;
    double to_deg  = 180.0 / PI;

    // ⟦解析：mps-formula spaceflight::perturbation::sgp4_j2_secular_rates。|ANALYTIC: mps-formula spaceflight::perturbation::sgp4_j2_secular_rates.⟧
    double n_mm = 0.0;
    if (cosmos_mean_motion(MU_EARTH, A_ORBIT, &n_mm) != 0) return fail(w);
    double pp   = A_ORBIT * (1.0 - E_ORBIT * E_ORBIT);
    double j2f  = 1.5 * J2_EARTH * n_mm * pow(R_EQ / pp, 2.0);
    double r_an = -j2f * cos(INC_RAD);
    double w_an =  0.75 * J2_EARTH * n_mm * pow(R_EQ / pp, 2.0)
                   * (5.0 * cos(INC_RAD) * cos(INC_RAD) - 1.0);

    printf("%-13s degree %d  third bodies %d  mode %d  %d days\n",
           label, degree, third_bodies, integration, DAYS);
    printf("  a %.9e m  max |da|/a %.3e  max |de| %.3e\n", start.a, da_max, de_max);
    printf("  node      %+9.6f deg/day  analytic %+9.6f\n",
           raan_arc * to_deg * per_day, r_an * to_deg * 86400.0);
    printf("  periapsis %+9.6f deg/day  analytic %+9.6f\n",
           argp_arc * to_deg * per_day, w_an * to_deg * 86400.0);
    printf("  energy error last %.3e  max %.3e\n", err_last, err_max);

    cosmos_world_destroy(w);
    return 0;
}

int main(void) {
    // ⟦1. 逐阶：同一轨道，引力场截断到 2、3、4、5、6 阶。|1. degree by degree: the same orbit, the field cut at 2, 3, 4, 5, 6.⟧
    for (int d = 2; d <= 6; d++) {
        if (run("harmonics", d, 0, 2)) return 1;
    }
    // ⟦2. 完整引力场，再加上月球和太阳。|2. the full field with the Moon and the Sun on top.⟧
    if (run("with moon+sun", 8, 1, 2)) return 1;
    // ⟦3. 同一保守运行在三种辛积分阶数下。|3. the same conservative run under three symplectic orders.⟧
    if (run("verlet", 8, 0, 1)) return 1;
    if (run("yoshida4", 8, 0, 2)) return 1;
    if (run("forest-ruth8", 8, 0, 4)) return 1;
    return 0;
}"##;

// The same long run through the JNI surface: MPSNative methods, same elements.
const PT_RUN_C_JNI: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

/** ⟦长时间运行中的轨道摄动，通过 JNI 接口。|Orbital perturbations over a long run, through the JNI surface.⟧ */
public final class PerturbationJni {
    static final double MU_EARTH = 3.986004415e14;
    static final double R_EQ     = 6378136.3;
    static final double J2_EARTH = 0.00108262668355;
    static final double MU_MOON  = 4.9028e12;
    static final double MU_SUN   = 1.3271244004193938e20;
    static final double G_SI     = 6.6743e-11;
    static final double AU_M     = 1.495978707e11;
    static final double MOON_A   = 3.844e8;
    static final double MOON_R   = 1737400.0;
    static final double A_ORBIT  = 2.0e7;
    static final double E_ORBIT  = 0.01;
    static final double INC_RAD  = 0.7853981633974483;
    static final double DT_STEP  = 10.0;
    static final int DAY_STEPS   = 8640;
    static final int DAYS        = 10;
    static final double PROBE_KG = 1000.0;
    static final double PI       = Math.PI;

    static final class Orbit {
        double a, e, inc, raan, argp, energy;
    }

    // ⟦将角度差保持在 (-pi, pi] 内。|Keep an angle difference inside (-pi, pi].⟧
    static double wrap(double d) {
        while (d > PI) d -= 2.0 * PI;
        while (d <= -PI) d += 2.0 * PI;
        return d;
    }

    // ⟦读回探测器，并从其状态重建轨道根数。|Read the probe back and rebuild the elements from its state.⟧
    static boolean measure(long w, long probe, Arena arena, Orbit o) {
        MemorySegment p  = arena.allocate(24);   // ⟦Vec3 = 3 个 f64|Vec3 = 3 x f64⟧
        MemorySegment v  = arena.allocate(24);
        MemorySegment ev = arena.allocate(24);
        if (cosmosBodyTranslationOut(w, probe, p.address()) != 1) return false;
        if (cosmosBodyLinvelOut(w, probe, v.address()) != 1) return false;
        double px = p.get(ValueLayout.JAVA_DOUBLE, 0);
        double py = p.get(ValueLayout.JAVA_DOUBLE, 8);
        double pz = p.get(ValueLayout.JAVA_DOUBLE, 16);
        double vx = v.get(ValueLayout.JAVA_DOUBLE, 0);
        double vy = v.get(ValueLayout.JAVA_DOUBLE, 8);
        double vz = v.get(ValueLayout.JAVA_DOUBLE, 16);
        // ⟦0 = ERR_OK。该向量指向近心点，其长度为 e。|0 = ERR_OK. The vector points at periapsis and its length is e.⟧
        if (cosmosEccentricityVector(px, py, pz, vx, vy, vz, MU_EARTH, ev.address()) != 0)
            return false;

        double r  = Math.sqrt(px * px + py * py + pz * pz);
        double v2 = vx * vx + vy * vy + vz * vz;
        double hx = py * vz - pz * vy;
        double hy = pz * vx - px * vz;
        double hz = px * vy - py * vx;
        double h  = Math.sqrt(hx * hx + hy * hy + hz * hz);
        double nm = Math.sqrt(hx * hx + hy * hy);
        double ex = ev.get(ValueLayout.JAVA_DOUBLE, 0);
        double ey = ev.get(ValueLayout.JAVA_DOUBLE, 8);
        double ez = ev.get(ValueLayout.JAVA_DOUBLE, 16);
        double e  = Math.sqrt(ex * ex + ey * ey + ez * ez);

        o.a      = 1.0 / (2.0 / r - v2 / MU_EARTH);   // ⟦活力公式，解析|vis-viva, analytic⟧
        o.energy = 0.5 * v2 - MU_EARTH / r;           // ⟦比能，解析|specific energy, analytic⟧
        o.e      = e;
        double ci = hz / h;                           // ⟦acos 前先钳制|clamp before acos⟧
        if (ci > 1.0) ci = 1.0;
        if (ci < -1.0) ci = -1.0;
        o.inc    = Math.acos(ci);
        o.raan   = Math.atan2(hx, -hy);               // ⟦交点线是 (-hy, hx, 0)|the node line is (-hy, hx, 0)⟧

        if (e > 1e-12 && nm > 1e-12) {
            // ⟦cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat|cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat⟧
            double nx = -hy / nm, ny = hx / nm;
            double ux = hx / h, uy = hy / h, uz = hz / h;
            double sinw = (ny * (ez / e)) * ux + (-nx * (ez / e)) * uy
                    + (nx * (ey / e) - ny * (ex / e)) * uz;
            double cosw = nx * (ex / e) + ny * (ey / e);
            o.argp = Math.atan2(sinw, cosw);
        } else {
            o.argp = 0.0;
        }
        return true;
    }

    static int fail(long w) {
        cosmosWorldDestroy(w);
        return 1;
    }

    // ⟦一次运行：构建世界、飞行它、打印变化。0 = 成功，1 = 失败。|One run: build the world, fly it, print what changed. 0 = ok, 1 = failed.⟧
    static int run(String label, int degree, int thirdBodies, int integration, Arena arena) {
        long w = cosmosWorldCreate(DT_STEP, 8, 0, integration, 1, 0.0);
        if (w == -1) return 1;

        if (!cosmosWorldSetCentralBody(w, 3)) return fail(w);
        if (cosmosWorldAddCelestial(w, 3, degree) < 0) return fail(w);

        double rp = A_ORBIT * (1.0 - E_ORBIT);
        double vp = Math.sqrt(MU_EARTH * (2.0 / rp - 1.0 / A_ORBIT));
        long probe = cosmosWorldInsertBody(w, cosmosSatelliteBuilder(
                PROBE_KG, rp, 0.0, 0.0, 0.0,
                vp * Math.cos(INC_RAD), vp * Math.sin(INC_RAD), 10.0));
        if (probe == -1) return fail(w);

        if (thirdBodies != 0) {
            double mMoon = MU_MOON / G_SI;
            long moon = cosmosWorldInsertBody(w, cosmosSatelliteBuilder(
                    mMoon, MOON_A, 0.0, 0.0, 0.0,
                    Math.sqrt(MU_EARTH / MOON_A), 0.0, MOON_R));
            if (moon == -1) return fail(w);
            if (!cosmosWorldAddNBody(w, moon, mMoon)) return fail(w);

            double mSun = MU_SUN / G_SI;
            if (cosmosWorldInsertBodyAsGravitySource(w,
                    cosmosFixedBodyBuilder(AU_M, 0.0, 0.0), mSun) == -1)
                return fail(w);
        }

        Orbit start = new Orbit(), prev = new Orbit(), now = new Orbit();
        if (!measure(w, probe, arena, start)) return fail(w);
        prev.a = start.a; prev.e = start.e; prev.inc = start.inc;
        prev.raan = start.raan; prev.argp = start.argp; prev.energy = start.energy;

        double raanArc = 0.0, argpArc = 0.0;
        double daMax = 0.0, deMax = 0.0, errMax = 0.0, errLast = 0.0;
        int steps = DAYS * DAY_STEPS;

        for (int s = 0; s < steps; s++) {
            // ⟦-2 非有限值，-3 非正数，-4 超过 10 s 上限：未推进任何时间。|-2 non-finite, -3 non-positive, -4 above the 10 s cap: nothing advanced.⟧
            int rc = cosmosWorldStep(w, DT_STEP);
            if (rc == -2 || rc == -3 || rc == -4) return fail(w);
            if (!measure(w, probe, arena, now)) return fail(w);

            raanArc += wrap(now.raan - prev.raan);
            argpArc += wrap(now.argp - prev.argp);
            prev.a = now.a; prev.e = now.e; prev.inc = now.inc;
            prev.raan = now.raan; prev.argp = now.argp; prev.energy = now.energy;

            double da = Math.abs(now.a - start.a) / start.a;
            if (da > daMax) daMax = da;
            double de = Math.abs(now.e - start.e);
            if (de > deMax) deMax = de;
            double err = Math.abs(now.energy - start.energy) / Math.abs(start.energy);
            if (err > errMax) errMax = err;
            errLast = err;
        }

        double seconds = (double) steps * DT_STEP;
        double perDay = 86400.0 / seconds;
        double toDeg = 180.0 / PI;

        // ⟦解析：mps-formula spaceflight::perturbation::sgp4_j2_secular_rates。|ANALYTIC: mps-formula spaceflight::perturbation::sgp4_j2_secular_rates.⟧
        MemorySegment nOut = arena.allocate(8);
        if (cosmosMeanMotion(MU_EARTH, A_ORBIT, nOut.address()) != 0) return fail(w);
        double n   = nOut.get(ValueLayout.JAVA_DOUBLE, 0);
        double pp  = A_ORBIT * (1.0 - E_ORBIT * E_ORBIT);
        double j2f = 1.5 * J2_EARTH * n * Math.pow(R_EQ / pp, 2.0);
        double rAn = -j2f * Math.cos(INC_RAD);
        double wAn = 0.75 * J2_EARTH * n * Math.pow(R_EQ / pp, 2.0)
                * (5.0 * Math.cos(INC_RAD) * Math.cos(INC_RAD) - 1.0);

        System.out.printf("%-13s degree %d  third bodies %d  mode %d  %d days%n",
                label, degree, thirdBodies, integration, DAYS);
        System.out.printf("  a %.9e m  max |da|/a %.3e  max |de| %.3e%n",
                start.a, daMax, deMax);
        System.out.printf("  node      %+9.6f deg/day  analytic %+9.6f%n",
                raanArc * toDeg * perDay, rAn * toDeg * 86400.0);
        System.out.printf("  periapsis %+9.6f deg/day  analytic %+9.6f%n",
                argpArc * toDeg * perDay, wAn * toDeg * 86400.0);
        System.out.printf("  energy error last %.3e  max %.3e%n", errLast, errMax);

        cosmosWorldDestroy(w);
        return 0;
    }

    public static void main(String[] args) {
        System.load(args[0]);                      // ⟦libmps.so / mps.dll / libmps.dylib|libmps.so / mps.dll / libmps.dylib⟧
        try (Arena arena = Arena.ofConfined()) {
            for (int d = 2; d <= 6; d++)
                if (run("harmonics", d, 0, 2, arena) != 0)
                    throw new IllegalStateException("harmonics " + d);
            if (run("with moon+sun", 8, 1, 2, arena) != 0) throw new IllegalStateException("moon+sun");
            if (run("verlet", 8, 0, 1, arena) != 0) throw new IllegalStateException("verlet");
            if (run("yoshida4", 8, 0, 2, arena) != 0) throw new IllegalStateException("yoshida4");
            if (run("forest-ruth8", 8, 0, 4, arena) != 0) throw new IllegalStateException("forest-ruth8");
        }
    }
}"##;

// Java 22 FFM: the same run, every cosmos entry resolved by its C symbol name.
const PT_RUN_C_FFM: &str = r##"package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

/** ⟦长时间运行中的轨道摄动，没有绑定层。|Orbital perturbations over a long run, with no binding layer.⟧ */
public final class PerturbationFfm {
    static final double MU_EARTH = 3.986004415e14;
    static final double R_EQ     = 6378136.3;
    static final double J2_EARTH = 0.00108262668355;
    static final double MU_MOON  = 4.9028e12;
    static final double MU_SUN   = 1.3271244004193938e20;
    static final double G_SI     = 6.6743e-11;
    static final double AU_M     = 1.495978707e11;
    static final double MOON_A   = 3.844e8;
    static final double MOON_R   = 1737400.0;
    static final double A_ORBIT  = 2.0e7;
    static final double E_ORBIT  = 0.01;
    static final double INC_RAD  = 0.7853981633974483;
    static final double DT_STEP  = 10.0;
    static final int DAY_STEPS   = 8640;
    static final int DAYS        = 10;
    static final double PROBE_KG = 1000.0;
    static final double PI       = Math.PI;

    static final Linker LINKER = Linker.nativeLinker();

    static final class Api {
        MethodHandle create, setCentral, addCelestial, satellite, fixed, insert,
                insertGravity, addNBody, translation, linvel, ecc, meanMotion, step, destroy;
    }

    static final class Orbit {
        double a, e, inc, raan, argp, energy;
    }

    static Api api;

    static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor fd) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), fd);
    }

    static double wrap(double d) {
        while (d > PI) d -= 2.0 * PI;
        while (d <= -PI) d += 2.0 * PI;
        return d;
    }

    static boolean measure(MemorySegment w, long probe, Arena arena, Orbit o) throws Throwable {
        MemorySegment p  = arena.allocate(24);   // ⟦Vec3 = 3 个 f64|Vec3 = 3 x f64⟧
        MemorySegment v  = arena.allocate(24);
        MemorySegment ev = arena.allocate(24);
        if ((int) api.translation.invokeExact(w, probe, p) != 1) return false;
        if ((int) api.linvel.invokeExact(w, probe, v) != 1) return false;
        double px = p.get(JAVA_DOUBLE, 0);
        double py = p.get(JAVA_DOUBLE, 8);
        double pz = p.get(JAVA_DOUBLE, 16);
        double vx = v.get(JAVA_DOUBLE, 0);
        double vy = v.get(JAVA_DOUBLE, 8);
        double vz = v.get(JAVA_DOUBLE, 16);
        // ⟦0 = ERR_OK。该向量指向近心点，其长度为 e。|0 = ERR_OK. The vector points at periapsis and its length is e.⟧
        if ((int) api.ecc.invokeExact(px, py, pz, vx, vy, vz, MU_EARTH, ev) != 0)
            return false;

        double r  = Math.sqrt(px * px + py * py + pz * pz);
        double v2 = vx * vx + vy * vy + vz * vz;
        double hx = py * vz - pz * vy;
        double hy = pz * vx - px * vz;
        double hz = px * vy - py * vx;
        double h  = Math.sqrt(hx * hx + hy * hy + hz * hz);
        double nm = Math.sqrt(hx * hx + hy * hy);
        double ex = ev.get(JAVA_DOUBLE, 0);
        double ey = ev.get(JAVA_DOUBLE, 8);
        double ez = ev.get(JAVA_DOUBLE, 16);
        double e  = Math.sqrt(ex * ex + ey * ey + ez * ez);

        o.a      = 1.0 / (2.0 / r - v2 / MU_EARTH);   // ⟦活力公式，解析|vis-viva, analytic⟧
        o.energy = 0.5 * v2 - MU_EARTH / r;           // ⟦比能，解析|specific energy, analytic⟧
        o.e      = e;
        double ci = hz / h;                           // ⟦acos 前先钳制|clamp before acos⟧
        if (ci > 1.0) ci = 1.0;
        if (ci < -1.0) ci = -1.0;
        o.inc    = Math.acos(ci);
        o.raan   = Math.atan2(hx, -hy);               // ⟦交点线是 (-hy, hx, 0)|the node line is (-hy, hx, 0)⟧

        if (e > 1e-12 && nm > 1e-12) {
            // ⟦cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat|cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat⟧
            double nx = -hy / nm, ny = hx / nm;
            double ux = hx / h, uy = hy / h, uz = hz / h;
            double sinw = (ny * (ez / e)) * ux + (-nx * (ez / e)) * uy
                    + (nx * (ey / e) - ny * (ex / e)) * uz;
            double cosw = nx * (ex / e) + ny * (ey / e);
            o.argp = Math.atan2(sinw, cosw);
        } else {
            o.argp = 0.0;
        }
        return true;
    }

    static int fail(MemorySegment w) throws Throwable {
        api.destroy.invokeExact(w);
        return 1;
    }

    // ⟦一次运行：构建世界、飞行它、打印变化。0 = 成功，1 = 失败。|One run: build the world, fly it, print what changed. 0 = ok, 1 = failed.⟧
    static int run(String label, int degree, int thirdBodies, int integration,
                   Arena arena) throws Throwable {
        MemorySegment w = (MemorySegment) api.create.invokeExact(
                DT_STEP, 8, 0, integration, 1, 0.0);
        if (w.address() == 0) return 1;

        if ((byte) api.setCentral.invokeExact(w, 3) == 0) return fail(w);
        if ((int) api.addCelestial.invokeExact(w, 3, degree) < 0) return fail(w);

        double rp = A_ORBIT * (1.0 - E_ORBIT);
        double vp = Math.sqrt(MU_EARTH * (2.0 / rp - 1.0 / A_ORBIT));
        long probe = (long) api.insert.invokeExact(w,
                (MemorySegment) api.satellite.invokeExact(PROBE_KG, rp, 0.0, 0.0, 0.0,
                        vp * Math.cos(INC_RAD), vp * Math.sin(INC_RAD), 10.0));
        if (probe == 0L) return fail(w);

        if (thirdBodies != 0) {
            double mMoon = MU_MOON / G_SI;
            long moon = (long) api.insert.invokeExact(w,
                    (MemorySegment) api.satellite.invokeExact(mMoon, MOON_A, 0.0, 0.0, 0.0,
                            Math.sqrt(MU_EARTH / MOON_A), 0.0, MOON_R));
            if (moon == 0L) return fail(w);
            if ((byte) api.addNBody.invokeExact(w, moon, mMoon) == 0) return fail(w);

            double mSun = MU_SUN / G_SI;
            MemorySegment fixed = (MemorySegment) api.fixed.invokeExact(AU_M, 0.0, 0.0);
            if ((long) api.insertGravity.invokeExact(w, fixed, mSun) == 0L) return fail(w);
        }

        Orbit start = new Orbit(), prev = new Orbit(), now = new Orbit();
        if (!measure(w, probe, arena, start)) return fail(w);
        prev.a = start.a; prev.e = start.e; prev.inc = start.inc;
        prev.raan = start.raan; prev.argp = start.argp; prev.energy = start.energy;

        double raanArc = 0.0, argpArc = 0.0;
        double daMax = 0.0, deMax = 0.0, errMax = 0.0, errLast = 0.0;
        int steps = DAYS * DAY_STEPS;

        for (int s = 0; s < steps; s++) {
            // ⟦-2 非有限值，-3 非正数，-4 超过 10 s 上限：未推进任何时间。|-2 non-finite, -3 non-positive, -4 above the 10 s cap: nothing advanced.⟧
            int rc = (int) api.step.invokeExact(w, DT_STEP);
            if (rc == -2 || rc == -3 || rc == -4) return fail(w);
            if (!measure(w, probe, arena, now)) return fail(w);

            raanArc += wrap(now.raan - prev.raan);
            argpArc += wrap(now.argp - prev.argp);
            prev.a = now.a; prev.e = now.e; prev.inc = now.inc;
            prev.raan = now.raan; prev.argp = now.argp; prev.energy = now.energy;

            double da = Math.abs(now.a - start.a) / start.a;
            if (da > daMax) daMax = da;
            double de = Math.abs(now.e - start.e);
            if (de > deMax) deMax = de;
            double err = Math.abs(now.energy - start.energy) / Math.abs(start.energy);
            if (err > errMax) errMax = err;
            errLast = err;
        }

        double seconds = (double) steps * DT_STEP;
        double perDay = 86400.0 / seconds;
        double toDeg = 180.0 / PI;

        // ⟦解析：mps-formula spaceflight::perturbation::sgp4_j2_secular_rates。|ANALYTIC: mps-formula spaceflight::perturbation::sgp4_j2_secular_rates.⟧
        MemorySegment nOut = arena.allocate(8);
        if ((int) api.meanMotion.invokeExact(MU_EARTH, A_ORBIT, nOut) != 0) return fail(w);
        double n   = nOut.get(JAVA_DOUBLE, 0);
        double pp  = A_ORBIT * (1.0 - E_ORBIT * E_ORBIT);
        double j2f = 1.5 * J2_EARTH * n * Math.pow(R_EQ / pp, 2.0);
        double rAn = -j2f * Math.cos(INC_RAD);
        double wAn = 0.75 * J2_EARTH * n * Math.pow(R_EQ / pp, 2.0)
                * (5.0 * Math.cos(INC_RAD) * Math.cos(INC_RAD) - 1.0);

        System.out.printf("%-13s degree %d  third bodies %d  mode %d  %d days%n",
                label, degree, thirdBodies, integration, DAYS);
        System.out.printf("  a %.9e m  max |da|/a %.3e  max |de| %.3e%n",
                start.a, daMax, deMax);
        System.out.printf("  node      %+9.6f deg/day  analytic %+9.6f%n",
                raanArc * toDeg * perDay, rAn * toDeg * 86400.0);
        System.out.printf("  periapsis %+9.6f deg/day  analytic %+9.6f%n",
                argpArc * toDeg * perDay, wAn * toDeg * 86400.0);
        System.out.printf("  energy error last %.3e  max %.3e%n", errLast, errMax);

        api.destroy.invokeExact(w);
        return 0;
    }

    public static void main(String[] args) throws Throwable {
        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup lib = SymbolLookup.libraryLookup(Path.of(args[0]), arena);

            MethodHandle supports = fn(lib, "abi_supports_ffm", FunctionDescriptor.of(JAVA_BYTE));
            if ((byte) supports.invokeExact() != 1)
                throw new IllegalStateException("cdylib reports no FFM surface");

            Api a = new Api();
            a.create = fn(lib, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            a.setCentral = fn(lib, "cosmos_world_set_central_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            a.addCelestial = fn(lib, "cosmos_world_add_celestial",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            a.satellite = fn(lib, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            a.fixed = fn(lib, "cosmos_fixed_body_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            a.insert = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            a.insertGravity = fn(lib, "cosmos_world_insert_body_as_gravity_source",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_DOUBLE));
            a.addNBody = fn(lib, "cosmos_world_add_n_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_LONG, JAVA_DOUBLE));
            a.translation = fn(lib, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            a.linvel = fn(lib, "cosmos_body_linvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            a.ecc = fn(lib, "cosmos_eccentricity_vector",
                    FunctionDescriptor.of(JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.meanMotion = fn(lib, "cosmos_mean_motion",
                    FunctionDescriptor.of(JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            a.step = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));
            a.destroy = fn(lib, "cosmos_world_destroy", FunctionDescriptor.ofVoid(ADDRESS));
            api = a;

            for (int d = 2; d <= 6; d++)
                if (run("harmonics", d, 0, 2, arena) != 0)
                    throw new IllegalStateException("harmonics " + d);
            if (run("with moon+sun", 8, 1, 2, arena) != 0) throw new IllegalStateException("moon+sun");
            if (run("verlet", 8, 0, 1, arena) != 0) throw new IllegalStateException("verlet");
            if (run("yoshida4", 8, 0, 2, arena) != 0) throw new IllegalStateException("yoshida4");
            if (run("forest-ruth8", 8, 0, 4, arena) != 0) throw new IllegalStateException("forest-ruth8");
        }
    }
}"##;

// The same long run from a Rust host: cosmos.h is the only contract, so the
// opaque handles, the by-value Vec3 and every entry are declared here.
const PT_RUN_C_RUST: &str = r##"// ⟦perturbation.rs -- 从 Rust 宿主通过 C ABI 运行的同一长时间运行。|perturbation.rs -- the same long run through the C ABI from a Rust host.⟧

use std::f64::consts::PI;

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Vec3 {
    x: f64,
    y: f64,
    z: f64,
}

// ⟦头文件中的 struct Bool 是一个字节；本程序不传它，但|struct Bool is one byte in the header; this program passes none, but the⟧
// ⟦布局被声明，使镜像保持完整。|layout is declared so the mirror stays complete.⟧
#[repr(C)]
struct Bool {
    _0: u8,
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
    fn cosmos_world_destroy(world: *mut CosmosWorld);
    fn cosmos_world_set_central_body(world: *mut CosmosWorld, id: i32) -> u8;
    fn cosmos_world_add_celestial(
        world: *mut CosmosWorld,
        celestial_id: i32,
        max_sh_degree: u32,
    ) -> i32;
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
    fn cosmos_fixed_body_builder(px: f64, py: f64, pz: f64) -> *mut CosmosRigidBodyBuilder;
    fn cosmos_world_insert_body(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
    ) -> u64;
    fn cosmos_world_insert_body_as_gravity_source(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
        mass: f64,
    ) -> u64;
    fn cosmos_world_add_n_body(world: *mut CosmosWorld, body: u64, mass: f64) -> u8;
    fn cosmos_body_translation_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_eccentricity_vector(
        position_x: f64,
        position_y: f64,
        position_z: f64,
        velocity_x: f64,
        velocity_y: f64,
        velocity_z: f64,
        gm: f64,
        out: *mut Vec3,
    ) -> u32;
    fn cosmos_mean_motion(gm: f64, semi_major_axis: f64, out: *mut f64) -> u32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
}

const MU_EARTH: f64 = 3.986004415e14; // ⟦m^3/s^2，EARTH_GM|m^3/s^2, EARTH_GM⟧
const R_EQ: f64 = 6378136.3; // ⟦m，EARTH_EQ_RADIUS|m, EARTH_EQ_RADIUS⟧
const J2_EARTH: f64 = 0.00108262668355; // ⟦EARTH_J2|EARTH_J2⟧
const MU_MOON: f64 = 4.9028e12; // ⟦m^3/s^2，MOONS[0].gm|m^3/s^2, MOONS[0].gm⟧
const MU_SUN: f64 = 1.3271244004193938e20; // ⟦m^3/s^2，SUN_GM|m^3/s^2, SUN_GM⟧
const G_SI: f64 = 6.6743e-11; // ⟦m^3/(kg s^2)，G|m^3/(kg s^2), G⟧
const AU_M: f64 = 1.495978707e11; // ⟦m，AU|m, AU⟧
const MOON_A: f64 = 3.844e8; // ⟦m，MOONS[0].semi_major_axis|m, MOONS[0].semi_major_axis⟧
const MOON_R: f64 = 1737400.0; // ⟦m，MOONS[0].radius|m, MOONS[0].radius⟧
const A_ORBIT: f64 = 2.0e7; // ⟦m，3.1 个地球半径|m, 3.1 Earth radii⟧
const E_ORBIT: f64 = 0.01; // ⟦测试轨道的偏心率|eccentricity of the test orbit⟧
const INC_RAD: f64 = std::f64::consts::FRAC_PI_4; // ⟦45 度|45 deg⟧
const DT_STEP: f64 = 10.0; // ⟦s，ABI 上限|s, the ABI cap⟧
const DAY_STEPS: usize = 8640; // ⟦DT_STEP 下一天内的步数|steps in one day at DT_STEP⟧
const DAYS: usize = 10; // ⟦每次运行的长度|length of every run⟧
const PROBE_KG: f64 = 1000.0; // ⟦kg|kg⟧

#[derive(Clone, Copy, Default)]
struct Orbit {
    a: f64,
    e: f64,
    inc: f64,
    raan: f64,
    argp: f64,
    energy: f64,
}

// ⟦销毁世界并返回 "failed"，使错误路径不会泄漏它。|Destroy the world and answer "failed", so no error path leaks it.⟧
unsafe fn fail(world: *mut CosmosWorld) -> i32 {
    unsafe {
        cosmos_world_destroy(world);
        1
    }
}

// ⟦将角度差保持在 (-pi, pi] 内。|Keep an angle difference inside (-pi, pi].⟧
fn wrap(d: f64) -> f64 {
    let mut d = d;
    while d > PI {
        d -= 2.0 * PI;
    }
    while d <= -PI {
        d += 2.0 * PI;
    }
    d
}

// ⟦读回探测器，并从其状态重建轨道根数。|Read the probe back and rebuild the elements from its state.⟧
unsafe fn measure(world: *mut CosmosWorld, probe: u64, o: &mut Orbit) -> bool {
    unsafe {
        let mut p = Vec3::default();
        let mut v = Vec3::default();
        let mut ev = Vec3::default();
        if cosmos_body_translation_out(world, probe, &mut p) != 1 {
            return false;
        }
        if cosmos_body_linvel_out(world, probe, &mut v) != 1 {
            return false;
        }
        // ⟦0 = ERR_OK。该向量指向近心点，其长度为 e。|0 = ERR_OK. The vector points at periapsis and its length is e.⟧
        if cosmos_eccentricity_vector(p.x, p.y, p.z, v.x, v.y, v.z, MU_EARTH, &mut ev) != 0 {
            return false;
        }

        let r = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt();
        let v2 = v.x * v.x + v.y * v.y + v.z * v.z;
        let hx = p.y * v.z - p.z * v.y;
        let hy = p.z * v.x - p.x * v.z;
        let hz = p.x * v.y - p.y * v.x;
        let h = (hx * hx + hy * hy + hz * hz).sqrt();
        let nm = (hx * hx + hy * hy).sqrt(); // ⟦/z_hat x h/|/z_hat x h/⟧
        let e = (ev.x * ev.x + ev.y * ev.y + ev.z * ev.z).sqrt();

        o.a = 1.0 / (2.0 / r - v2 / MU_EARTH); // ⟦活力公式，解析|vis-viva, analytic⟧
        o.energy = 0.5 * v2 - MU_EARTH / r; // ⟦比能，解析|specific energy, analytic⟧
        o.e = e;
        let mut ci = hz / h; // ⟦acos 前先钳制|clamp before acos⟧
        if ci > 1.0 {
            ci = 1.0;
        }
        if ci < -1.0 {
            ci = -1.0;
        }
        o.inc = ci.acos();
        o.raan = hx.atan2(-hy); // ⟦交点线是 (-hy, hx, 0)|the node line is (-hy, hx, 0)⟧

        if e > 1e-12 && nm > 1e-12 {
            // ⟦cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat|cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat⟧
            let nx = -hy / nm;
            let ny = hx / nm;
            let (ex, ey, ez) = (ev.x / e, ev.y / e, ev.z / e);
            let (ux, uy, uz) = (hx / h, hy / h, hz / h);
            let sinw = (ny * ez) * ux + (-nx * ez) * uy + (nx * ey - ny * ex) * uz;
            let cosw = nx * ex + ny * ey;
            o.argp = sinw.atan2(cosw);
        } else {
            o.argp = 0.0;
        }
        true
    }
}

// ⟦一次运行：构建世界、飞行它、打印变化。0 = 成功，1 = 失败。|One run: build the world, fly it, print what changed. 0 = ok, 1 = failed.⟧
unsafe fn run(label: &str, degree: u32, third_bodies: bool, integration: u32) -> i32 {
    unsafe {
        // ⟦dt 10 s、8 次求解迭代、无 CCD、积分序数、1 个子步、|dt 10 s, 8 solver iterations, no CCD, the integration ordinal, 1 substep,⟧
        // ⟦无 n 体软化。|no n-body softening.⟧
        let world = cosmos_world_create(DT_STEP, 8, 0, integration, 1, 0.0);
        if world.is_null() {
            return 1;
        }

        // ⟦两次设置地球：用于诊断的中心天体，以及 `degree` 阶引力场。|Earth twice: the central body for the diagnostics, the field at `degree`.⟧
        if cosmos_world_set_central_body(world, 3) == 0 {
            return fail(world);
        }
        // ⟦阶数是请求：引力场将其限制在地球自身的 max_degree，即 8。|The degree is a request: the field caps it at Earth's own max_degree, 8.⟧
        if cosmos_world_add_celestial(world, 3, degree) < 0 {
            return fail(world);
        }

        // ⟦探测器从近心点出发，速度为该 2.0e7 m 轨道的活力公式速度。|The probe starts at periapsis, at the vis-viva speed of a 2.0e7 m orbit.⟧
        let rp = A_ORBIT * (1.0 - E_ORBIT);
        let vp = (MU_EARTH * (2.0 / rp - 1.0 / A_ORBIT)).sqrt();
        let probe = cosmos_world_insert_body(
            world,
            cosmos_satellite_builder(
                PROBE_KG,
                rp,
                0.0,
                0.0,
                0.0,
                vp * INC_RAD.cos(),
                vp * INC_RAD.sin(),
                10.0,
            ),
        );
        if probe == 0 {
            return fail(world);
        }

        if third_bodies {
            let m_moon = MU_MOON / G_SI;
            let moon = cosmos_world_insert_body(
                world,
                cosmos_satellite_builder(
                    m_moon,
                    MOON_A,
                    0.0,
                    0.0,
                    0.0,
                    (MU_EARTH / MOON_A).sqrt(),
                    0.0,
                    MOON_R,
                ),
            );
            if moon == 0 {
                return fail(world);
            }
            if cosmos_world_add_n_body(world, moon, m_moon) == 0 {
                return fail(world);
            }

            let m_sun = MU_SUN / G_SI;
            if cosmos_world_insert_body_as_gravity_source(
                world,
                cosmos_fixed_body_builder(AU_M, 0.0, 0.0),
                m_sun,
            ) == 0
            {
                return fail(world);
            }
        }

        let mut start = Orbit::default();
        let mut now = Orbit::default();
        if !measure(world, probe, &mut start) {
            return fail(world);
        }
        let mut prev = start;

        let mut raan_arc = 0.0;
        let mut argp_arc = 0.0;
        let mut da_max: f64 = 0.0;
        let mut de_max: f64 = 0.0;
        let mut err_max: f64 = 0.0;
        let mut err_last: f64 = 0.0;
        let steps = DAYS * DAY_STEPS;

        for _ in 0..steps {
            // ⟦-2 非有限值，-3 非正数，-4 超过 10 s 上限：未推进任何时间。|-2 non-finite, -3 non-positive, -4 above the 10 s cap: nothing advanced.⟧
            let rc = cosmos_world_step(world, DT_STEP);
            if rc == -2 || rc == -3 || rc == -4 {
                return fail(world);
            }
            if !measure(world, probe, &mut now) {
                return fail(world);
            }

            // ⟦展开两个角度：跨过环绕点的差值不是旋转。|Unwrap both angles: a difference across the wrap is not a rotation.⟧
            raan_arc += wrap(now.raan - prev.raan);
            argp_arc += wrap(now.argp - prev.argp);
            prev = now;

            let da = (now.a - start.a).abs() / start.a;
            if da > da_max {
                da_max = da;
            }
            let de = (now.e - start.e).abs();
            if de > de_max {
                de_max = de;
            }
            let err = (now.energy - start.energy).abs() / start.energy.abs();
            if err > err_max {
                err_max = err;
            }
            err_last = err;
        }

        let seconds = steps as f64 * DT_STEP;
        let per_day = 86400.0 / seconds;
        let to_deg = 180.0 / PI;

        // ⟦解析：mps-formula spaceflight::perturbation::sgp4_j2_secular_rates。|ANALYTIC: mps-formula spaceflight::perturbation::sgp4_j2_secular_rates.⟧
        let mut n = 0.0;
        if cosmos_mean_motion(MU_EARTH, A_ORBIT, &mut n) != 0 {
            return fail(world);
        }
        let pp = A_ORBIT * (1.0 - E_ORBIT * E_ORBIT);
        let j2f = 1.5 * J2_EARTH * n * (R_EQ / pp).powi(2);
        let r_an = -j2f * INC_RAD.cos();
        let w_an =
            0.75 * J2_EARTH * n * (R_EQ / pp).powi(2) * (5.0 * INC_RAD.cos() * INC_RAD.cos() - 1.0);

        println!(
            "{:<13} degree {}  third bodies {}  mode {}  {} days",
            label, degree, third_bodies as i32, integration, DAYS
        );
        println!(
            "  a {:.9e} m  max |da|/a {:.3e}  max |de| {:.3e}",
            start.a, da_max, de_max
        );
        println!(
            "  node      {:+.6} deg/day  analytic {:+.6}",
            raan_arc * to_deg * per_day,
            r_an * to_deg * 86400.0
        );
        println!(
            "  periapsis {:+.6} deg/day  analytic {:+.6}",
            argp_arc * to_deg * per_day,
            w_an * to_deg * 86400.0
        );
        println!("  energy error last {:.3e}  max {:.3e}", err_last, err_max);

        cosmos_world_destroy(world);
        0
    }
}

fn main() {
    unsafe {
        // ⟦1. 逐阶：同一轨道，引力场截断到 2、3、4、5、6 阶。|1. degree by degree: the same orbit, the field cut at 2, 3, 4, 5, 6.⟧
        for d in 2..=6 {
            if run("harmonics", d, false, 2) != 0 {
                panic!("harmonics {d}");
            }
        }
        // ⟦2. 完整引力场，再加上月球和太阳。|2. the full field with the Moon and the Sun on top.⟧
        if run("with moon+sun", 8, true, 2) != 0 {
            panic!("moon+sun");
        }
        // ⟦3. 同一保守运行在三种辛积分阶数下。|3. the same conservative run under three symplectic orders.⟧
        if run("verlet", 8, false, 1) != 0 {
            panic!("verlet");
        }
        if run("yoshida4", 8, false, 2) != 0 {
            panic!("yoshida4");
        }
        if run("forest-ruth8", 8, false, 4) != 0 {
            panic!("forest-ruth8");
        }
    }
}"##;

/// Orbital perturbations — what changes an orbit over a long run.
///
/// The prose is in `i18n/locales/*.ftl` (`pt-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
/// Every C entry used here is the generated header's, and the two rates the
/// program compares against are the formula crate's `sgp4_j2_secular_rates`.
pub fn PerturbationTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-perturbations", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("pt-tag") } }
                h1 { class: "page-title", { t!("pt-title") } }
                p { class: "page-desc", { t!("pt-desc") } }
            }
            div { class: "page-index", "T·23" }
        }

            // ── Intro ──────────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("pt-intro") } }
            }

            // ── 1. What changes the orbit ──────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("pt-s1-title") } }
                p { class: "p-lead", { t!("pt-s1-p1") } }

                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("pt-s1-th1") } }
                            th { { t!("pt-s1-th2") } }
                            th { { t!("pt-s1-th3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("pt-s1-r1a") } }
                                td { { t!("pt-s1-r1b") } }
                                td { { t!("pt-s1-r1c") } }
                            }
                            tr {
                                td { { t!("pt-s1-r2a") } }
                                td { { t!("pt-s1-r2b") } }
                                td { { t!("pt-s1-r2c") } }
                            }
                            tr {
                                td { { t!("pt-s1-r3a") } }
                                td { { t!("pt-s1-r3b") } }
                                td { { t!("pt-s1-r3c") } }
                            }
                            tr {
                                td { { t!("pt-s1-r4a") } }
                                td { { t!("pt-s1-r4b") } }
                                td { { t!("pt-s1-r4c") } }
                            }
                        }
                    }
                }

                p { class: "p-muted", { t!("pt-s1-p2") } }
                p { class: "p-muted", { t!("pt-s1-p3") } }

                div { class: "callout-note",
                    p { { t!("pt-s1-p4") } }
                }
            }

            // ── 2. The world and the degree ────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("pt-s2-title") } }
                p { class: "p-lead", { t!("pt-s2-p1") } }

                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(PT_WORLD_C) } } }
                }

                p { class: "p-muted", { t!("pt-s2-p2") } }

                div { class: "callout-note",
                    p { { t!("pt-s2-note") } }
                }

                p { class: "p-muted", { t!("pt-s2-p3") } }
            }

            // ── 3. The Moon and the Sun ────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("pt-s3-title") } }
                p { class: "p-lead", { t!("pt-s3-p1") } }

                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(PT_THIRD_C) } } }
                }

                p { class: "p-muted", { t!("pt-s3-p2") } }
                p { class: "p-muted", { t!("pt-s3-p3") } }
                p { class: "p-muted", { t!("pt-s3-p4") } }
            }

            // ── 4. Read-back and the analytic rates ────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("pt-s4-title") } }
                p { class: "p-lead", { t!("pt-s4-p1") } }

                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(PT_ELEMENTS_C) } } }
                }

                p { class: "p-muted", { t!("pt-s4-p2") } }

                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(PT_RATES_C) } } }
                }

                p { class: "p-muted", { t!("pt-s4-p3") } }
                p { class: "p-muted", { t!("pt-s4-p4") } }
            }

            // ── 5. Step options and the energy bound ───────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("pt-s5-title") } }
                p { class: "p-lead", { t!("pt-s5-p1") } }

                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(PT_LOOP_C) } } }
                }

                p { class: "p-muted", { t!("pt-s5-p2") } }

                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("pt-s5-th1") } }
                            th { { t!("pt-s5-th2") } }
                            th { { t!("pt-s5-th3") } }
                        } }
                        tbody {
                            tr { td { "0" } td { "RapierForce" } td { { t!("pt-s5-r1") } } }
                            tr { td { "1" } td { "Verlet" } td { { t!("pt-s5-r2") } } }
                            tr { td { "2" } td { "Yoshida4" } td { { t!("pt-s5-r3") } } }
                            tr { td { "3" } td { "Yoshida4Kahan" } td { { t!("pt-s5-r4") } } }
                            tr { td { "4" } td { "ForestRuth8" } td { { t!("pt-s5-r5") } } }
                            tr { td { "5" } td { "ForestRuth8Kahan" } td { { t!("pt-s5-r6") } } }
                        }
                    }
                }

                p { class: "p-muted", { t!("pt-s5-p3") } }
            }

            // ── 6. The complete long run ───────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("pt-s6-title") } }
                p { class: "p-lead", { t!("pt-s6-p1") } }

                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(PT_RUN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(PT_RUN_C_JNI) } } }
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(PT_RUN_C_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(PT_RUN_C_RUST) } } }
                }

                p { class: "p-muted", { t!("pt-s6-p2") } }
            }

        }
    }
}
