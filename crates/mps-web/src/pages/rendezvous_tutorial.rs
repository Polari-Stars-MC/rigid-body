use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets are one program in order - the complete listing at the end
// contains each of them - and they live in module-level constants: a literal
// inside `rsx!` is parsed as a format string, so every brace in C would start
// an interpolation. The formula-layer constant is a Rust block: the C program
// includes cosmos.h only, because rigid_body.h typedefs struct Bool as well
// and the two headers cannot share a translation unit.

const RZ_PHASE_C: &str = r##"    /* ⟦转移所需的导引角，然后等待相位达到它。|The lead angle the transfer needs, then wait for the phase to reach it.⟧
       ⟦一步漂移为 2.35197e-5 rad，因此点火发生在 164.6 m 以内。|One step of drift is 2.35197e-5 rad, so the burn fires within 164.6 m.⟧ */
    double a_t = 0.5 * (R_C + R_T);
    double t_tr = 3.141592653589793 * sqrt(a_t * a_t * a_t / MU);
    double n_t = 0.0;
    if (cosmos_mean_motion(MU, R_T, &n_t) != 0) return 1;
    double lead = 3.141592653589793 - n_t * t_tr;   /* ⟦0.0335997 rad|0.0335997 rad⟧ */

    struct Vec3 pc, vpc, pt, vpt;
    double phi = 0.0;
    int steps = 0;
    for (; steps < 40000; steps++) {
        if (cosmos_body_translation_out(w, chaser, &pc) != 1) return 1;
        if (cosmos_body_translation_out(w, target, &pt) != 1) return 1;
        phi = atan2(pt.y, pt.x) - atan2(pc.y, pc.x);
        if (phi < 0.0) phi += 6.283185307179586;
        if (phi <= lead) break;
        if (cosmos_world_step(w, DT) < 0) return 1;
    }
    if (steps >= 40000) return 1;
    printf("phase %d steps, %.0f s, target lead %.4f deg\n", steps, steps * DT,
           phi * 57.29577951308232);
"##;

const RZ_TRANSFER_C: &str = r##"/* ⟦一次 (dvx, dvy, dvz) 脉冲。反解点火步，使其|One impulse of (dvx, dvy, dvz). The burn step is inverted so that its⟧
   ⟦平均质量规则正好产生这个 delta-v：consumed = m dv / (Isp g0 +|average-mass rule buys exactly this delta-v: consumed = m dv / (Isp g0 +⟧
   ⟦dv / 2)，而单步质量流量就是该值除以 dt。|dv / 2), and the mass flow over one step is that over dt.⟧ */
static int burn(struct CosmosWorld *w, uint64_t body, double dvx, double dvy,
                double dvz, double *mass)
{
    double dv = sqrt(dvx * dvx + dvy * dvy + dvz * dvz);
    struct Vec3 dir = { dvx, dvy, dvz };   /* ⟦在入口内归一化|normalised inside the entry⟧ */
    if (dv <= 0.0) return 1;
    double m = cosmos_body_mass(w, body);
    if (!(m > M_DRY)) return 0;
    double consumed = m * dv / (ISP * G0 + 0.5 * dv);
    if (consumed > m - M_DRY) consumed = m - M_DRY;
    return cosmos_apply_body_burn(w, body, M_DRY, ISP, consumed / DT, dir, DT,
                                  mass) == 0;
}

    /* ⟦出发：引擎自带的转移入口沿 v 增加 dv1。|Departure: the engine's own transfer entry adds dv1 along v.⟧ */
    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    struct Vec3 departure;
    if (cosmos_hohmann_departure_velocity(MU, R_C, R_T, vpc, &departure) != 0)
        return 1;
    double dv1 = sqrt((departure.x - vpc.x) * (departure.x - vpc.x) +
                      (departure.y - vpc.y) * (departure.y - vpc.y) +
                      (departure.z - vpc.z) * (departure.z - vpc.z));
    if (!burn(w, chaser, departure.x - vpc.x, departure.y - vpc.y,
              departure.z - vpc.z, &mass)) return 1;
    printf("departure %.3f m/s, mass %.2f kg\n", dv1, mass);

    /* ⟦滑行半个转移椭圆，然后匹配速度向量。|Coast half the transfer ellipse, then match the velocity vector.⟧ */
    int coast = (int)(t_tr + 0.5);              /* ⟦2 883 步，每步 1 s|2 883 steps of 1 s⟧ */
    for (int i = 0; i < coast; i++)
        if (cosmos_world_step(w, DT) < 0) return 1;
    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    if (cosmos_body_linvel_out(w, target, &vpt) != 1) return 1;
    double dv2 = sqrt((vpt.x - vpc.x) * (vpt.x - vpc.x) +
                      (vpt.y - vpc.y) * (vpt.y - vpc.y) +
                      (vpt.z - vpc.z) * (vpt.z - vpc.z));
    if (!burn(w, chaser, vpt.x - vpc.x, vpt.y - vpc.y, vpt.z - vpc.z, &mass))
        return 1;
    printf("arrival %.3f m/s, mass %.2f kg\n", dv2, mass);
"##;

const RZ_FORMULA_RUST: &str = r##"use mps_formula::celestial_data::EARTH_GM;
use mps_formula::ffi::{CwState, Vec3};
use mps_formula::spaceflight::{
    cw_derivative, docking_buffer_energy, docking_glideslope_command,
    phasing_orbit_semi_major_axis, rendezvous_phase_angle,
};

let r_c = 6.9e6;
let r_t = 7.0e6;
let n_t = (EARTH_GM / (r_t * r_t * r_t)).sqrt();
let period_t = std::f64::consts::TAU / n_t;

// ⟦转移所需的导引角：pi - n_t t_tr = 0.0335997 rad。|The lead angle the transfer needs: pi - n_t t_tr = 0.0335997 rad.⟧
let lead = rendezvous_phase_angle(EARTH_GM, r_c, r_t).expect("positive radii");

// ⟦相位调整必须消除的量：10 deg 减去该导引角，即 0.1409332 rad。负|What phasing must erase: 10 deg minus that lead, 0.1409332 rad. A negative⟧
// ⟦角度表示追赶方向，一整圈产生 6 894 930 m。|angle is the catch-up direction, and one revolution gives 6 894 930 m.⟧
let phase = 10.0_f64.to_radians() - lead;
let a_ph = phasing_orbit_semi_major_axis(EARTH_GM, period_t, -phase)
    .expect("finite input");

// ⟦接近过程的 CW 流：RK4，每秒一步，从 2 000 m 示例的|The CW flow of the approach: RK4, one step per second, from the post-burn⟧
// ⟦点火后状态开始。|state of the 2 000 m example.⟧
let f = |s: [f64; 6]| -> [f64; 6] {
    let d = cw_derivative(
        CwState {
            position: Vec3 { x: s[0], y: s[1], z: s[2] },
            velocity: Vec3 { x: s[3], y: s[4], z: s[5] },
        },
        n_t,
    )
    .expect("finite state and mean motion");
    [d.velocity.x, d.velocity.y, d.velocity.z,
     d.acceleration.x, d.acceleration.y, d.acceleration.z]
};
let mut s = [0.0, -2000.0, 0.0, -1.713882, 1.625720, 0.0];
for _ in 0..900 {
    let k1 = f(s);
    let k2 = f(std::array::from_fn(|i| s[i] + 0.5 * k1[i]));
    let k3 = f(std::array::from_fn(|i| s[i] + 0.5 * k2[i]));
    let k4 = f(std::array::from_fn(|i| s[i] + k3[i]));
    s = std::array::from_fn(|i| s[i] + (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) / 6.0);
}
println!("lead {lead:.7} rad, phasing a {a_ph:.0} m");
println!("after 900 s: x {:.4} m, y {:.4} m, vx {:.4} m/s, vy {:.4} m/s",
         s[0], s[1], s[3], s[4]);

// ⟦对接走廊：30 m，斜率 0.003，上限 0.10 m/s。|The docking corridor: 30 m, slope 0.003, cap 0.10 m/s.⟧
let near = docking_glideslope_command(30.0, 0.003, 0.10).expect("finite input");
let far = docking_glideslope_command(2000.0, 0.003, 0.10).expect("finite input");
let energy = docking_buffer_energy(0.09, 800.0, 0.2, 0.8).expect("finite input");
println!("glide {near:.2} m/s and {far:.2} m/s, buffer {energy:.2} J");

// ⟦导引角 0.0335997 rad，相位轨道 a 6894930 m|lead 0.0335997 rad, phasing a 6894930 m⟧
// ⟦900 s 后：x 0.0002 m，y -30.0004 m，vx 1.7139 m/s，vy 1.6257 m/s|after 900 s: x 0.0002 m, y -30.0004 m, vx 1.7139 m/s, vy 1.6257 m/s⟧
// ⟦滑行 -0.09 m/s 和 -0.10 m/s，缓冲 4.05 J|glide -0.09 m/s and -0.10 m/s, buffer 4.05 J⟧
"##;

const RZ_APPROACH_C: &str = r##"struct Hill {
    double ux, uy, uz;                  /* ⟦沿半径向外|out along the radius⟧ */
    double tx, ty, tz;                  /* ⟦沿目标速度方向|along the target's velocity⟧ */
    double hx, hy, hz;                  /* ⟦垂直于轨道平面|across the orbit plane⟧ */
};

static int hill_frame(const struct Vec3 *pt, const struct Vec3 *vt, struct Hill *f)
{
    double rl = sqrt(pt->x * pt->x + pt->y * pt->y + pt->z * pt->z);
    double vl = sqrt(vt->x * vt->x + vt->y * vt->y + vt->z * vt->z);
    if (!(rl > 0.0) || !(vl > 0.0)) return 0;
    f->ux = pt->x / rl; f->uy = pt->y / rl; f->uz = pt->z / rl;
    f->tx = vt->x / vl; f->ty = vt->y / vl; f->tz = vt->z / vl;
    f->hx = f->uy * f->tz - f->uz * f->ty;
    f->hy = f->uz * f->tx - f->ux * f->tz;
    f->hz = f->ux * f->ty - f->uy * f->tx;
    return 1;
}

/* ⟦Hill 坐标系中的相对状态：x 向外，y 沿运动方向，z 横向。该坐标系|The relative state in the Hill frame: x out, y along, z across. The frame⟧
   ⟦以 n 旋转，因此世界速度差先减去 omega x rho。|turns at n, so the world velocity difference loses omega x rho first.⟧ */
static void relative_state(const struct Vec3 *pc, const struct Vec3 *vc,
                           const struct Vec3 *pt, const struct Vec3 *vt,
                           double n, const struct Hill *f, double out[6])
{
    double rx = pc->x - pt->x, ry = pc->y - pt->y, rz = pc->z - pt->z;
    double dx = vc->x - vt->x, dy = vc->y - vt->y, dz = vc->z - vt->z;
    double wx = n * f->hx, wy = n * f->hy, wz = n * f->hz;
    double cx = wy * rz - wz * ry;      /* ⟦omega x rho|omega x rho⟧ */
    double cy = wz * rx - wx * rz;
    double cz = wx * ry - wy * rx;
    dx -= cx; dy -= cy; dz -= cz;
    out[0] = rx * f->ux + ry * f->uy + rz * f->uz;
    out[1] = rx * f->tx + ry * f->ty + rz * f->tz;
    out[2] = rx * f->hx + ry * f->hy + rz * f->hz;
    out[3] = dx * f->ux + dy * f->uy + dz * f->uz;
    out[4] = dx * f->tx + dy * f->ty + dz * f->tz;
    out[5] = dx * f->hx + dy * f->hy + dz * f->hz;
}

static double range_of(const struct Vec3 *pc, const struct Vec3 *pt)
{
    double rx = pc->x - pt->x, ry = pc->y - pt->y, rz = pc->z - pt->z;
    return sqrt(rx * rx + ry * ry + rz * rz);
}

/* ⟦距离缩小时为正。坐标系旋转会从中消去：omega|Positive when the range shrinks. The frame rotation drops out of it: omega⟧
   ⟦x rho 在 rho 方向上没有分量。|x rho has no component along rho.⟧ */
static double closing_rate(const struct Vec3 *pc, const struct Vec3 *vc,
                           const struct Vec3 *pt, const struct Vec3 *vt)
{
    double rx = pc->x - pt->x, ry = pc->y - pt->y, rz = pc->z - pt->z;
    double dx = vc->x - vt->x, dy = vc->y - vt->y, dz = vc->z - vt->z;
    double r = sqrt(rx * rx + ry * ry + rz * rz);
    if (!(r > 0.0)) return 0.0;
    return -(rx * dx + ry * dy + rz * dz) / r;
}

    /* ⟦接近：在 Hill 坐标系中用 CW 状态矩阵进行规划。|The approach: plan in the Hill frame with the CW state matrix.⟧ */
    if (cosmos_body_translation_out(w, target, &pt) != 1) return 1;
    if (cosmos_body_linvel_out(w, target, &vpt) != 1) return 1;
    if (cosmos_body_translation_out(w, chaser, &pc) != 1) return 1;
    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    struct Hill f;
    if (!hill_frame(&pt, &vpt, &f)) return 1;
    double s0[6], s1[6];
    relative_state(&pc, &vpc, &pt, &vpt, n_t, &f, s0);
    printf("after the transfer: range %.1f m, x %.1f y %.1f z %.1f\n",
           range_of(&pc, &pt), s0[0], s0[1], s0[2]);

    double th = n_t * T_APP, c = cos(th), s = sin(th);
    double r00 = 4.0 - 3.0 * c;                 /* ⟦Phi_rr 第 1 行，第 1 列|Phi_rr row 1, column 1⟧ */
    double r10 = 6.0 * (s - th);                /* ⟦Phi_rr 第 2 行，第 1 列|Phi_rr row 2, column 1⟧ */
    double b0 = 0.0 - r00 * s0[0];
    double b1 = -STANDOFF - (r10 * s0[0] + s0[1]);
    double p00 = s / n_t;                       /* ⟦Phi_rv 第 1 行，第 1 列|Phi_rv row 1, column 1⟧ */
    double p01 = 2.0 * (1.0 - c) / n_t;         /* ⟦Phi_rv 第 1 行，第 2 列|Phi_rv row 1, column 2⟧ */
    double p10 = -p01;
    double p11 = 4.0 * s / n_t - 3.0 * T_APP;   /* ⟦Phi_rv 第 2 行，第 2 列|Phi_rv row 2, column 2⟧ */
    double det = p00 * p11 - p01 * p10;
    double v0x = (b0 * p11 - p01 * b1) / det;
    double v0y = (p00 * b1 - b0 * p10) / det;
    double v0z = -s0[2] * c * n_t / s;          /* ⟦z(T) = z c + (vz / n) s|z(T) = z c + (vz / n) s⟧ */

    double ax = v0x - s0[3], ay = v0y - s0[4], az = v0z - s0[5];
    printf("approach impulse %.3f m/s\n", sqrt(ax * ax + ay * ay + az * az));
    if (!burn(w, chaser, ax * f.ux + ay * f.tx + az * f.hx,
              ax * f.uy + ay * f.ty + az * f.hy,
              ax * f.uz + ay * f.tz + az * f.hz, &mass)) return 1;

    /* ⟦飞完接近段，按旋转坐标系速度制动，然后检查。|Fly the approach, brake on the rotating-frame velocity, then check.⟧ */
    int app = (int)(T_APP / DT + 0.5);
    for (int i = 0; i < app; i++)
        if (cosmos_world_step(w, DT) < 0) return 1;
    if (cosmos_body_translation_out(w, target, &pt) != 1) return 1;
    if (cosmos_body_linvel_out(w, target, &vpt) != 1) return 1;
    if (cosmos_body_translation_out(w, chaser, &pc) != 1) return 1;
    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    if (!hill_frame(&pt, &vpt, &f)) return 1;
    relative_state(&pc, &vpc, &pt, &vpt, n_t, &f, s1);
    printf("stand-off: range %.1f m, closing %.3f m/s\n",
           range_of(&pc, &pt), closing_rate(&pc, &vpc, &pt, &vpt));
    if (!burn(w, chaser,
              -(s1[3] * f.ux + s1[4] * f.tx + s1[5] * f.hx),
              -(s1[3] * f.uy + s1[4] * f.ty + s1[5] * f.hy),
              -(s1[3] * f.uz + s1[4] * f.tz + s1[5] * f.hz), &mass)) return 1;

    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    double range = range_of(&pc, &pt);
    double closing = closing_rate(&pc, &vpc, &pt, &vpt);
    printf("dock check: range %.1f m (limit 50), closing %.3f m/s (limit 0.10),"
           " mass %.2f kg\n", range, closing, mass);
    cosmos_world_destroy(w);
    if (range > 50.0 || fabs(closing) > 0.10) {
        printf("dock check failed\n");
        return 1;
    }
    printf("docked\n");
    return 0;
"##;

const RZ_FULL_C: &str = r##"/* ⟦rendezvous.c——追踪器在低地球轨道与目标会合：相位轨道|rendezvous.c - a chaser meets a target in low Earth orbit: a phasing orbit⟧
   ⟦追上目标，类 Hohmann 转移缩小间距，Clohessy-Wiltshire|catches up, a Hohmann-style transfer closes the gap, a Clohessy-Wiltshire⟧
   ⟦接近段闭合最后几米，距离与接近速率检查决定|approach closes the last metres, and a range and closing-rate check decides⟧
   ⟦是否对接。构建：cc rendezvous.c -lm -l:libmps.so|the docking. Build: cc rendezvous.c -lm -l:libmps.so⟧
⟦|⟧
   ⟦仅包含 cosmos.h：rigid_body.h 也 typedef 了 struct Bool，因此这两个|cosmos.h only: rigid_body.h typedefs struct Bool as well, so the two⟧
   ⟦已发布头文件不能共用同一个翻译单元。公式层——|published headers cannot share a translation unit. The formula layer -⟧
   ⟦相位、Clohessy-Wiltshire、对接——就是本页的 Rust 代码块。|phasing, Clohessy-Wiltshire, docking - is the Rust block on this page.⟧ */
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU       3.986004415e14      /* ⟦m^3/s^2, EARTH_GM|m^3/s^2, EARTH_GM⟧ */
#define R_T      7.0e6               /* ⟦m，目标的圆轨道|m, the target's circle⟧ */
#define R_C      6.9e6               /* ⟦m，追踪器的入轨圆|m, the chaser's insertion circle⟧ */
#define PHASE    0.17453292519943295 /* ⟦rad，在目标后方 10 deg|rad, 10 deg behind the target⟧ */
#define DT       1.0                 /* ⟦s，一个世界步和一个点火步|s, one world step and one burn step⟧ */
#define ISP      300.0               /* ⟦s|s⟧ */
#define G0       9.80665             /* ⟦m/s^2，标准重力|m/s^2, standard gravity⟧ */
#define M_DRY    800.0               /* ⟦kg|kg⟧ */
#define M_PROP   200.0               /* ⟦kg|kg⟧ */
#define M_TGT    4000.0              /* ⟦kg|kg⟧ */
#define STANDOFF 30.0                /* ⟦在目标后方 m|m behind the target⟧ */
#define T_APP    900.0               /* ⟦s，接近飞行时间|s, the approach flight time⟧ */

struct Hill {
    double ux, uy, uz;                  /* ⟦沿半径向外|out along the radius⟧ */
    double tx, ty, tz;                  /* ⟦沿目标速度方向|along the target's velocity⟧ */
    double hx, hy, hz;                  /* ⟦垂直于轨道平面|across the orbit plane⟧ */
};

static int hill_frame(const struct Vec3 *pt, const struct Vec3 *vt, struct Hill *f)
{
    double rl = sqrt(pt->x * pt->x + pt->y * pt->y + pt->z * pt->z);
    double vl = sqrt(vt->x * vt->x + vt->y * vt->y + vt->z * vt->z);
    if (!(rl > 0.0) || !(vl > 0.0)) return 0;
    f->ux = pt->x / rl; f->uy = pt->y / rl; f->uz = pt->z / rl;
    f->tx = vt->x / vl; f->ty = vt->y / vl; f->tz = vt->z / vl;
    f->hx = f->uy * f->tz - f->uz * f->ty;
    f->hy = f->uz * f->tx - f->ux * f->tz;
    f->hz = f->ux * f->ty - f->uy * f->tx;
    return 1;
}

/* ⟦Hill 坐标系中的相对状态：x 向外，y 沿运动方向，z 横向。该坐标系|The relative state in the Hill frame: x out, y along, z across. The frame⟧
   ⟦以 n 旋转，因此世界速度差先减去 omega x rho。|turns at n, so the world velocity difference loses omega x rho first.⟧ */
static void relative_state(const struct Vec3 *pc, const struct Vec3 *vc,
                           const struct Vec3 *pt, const struct Vec3 *vt,
                           double n, const struct Hill *f, double out[6])
{
    double rx = pc->x - pt->x, ry = pc->y - pt->y, rz = pc->z - pt->z;
    double dx = vc->x - vt->x, dy = vc->y - vt->y, dz = vc->z - vt->z;
    double wx = n * f->hx, wy = n * f->hy, wz = n * f->hz;
    double cx = wy * rz - wz * ry;      /* ⟦omega x rho|omega x rho⟧ */
    double cy = wz * rx - wx * rz;
    double cz = wx * ry - wy * rx;
    dx -= cx; dy -= cy; dz -= cz;
    out[0] = rx * f->ux + ry * f->uy + rz * f->uz;
    out[1] = rx * f->tx + ry * f->ty + rz * f->tz;
    out[2] = rx * f->hx + ry * f->hy + rz * f->hz;
    out[3] = dx * f->ux + dy * f->uy + dz * f->uz;
    out[4] = dx * f->tx + dy * f->ty + dz * f->tz;
    out[5] = dx * f->hx + dy * f->hy + dz * f->hz;
}

static double range_of(const struct Vec3 *pc, const struct Vec3 *pt)
{
    double rx = pc->x - pt->x, ry = pc->y - pt->y, rz = pc->z - pt->z;
    return sqrt(rx * rx + ry * ry + rz * rz);
}

/* ⟦距离缩小时为正。坐标系旋转会从中消去：omega|Positive when the range shrinks. The frame rotation drops out of it: omega⟧
   ⟦x rho 在 rho 方向上没有分量。|x rho has no component along rho.⟧ */
static double closing_rate(const struct Vec3 *pc, const struct Vec3 *vc,
                           const struct Vec3 *pt, const struct Vec3 *vt)
{
    double rx = pc->x - pt->x, ry = pc->y - pt->y, rz = pc->z - pt->z;
    double dx = vc->x - vt->x, dy = vc->y - vt->y, dz = vc->z - vt->z;
    double r = sqrt(rx * rx + ry * ry + rz * rz);
    if (!(r > 0.0)) return 0.0;
    return -(rx * dx + ry * dy + rz * dz) / r;
}

/* ⟦一次 (dvx, dvy, dvz) 脉冲。反解点火步，使其|One impulse of (dvx, dvy, dvz). The burn step is inverted so that its⟧
   ⟦平均质量规则正好产生这个 delta-v：consumed = m dv / (Isp g0 +|average-mass rule buys exactly this delta-v: consumed = m dv / (Isp g0 +⟧
   ⟦dv / 2)，而单步质量流量就是该值除以 dt。|dv / 2), and the mass flow over one step is that over dt.⟧ */
static int burn(struct CosmosWorld *w, uint64_t body, double dvx, double dvy,
                double dvz, double *mass)
{
    double dv = sqrt(dvx * dvx + dvy * dvy + dvz * dvz);
    struct Vec3 dir = { dvx, dvy, dvz };   /* ⟦在入口内归一化|normalised inside the entry⟧ */
    if (dv <= 0.0) return 1;
    double m = cosmos_body_mass(w, body);
    if (!(m > M_DRY)) return 0;
    double consumed = m * dv / (ISP * G0 + 0.5 * dv);
    if (consumed > m - M_DRY) consumed = m - M_DRY;
    return cosmos_apply_body_burn(w, body, M_DRY, ISP, consumed / DT, dir, DT,
                                  mass) == 0;
}

int main(void)
{
    /* ⟦1. 一个世界，地球是唯一的引力场：0 阶即质点。|1. One world, Earth as the only field: degree 0 is a point mass.⟧ */
    struct CosmosWorld *w = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (w == NULL) return 1;
    if (!cosmos_world_set_central_body(w, 3)) return 1;
    if (cosmos_world_add_celestial(w, 3, 0) < 0) return 1;

    /* ⟦2. 目标运行在 7 000 km 圆轨道上；追踪器低 100 km，且|2. The target runs the 7 000 km circle; the chaser is 100 km lower and⟧
          ⟦落后它 10 deg，因此较短的周期会闭合该夹角。|10 deg behind it, so its shorter period closes the angle.⟧ */
    double v_t = sqrt(MU / R_T), v_c = sqrt(MU / R_C);
    uint64_t target = cosmos_world_insert_body(w,
        cosmos_satellite_builder(M_TGT, R_T, 0.0, 0.0, 0.0, v_t, 0.0, 5.0));
    uint64_t chaser = cosmos_world_insert_body(w,
        cosmos_satellite_builder(M_DRY + M_PROP, R_C * cos(PHASE),
            -R_C * sin(PHASE), 0.0, v_c * sin(PHASE), v_c * cos(PHASE), 0.0,
            5.0));
    if (target == 0 || chaser == 0) return 1;
    double mass = M_DRY + M_PROP;

    /* ⟦3. 转移所需的导引角，然后等待相位。|3. The lead angle the transfer needs, then wait for the phase.⟧ */
    double a_t = 0.5 * (R_C + R_T);
    double t_tr = 3.141592653589793 * sqrt(a_t * a_t * a_t / MU);
    double n_t = 0.0;
    if (cosmos_mean_motion(MU, R_T, &n_t) != 0) return 1;
    double lead = 3.141592653589793 - n_t * t_tr;   /* ⟦0.0335997 rad|0.0335997 rad⟧ */

    struct Vec3 pc, vpc, pt, vpt;
    double phi = 0.0;
    int steps = 0;
    for (; steps < 40000; steps++) {
        if (cosmos_body_translation_out(w, chaser, &pc) != 1) return 1;
        if (cosmos_body_translation_out(w, target, &pt) != 1) return 1;
        phi = atan2(pt.y, pt.x) - atan2(pc.y, pc.x);
        if (phi < 0.0) phi += 6.283185307179586;
        if (phi <= lead) break;
        if (cosmos_world_step(w, DT) < 0) return 1;
    }
    if (steps >= 40000) return 1;
    printf("phase %d steps, %.0f s, target lead %.4f deg\n", steps, steps * DT,
           phi * 57.29577951308232);

    /* ⟦4. 出发：引擎自带的转移入口沿 v 增加 dv1。|4. Departure: the engine's own transfer entry adds dv1 along v.⟧ */
    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    struct Vec3 departure;
    if (cosmos_hohmann_departure_velocity(MU, R_C, R_T, vpc, &departure) != 0)
        return 1;
    double dv1 = sqrt((departure.x - vpc.x) * (departure.x - vpc.x) +
                      (departure.y - vpc.y) * (departure.y - vpc.y) +
                      (departure.z - vpc.z) * (departure.z - vpc.z));
    if (!burn(w, chaser, departure.x - vpc.x, departure.y - vpc.y,
              departure.z - vpc.z, &mass)) return 1;
    printf("departure %.3f m/s, mass %.2f kg\n", dv1, mass);

    /* ⟦5. 滑行半个转移椭圆，然后匹配速度向量。|5. Coast half the transfer ellipse, then match the velocity vector.⟧ */
    int coast = (int)(t_tr + 0.5);              /* ⟦2 883 步，每步 1 s|2 883 steps of 1 s⟧ */
    for (int i = 0; i < coast; i++)
        if (cosmos_world_step(w, DT) < 0) return 1;
    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    if (cosmos_body_linvel_out(w, target, &vpt) != 1) return 1;
    double dv2 = sqrt((vpt.x - vpc.x) * (vpt.x - vpc.x) +
                      (vpt.y - vpc.y) * (vpt.y - vpc.y) +
                      (vpt.z - vpc.z) * (vpt.z - vpc.z));
    if (!burn(w, chaser, vpt.x - vpc.x, vpt.y - vpc.y, vpt.z - vpc.z, &mass))
        return 1;
    printf("arrival %.3f m/s, mass %.2f kg\n", dv2, mass);

    /* ⟦6. 接近：在 Hill 坐标系中用 CW 状态矩阵进行规划。|6. The approach: plan in the Hill frame with the CW state matrix.⟧ */
    if (cosmos_body_translation_out(w, target, &pt) != 1) return 1;
    if (cosmos_body_linvel_out(w, target, &vpt) != 1) return 1;
    if (cosmos_body_translation_out(w, chaser, &pc) != 1) return 1;
    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    struct Hill f;
    if (!hill_frame(&pt, &vpt, &f)) return 1;
    double s0[6], s1[6];
    relative_state(&pc, &vpc, &pt, &vpt, n_t, &f, s0);
    printf("after the transfer: range %.1f m, x %.1f y %.1f z %.1f\n",
           range_of(&pc, &pt), s0[0], s0[1], s0[2]);

    double th = n_t * T_APP, c = cos(th), s = sin(th);
    double r00 = 4.0 - 3.0 * c;                 /* ⟦Phi_rr 第 1 行，第 1 列|Phi_rr row 1, column 1⟧ */
    double r10 = 6.0 * (s - th);                /* ⟦Phi_rr 第 2 行，第 1 列|Phi_rr row 2, column 1⟧ */
    double b0 = 0.0 - r00 * s0[0];
    double b1 = -STANDOFF - (r10 * s0[0] + s0[1]);
    double p00 = s / n_t;                       /* ⟦Phi_rv 第 1 行，第 1 列|Phi_rv row 1, column 1⟧ */
    double p01 = 2.0 * (1.0 - c) / n_t;         /* ⟦Phi_rv 第 1 行，第 2 列|Phi_rv row 1, column 2⟧ */
    double p10 = -p01;
    double p11 = 4.0 * s / n_t - 3.0 * T_APP;   /* ⟦Phi_rv 第 2 行，第 2 列|Phi_rv row 2, column 2⟧ */
    double det = p00 * p11 - p01 * p10;
    double v0x = (b0 * p11 - p01 * b1) / det;
    double v0y = (p00 * b1 - b0 * p10) / det;
    double v0z = -s0[2] * c * n_t / s;          /* ⟦z(T) = z c + (vz / n) s|z(T) = z c + (vz / n) s⟧ */

    double ax = v0x - s0[3], ay = v0y - s0[4], az = v0z - s0[5];
    printf("approach impulse %.3f m/s\n", sqrt(ax * ax + ay * ay + az * az));
    if (!burn(w, chaser, ax * f.ux + ay * f.tx + az * f.hx,
              ax * f.uy + ay * f.ty + az * f.hy,
              ax * f.uz + ay * f.tz + az * f.hz, &mass)) return 1;

    /* ⟦7. 飞完接近段，按旋转坐标系速度制动，然后检查。|7. Fly the approach, brake on the rotating-frame velocity, then check.⟧ */
    int app = (int)(T_APP / DT + 0.5);
    for (int i = 0; i < app; i++)
        if (cosmos_world_step(w, DT) < 0) return 1;
    if (cosmos_body_translation_out(w, target, &pt) != 1) return 1;
    if (cosmos_body_linvel_out(w, target, &vpt) != 1) return 1;
    if (cosmos_body_translation_out(w, chaser, &pc) != 1) return 1;
    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    if (!hill_frame(&pt, &vpt, &f)) return 1;
    relative_state(&pc, &vpc, &pt, &vpt, n_t, &f, s1);
    printf("stand-off: range %.1f m, closing %.3f m/s\n",
           range_of(&pc, &pt), closing_rate(&pc, &vpc, &pt, &vpt));
    if (!burn(w, chaser,
              -(s1[3] * f.ux + s1[4] * f.tx + s1[5] * f.hx),
              -(s1[3] * f.uy + s1[4] * f.ty + s1[5] * f.hy),
              -(s1[3] * f.uz + s1[4] * f.tz + s1[5] * f.hz), &mass)) return 1;

    if (cosmos_body_linvel_out(w, chaser, &vpc) != 1) return 1;
    double range = range_of(&pc, &pt);
    double closing = closing_rate(&pc, &vpc, &pt, &vpt);
    printf("dock check: range %.1f m (limit 50), closing %.3f m/s (limit 0.10),"
           " mass %.2f kg\n", range, closing, mass);
    cosmos_world_destroy(w);
    if (range > 50.0 || fabs(closing) > 0.10) {
        printf("dock check failed\n");
        return 1;
    }
    printf("docked\n");
    return 0;
}
"##;

const RZ_FULL_FFM: &str = r##"// ⟦RendezvousFfm.java——同一个追踪器、同样的四次点火，所有 cosmos|RendezvousFfm.java -- the same chaser, the same four burns, with every cosmos⟧
// ⟦入口都按其 C 名称查找。Hill 坐标系和 Clohessy-Wiltshire 规划|entry looked up by its C name. The Hill frame and the Clohessy-Wiltshire plan⟧
// ⟦在两种语言中都是宿主侧算术；只有调用方式不同。|are host arithmetic in both languages; only the calls change.⟧
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class RendezvousFfm {
    static final Linker LINKER = Linker.nativeLinker();
    static final MemoryLayout VEC3 = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout BOOL = MemoryLayout.structLayout(JAVA_BYTE);   // ⟦struct Bool|struct Bool⟧

    static final double MU       = 3.986004415e14;      // ⟦m^3/s^2, EARTH_GM|m^3/s^2, EARTH_GM⟧
    static final double R_T      = 7.0e6;               // ⟦m，目标的圆轨道|m, the target's circle⟧
    static final double R_C      = 6.9e6;               // ⟦m，追踪器的入轨圆|m, the chaser's insertion circle⟧
    static final double PHASE    = 0.17453292519943295; // ⟦rad，在目标后方 10 deg|rad, 10 deg behind the target⟧
    static final double DT       = 1.0;                 // ⟦s，一个世界步和一个点火步|s, one world step and one burn step⟧
    static final double ISP      = 300.0;               // ⟦s|s⟧
    static final double G0       = 9.80665;             // ⟦m/s^2，标准重力|m/s^2, standard gravity⟧
    static final double M_DRY    = 800.0;               // ⟦kg|kg⟧
    static final double M_PROP   = 200.0;               // ⟦kg|kg⟧
    static final double M_TGT    = 4000.0;              // ⟦kg|kg⟧
    static final double STANDOFF = 30.0;                // ⟦在目标后方 m|m behind the target⟧
    static final double T_APP    = 900.0;               // ⟦s，接近飞行时间|s, the approach flight time⟧

    // ⟦辅助函数调用的入口，在 main 中绑定一次。|The entries the helpers call, bound once in main.⟧
    static MethodHandle worldStep, translationOut, linvelOut, bodyMass, applyBurn, meanMotion;

    static final class Hill {
        double ux, uy, uz;   // ⟦沿半径向外|out along the radius⟧
        double tx, ty, tz;   // ⟦沿目标速度方向|along the target's velocity⟧
        double hx, hy, hz;   // ⟦垂直于轨道平面|across the orbit plane⟧
    }

    static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor descriptor) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), descriptor);
    }

    static double at(MemorySegment s, long offset) {
        return s.get(C_DOUBLE, offset);
    }

    static double[] read(MemorySegment v) {
        return new double[] { at(v, 0), at(v, 8), at(v, 16) };
    }

    static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    static boolean hillFrame(double[] pt, double[] vt, Hill f) {
        double rl = Math.sqrt(pt[0] * pt[0] + pt[1] * pt[1] + pt[2] * pt[2]);
        double vl = Math.sqrt(vt[0] * vt[0] + vt[1] * vt[1] + vt[2] * vt[2]);
        if (!(rl > 0.0) || !(vl > 0.0)) return false;
        f.ux = pt[0] / rl; f.uy = pt[1] / rl; f.uz = pt[2] / rl;
        f.tx = vt[0] / vl; f.ty = vt[1] / vl; f.tz = vt[2] / vl;
        f.hx = f.uy * f.tz - f.uz * f.ty;
        f.hy = f.uz * f.tx - f.ux * f.tz;
        f.hz = f.ux * f.ty - f.uy * f.tx;
        return true;
    }

    // ⟦Hill 坐标系中的相对状态：x 向外，y 沿运动方向，z 横向。该坐标系|The relative state in the Hill frame: x out, y along, z across. The frame⟧
    // ⟦以 n 旋转，因此世界速度差先减去 omega x rho。|turns at n, so the world velocity difference loses omega x rho first.⟧
    static void relativeState(double[] pc, double[] vc, double[] pt, double[] vt,
                              double n, Hill f, double[] out) {
        double rx = pc[0] - pt[0], ry = pc[1] - pt[1], rz = pc[2] - pt[2];
        double dx = vc[0] - vt[0], dy = vc[1] - vt[1], dz = vc[2] - vt[2];
        double wx = n * f.hx, wy = n * f.hy, wz = n * f.hz;
        double cx = wy * rz - wz * ry;      // ⟦omega x rho|omega x rho⟧
        double cy = wz * rx - wx * rz;
        double cz = wx * ry - wy * rx;
        dx -= cx; dy -= cy; dz -= cz;
        out[0] = rx * f.ux + ry * f.uy + rz * f.uz;
        out[1] = rx * f.tx + ry * f.ty + rz * f.tz;
        out[2] = rx * f.hx + ry * f.hy + rz * f.hz;
        out[3] = dx * f.ux + dy * f.uy + dz * f.uz;
        out[4] = dx * f.tx + dy * f.ty + dz * f.tz;
        out[5] = dx * f.hx + dy * f.hy + dz * f.hz;
    }

    static double rangeOf(double[] pc, double[] pt) {
        double rx = pc[0] - pt[0], ry = pc[1] - pt[1], rz = pc[2] - pt[2];
        return Math.sqrt(rx * rx + ry * ry + rz * rz);
    }

    // ⟦距离缩小时为正。坐标系旋转会从中消去：omega|Positive when the range shrinks. The frame rotation drops out of it: omega⟧
    // ⟦x rho 在 rho 方向上没有分量。|x rho has no component along rho.⟧
    static double closingRate(double[] pc, double[] vc, double[] pt, double[] vt) {
        double rx = pc[0] - pt[0], ry = pc[1] - pt[1], rz = pc[2] - pt[2];
        double dx = vc[0] - vt[0], dy = vc[1] - vt[1], dz = vc[2] - vt[2];
        double r = Math.sqrt(rx * rx + ry * ry + rz * rz);
        if (!(r > 0.0)) return 0.0;
        return -(rx * dx + ry * dy + rz * dz) / r;
    }

    // ⟦一次 (dvx, dvy, dvz) 脉冲。反解点火步，使其|One impulse of (dvx, dvy, dvz). The burn step is inverted so that its⟧
    // ⟦平均质量规则正好产生这个 delta-v：consumed = m dv / (Isp g0 +|average-mass rule buys exactly this delta-v: consumed = m dv / (Isp g0 +⟧
    // ⟦dv / 2)，而单步质量流量就是该值除以 dt。|dv / 2), and the mass flow over one step is that over dt.⟧
    static boolean burn(Arena arena, MemorySegment w, long body,
                        double dvx, double dvy, double dvz, double[] mass) throws Throwable {
        double dv = Math.sqrt(dvx * dvx + dvy * dvy + dvz * dvz);
        if (dv <= 0.0) return true;                       // ⟦C 返回 1：无需处理|C returns 1: nothing to do⟧
        double m = (double) bodyMass.invokeExact(w, body);
        if (!(m > M_DRY)) return false;                   // ⟦C 返回 0：燃料耗尽|C returns 0: dry⟧
        double consumed = m * dv / (ISP * G0 + 0.5 * dv);
        if (consumed > m - M_DRY) consumed = m - M_DRY;
        // ⟦struct Vec3 按值传入（在入口内归一化），一个 f64 输出。|struct Vec3 by value in (normalised inside the entry), one f64 out.⟧
        MemorySegment dir = vec(arena, dvx, dvy, dvz);
        MemorySegment outMass = arena.allocate(JAVA_DOUBLE);
        int rc = (int) applyBurn.invokeExact(w, body, M_DRY, ISP, consumed / DT, dir, DT, outMass);
        if (rc == 0) mass[0] = outMass.get(JAVA_DOUBLE, 0L);
        return rc == 0;
    }

    public static void main(String[] args) throws Throwable {
        String probeLib = args[0];                  // ⟦mps_ffm.dll / libmps_ffm.so|mps_ffm.dll / libmps_ffm.so⟧
        String worldLib = args[1];                  // ⟦mps-jni cdylib：mps.dll / libmps.so|the mps-jni cdylib: mps.dll / libmps.so⟧

        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
            SymbolLookup lib   = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

            // ⟦先探测：struct Bool 是一个字节，因此探测调用返回分组|Probe first: struct Bool is one byte, so a probe call returns a group⟧
            // ⟦布局，且句柄以 Arena 作为第一个参数。|layout and the handle takes the arena as its first argument.⟧
            MethodHandle supportsFfm = fn(probe, "abi_supports_ffm",
                    FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle worldCreate = fn(lib, "cosmos_world_create",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_INT, JAVA_INT,
                            JAVA_INT, JAVA_INT, JAVA_DOUBLE));
            MethodHandle setCentralBody = fn(lib, "cosmos_world_set_central_body",
                    FunctionDescriptor.of(JAVA_BYTE, ADDRESS, JAVA_INT));
            MethodHandle addCelestial = fn(lib, "cosmos_world_add_celestial",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT));
            MethodHandle satelliteBuilder = fn(lib, "cosmos_satellite_builder",
                    FunctionDescriptor.of(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle insertBody = fn(lib, "cosmos_world_insert_body",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS));
            MethodHandle hohmann = fn(lib, "cosmos_hohmann_departure_velocity",
                    FunctionDescriptor.of(JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            VEC3, ADDRESS));
            MethodHandle worldDestroy = fn(lib, "cosmos_world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));
            worldStep = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));
            translationOut = fn(lib, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            linvelOut = fn(lib, "cosmos_body_linvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            bodyMass = fn(lib, "cosmos_body_mass",
                    FunctionDescriptor.of(JAVA_DOUBLE, ADDRESS, JAVA_LONG));
            applyBurn = fn(lib, "cosmos_apply_body_burn",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, VEC3, JAVA_DOUBLE, ADDRESS));
            meanMotion = fn(lib, "cosmos_mean_motion",
                    FunctionDescriptor.of(JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));

            // ⟦1. 一个世界，地球是唯一的引力场：0 阶即质点。|1. One world, Earth as the only field: degree 0 is a point mass.⟧
            MemorySegment w = (MemorySegment) worldCreate.invokeExact(DT, 8, 0, 2, 1, 0.0);
            if (w.address() == 0L) throw new IllegalStateException("world");
            if ((byte) setCentralBody.invokeExact(w, 3) == 0)
                throw new IllegalStateException("central body");
            if ((int) addCelestial.invokeExact(w, 3, 0) < 0)
                throw new IllegalStateException("celestial");

            // ⟦2. 目标运行在 7 000 km 圆轨道上；追踪器低 100 km，且|2. The target runs the 7 000 km circle; the chaser is 100 km lower and⟧
            //    ⟦落后它 10 deg，因此较短的周期会闭合该夹角。|10 deg behind it, so its shorter period closes the angle.⟧
            double vT = Math.sqrt(MU / R_T), vC = Math.sqrt(MU / R_C);
            MemorySegment targetBuilder = (MemorySegment) satelliteBuilder.invokeExact(
                    M_TGT, R_T, 0.0, 0.0, 0.0, vT, 0.0, 5.0);
            MemorySegment chaserBuilder = (MemorySegment) satelliteBuilder.invokeExact(
                    M_DRY + M_PROP, R_C * Math.cos(PHASE), -R_C * Math.sin(PHASE), 0.0,
                    vC * Math.sin(PHASE), vC * Math.cos(PHASE), 0.0, 5.0);
            long target = (long) insertBody.invokeExact(w, targetBuilder);
            long chaser = (long) insertBody.invokeExact(w, chaserBuilder);
            if (target == 0L || chaser == 0L) throw new IllegalStateException("insert");
            double[] mass = { M_DRY + M_PROP };

            // ⟦3. 转移所需的导引角，然后等待相位。|3. The lead angle the transfer needs, then wait for the phase.⟧
            double aT = 0.5 * (R_C + R_T);
            double tTr = Math.PI * Math.sqrt(aT * aT * aT / MU);
            MemorySegment nTBuf = arena.allocate(JAVA_DOUBLE);
            if ((int) meanMotion.invokeExact(MU, R_T, nTBuf) != 0)
                throw new IllegalStateException("mean motion");
            double nT = nTBuf.get(JAVA_DOUBLE, 0L);
            double lead = Math.PI - nT * tTr;              // ⟦0.0335997 rad|0.0335997 rad⟧

            MemorySegment pcBuf = arena.allocate(VEC3);
            MemorySegment ptBuf = arena.allocate(VEC3);
            MemorySegment vpcBuf = arena.allocate(VEC3);
            MemorySegment vptBuf = arena.allocate(VEC3);

            double phi = 0.0;
            int steps = 0;
            for (; steps < 40000; steps++) {
                if ((int) translationOut.invokeExact(w, chaser, pcBuf) != 1)
                    throw new IllegalStateException("chaser position");
                if ((int) translationOut.invokeExact(w, target, ptBuf) != 1)
                    throw new IllegalStateException("target position");
                double[] pcNow = read(pcBuf);
                double[] ptNow = read(ptBuf);
                phi = Math.atan2(ptNow[1], ptNow[0]) - Math.atan2(pcNow[1], pcNow[0]);
                if (phi < 0.0) phi += 6.283185307179586;
                if (phi <= lead) break;
                if ((int) worldStep.invokeExact(w, DT) < 0)
                    throw new IllegalStateException("phase step");
            }
            if (steps >= 40000) throw new IllegalStateException("phase never reached");
            System.out.printf("phase %d steps, %.0f s, target lead %.4f deg%n",
                    steps, steps * DT, phi * 57.29577951308232);

            // ⟦4. 出发：引擎自带的转移入口沿 v 增加 dv1。|4. Departure: the engine's own transfer entry adds dv1 along v.⟧
            if ((int) linvelOut.invokeExact(w, chaser, vpcBuf) != 1)
                throw new IllegalStateException("chaser velocity");
            MemorySegment departure = arena.allocate(VEC3);
            if ((int) hohmann.invokeExact(MU, R_C, R_T, vpcBuf, departure) != 0)
                throw new IllegalStateException("hohmann departure");
            double ddx = at(departure, 0) - at(vpcBuf, 0);
            double ddy = at(departure, 8) - at(vpcBuf, 8);
            double ddz = at(departure, 16) - at(vpcBuf, 16);
            double dv1 = Math.sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
            if (!burn(arena, w, chaser, ddx, ddy, ddz, mass))
                throw new IllegalStateException("departure burn");
            System.out.printf("departure %.3f m/s, mass %.2f kg%n", dv1, mass[0]);

            // ⟦5. 滑行半个转移椭圆，然后匹配速度向量。|5. Coast half the transfer ellipse, then match the velocity vector.⟧
            int coast = (int) (tTr + 0.5);              // ⟦2 883 步，每步 1 s|2 883 steps of 1 s⟧
            for (int i = 0; i < coast; i++)
                if ((int) worldStep.invokeExact(w, DT) < 0)
                    throw new IllegalStateException("coast step");
            if ((int) linvelOut.invokeExact(w, chaser, vpcBuf) != 1)
                throw new IllegalStateException("chaser velocity");
            if ((int) linvelOut.invokeExact(w, target, vptBuf) != 1)
                throw new IllegalStateException("target velocity");
            ddx = at(vptBuf, 0) - at(vpcBuf, 0);
            ddy = at(vptBuf, 8) - at(vpcBuf, 8);
            ddz = at(vptBuf, 16) - at(vpcBuf, 16);
            double dv2 = Math.sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
            if (!burn(arena, w, chaser, ddx, ddy, ddz, mass))
                throw new IllegalStateException("arrival burn");
            System.out.printf("arrival %.3f m/s, mass %.2f kg%n", dv2, mass[0]);

            // ⟦6. 接近：在 Hill 坐标系中用 CW 状态矩阵进行规划。|6. The approach: plan in the Hill frame with the CW state matrix.⟧
            if ((int) translationOut.invokeExact(w, target, ptBuf) != 1)
                throw new IllegalStateException("target position");
            if ((int) linvelOut.invokeExact(w, target, vptBuf) != 1)
                throw new IllegalStateException("target velocity");
            if ((int) translationOut.invokeExact(w, chaser, pcBuf) != 1)
                throw new IllegalStateException("chaser position");
            if ((int) linvelOut.invokeExact(w, chaser, vpcBuf) != 1)
                throw new IllegalStateException("chaser velocity");
            double[] pt = read(ptBuf);
            double[] vpt = read(vptBuf);
            double[] pc = read(pcBuf);
            double[] vpc = read(vpcBuf);
            Hill f = new Hill();
            if (!hillFrame(pt, vpt, f)) throw new IllegalStateException("hill frame");
            double[] s0 = new double[6];
            double[] s1 = new double[6];
            relativeState(pc, vpc, pt, vpt, nT, f, s0);
            System.out.printf("after the transfer: range %.1f m, x %.1f y %.1f z %.1f%n",
                    rangeOf(pc, pt), s0[0], s0[1], s0[2]);

            double th = nT * T_APP, c = Math.cos(th), s = Math.sin(th);
            double r00 = 4.0 - 3.0 * c;                 // ⟦Phi_rr 第 1 行，第 1 列|Phi_rr row 1, column 1⟧
            double r10 = 6.0 * (s - th);                // ⟦Phi_rr 第 2 行，第 1 列|Phi_rr row 2, column 1⟧
            double b0 = 0.0 - r00 * s0[0];
            double b1 = -STANDOFF - (r10 * s0[0] + s0[1]);
            double p00 = s / nT;                        // ⟦Phi_rv 第 1 行，第 1 列|Phi_rv row 1, column 1⟧
            double p01 = 2.0 * (1.0 - c) / nT;          // ⟦Phi_rv 第 1 行，第 2 列|Phi_rv row 1, column 2⟧
            double p10 = -p01;
            double p11 = 4.0 * s / nT - 3.0 * T_APP;    // ⟦Phi_rv 第 2 行，第 2 列|Phi_rv row 2, column 2⟧
            double det = p00 * p11 - p01 * p10;
            double v0x = (b0 * p11 - p01 * b1) / det;
            double v0y = (p00 * b1 - b0 * p10) / det;
            double v0z = -s0[2] * c * nT / s;           // ⟦z(T) = z c + (vz / n) s|z(T) = z c + (vz / n) s⟧

            double ax = v0x - s0[3], ay = v0y - s0[4], az = v0z - s0[5];
            System.out.printf("approach impulse %.3f m/s%n",
                    Math.sqrt(ax * ax + ay * ay + az * az));
            if (!burn(arena, w, chaser,
                    ax * f.ux + ay * f.tx + az * f.hx,
                    ax * f.uy + ay * f.ty + az * f.hy,
                    ax * f.uz + ay * f.tz + az * f.hz, mass))
                throw new IllegalStateException("approach burn");

            // ⟦7. 飞完接近段，按旋转坐标系速度制动，然后检查。|7. Fly the approach, brake on the rotating-frame velocity, then check.⟧
            int app = (int) (T_APP / DT + 0.5);
            for (int i = 0; i < app; i++)
                if ((int) worldStep.invokeExact(w, DT) < 0)
                    throw new IllegalStateException("approach step");
            if ((int) translationOut.invokeExact(w, target, ptBuf) != 1)
                throw new IllegalStateException("target position");
            if ((int) linvelOut.invokeExact(w, target, vptBuf) != 1)
                throw new IllegalStateException("target velocity");
            if ((int) translationOut.invokeExact(w, chaser, pcBuf) != 1)
                throw new IllegalStateException("chaser position");
            if ((int) linvelOut.invokeExact(w, chaser, vpcBuf) != 1)
                throw new IllegalStateException("chaser velocity");
            pt = read(ptBuf);
            vpt = read(vptBuf);
            pc = read(pcBuf);
            vpc = read(vpcBuf);
            if (!hillFrame(pt, vpt, f)) throw new IllegalStateException("hill frame");
            relativeState(pc, vpc, pt, vpt, nT, f, s1);
            System.out.printf("stand-off: range %.1f m, closing %.3f m/s%n",
                    rangeOf(pc, pt), closingRate(pc, vpc, pt, vpt));
            if (!burn(arena, w, chaser,
                    -(s1[3] * f.ux + s1[4] * f.tx + s1[5] * f.hx),
                    -(s1[3] * f.uy + s1[4] * f.ty + s1[5] * f.hy),
                    -(s1[3] * f.uz + s1[4] * f.tz + s1[5] * f.hz), mass))
                throw new IllegalStateException("brake burn");

            if ((int) linvelOut.invokeExact(w, chaser, vpcBuf) != 1)
                throw new IllegalStateException("chaser velocity");
            double[] vpcAfter = read(vpcBuf);
            double range = rangeOf(pc, pt);
            double closing = closingRate(pc, vpcAfter, pt, vpt);
            System.out.printf("dock check: range %.1f m (limit 50), closing %.3f m/s"
                    + " (limit 0.10), mass %.2f kg%n", range, closing, mass[0]);
            worldDestroy.invokeExact(w);
            if (range > 50.0 || Math.abs(closing) > 0.10)
                throw new IllegalStateException("dock check failed");
            System.out.println("docked");
        }
    }
}"##;

const RZ_FULL_RUST: &str = r##"// ⟦rendezvous.rs——同一个追踪器、同样的四次点火，以 Rust 宿主实现：|rendezvous.rs -- the same chaser, the same four burns, as a Rust host:⟧
// ⟦cosmos.h 是唯一的契约，因此不透明句柄、按值传递的 Vec3 以及|cosmos.h is the only contract, so the opaque handles, the by-value Vec3 and⟧
// ⟦每个入口都在此声明。Hill 坐标系和 Clohessy-Wiltshire 规划|every entry are declared here. The Hill frame and the Clohessy-Wiltshire plan⟧
// ⟦在两种语言中都是宿主侧算术；只有调用方式不同。|are host arithmetic in both languages; only the calls change.⟧
use std::f64::consts::PI;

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
    fn cosmos_world_insert_body(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
    ) -> u64;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
    fn cosmos_body_translation_out(
        world: *const CosmosWorld,
        body: u64,
        out: *mut Vec3,
    ) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_body_mass(world: *const CosmosWorld, body: u64) -> f64;
    fn cosmos_mean_motion(gm: f64, semi_major_axis: f64, out: *mut f64) -> u32;
    fn cosmos_hohmann_departure_velocity(
        mu: f64,
        radius1: f64,
        radius2: f64,
        velocity: Vec3,
        out: *mut Vec3,
    ) -> u32;
    fn cosmos_apply_body_burn(
        world: *mut CosmosWorld,
        body: u64,
        dry_mass: f64,
        isp: f64,
        mass_flow: f64,
        direction: Vec3,
        dt: f64,
        out_mass: *mut f64,
    ) -> u32;
    fn cosmos_world_destroy(world: *mut CosmosWorld);
}

const MU: f64 = 3.986004415e14; // ⟦m^3/s^2, EARTH_GM|m^3/s^2, EARTH_GM⟧
const R_T: f64 = 7.0e6; // ⟦m，目标的圆轨道|m, the target's circle⟧
const R_C: f64 = 6.9e6; // ⟦m，追踪器的入轨圆|m, the chaser's insertion circle⟧
const PHASE: f64 = 0.17453292519943295; // ⟦rad，在目标后方 10 deg|rad, 10 deg behind the target⟧
const DT: f64 = 1.0; // ⟦s，一个世界步和一个点火步|s, one world step and one burn step⟧
const ISP: f64 = 300.0; // ⟦s|s⟧
const G0: f64 = 9.80665; // ⟦m/s^2，标准重力|m/s^2, standard gravity⟧
const M_DRY: f64 = 800.0; // ⟦kg|kg⟧
const M_PROP: f64 = 200.0; // ⟦kg|kg⟧
const M_TGT: f64 = 4000.0; // ⟦kg|kg⟧
const STANDOFF: f64 = 30.0; // ⟦在目标后方 m|m behind the target⟧
const T_APP: f64 = 900.0; // ⟦s，接近飞行时间|s, the approach flight time⟧

#[derive(Clone, Copy, Default)]
struct Hill {
    ux: f64,
    uy: f64,
    uz: f64, // ⟦沿半径向外|out along the radius⟧
    tx: f64,
    ty: f64,
    tz: f64, // ⟦沿目标速度方向|along the target's velocity⟧
    hx: f64,
    hy: f64,
    hz: f64, // ⟦垂直于轨道平面|across the orbit plane⟧
}

fn hill_frame(pt: Vec3, vt: Vec3) -> Option<Hill> {
    let rl = (pt.x * pt.x + pt.y * pt.y + pt.z * pt.z).sqrt();
    let vl = (vt.x * vt.x + vt.y * vt.y + vt.z * vt.z).sqrt();
    if !(rl > 0.0) || !(vl > 0.0) {
        return None;
    }
    let mut f = Hill::default();
    f.ux = pt.x / rl;
    f.uy = pt.y / rl;
    f.uz = pt.z / rl;
    f.tx = vt.x / vl;
    f.ty = vt.y / vl;
    f.tz = vt.z / vl;
    f.hx = f.uy * f.tz - f.uz * f.ty;
    f.hy = f.uz * f.tx - f.ux * f.tz;
    f.hz = f.ux * f.ty - f.uy * f.tx;
    Some(f)
}

// ⟦Hill 坐标系中的相对状态：x 向外，y 沿运动方向，z 横向。该坐标系|The relative state in the Hill frame: x out, y along, z across. The frame⟧
// ⟦以 n 旋转，因此世界速度差先减去 omega x rho。|turns at n, so the world velocity difference loses omega x rho first.⟧
fn relative_state(pc: Vec3, vc: Vec3, pt: Vec3, vt: Vec3, n: f64, f: &Hill) -> [f64; 6] {
    let rx = pc.x - pt.x;
    let ry = pc.y - pt.y;
    let rz = pc.z - pt.z;
    let mut dx = vc.x - vt.x;
    let mut dy = vc.y - vt.y;
    let mut dz = vc.z - vt.z;
    let wx = n * f.hx;
    let wy = n * f.hy;
    let wz = n * f.hz;
    let cx = wy * rz - wz * ry; // ⟦omega x rho|omega x rho⟧
    let cy = wz * rx - wx * rz;
    let cz = wx * ry - wy * rx;
    dx -= cx;
    dy -= cy;
    dz -= cz;
    [
        rx * f.ux + ry * f.uy + rz * f.uz,
        rx * f.tx + ry * f.ty + rz * f.tz,
        rx * f.hx + ry * f.hy + rz * f.hz,
        dx * f.ux + dy * f.uy + dz * f.uz,
        dx * f.tx + dy * f.ty + dz * f.tz,
        dx * f.hx + dy * f.hy + dz * f.hz,
    ]
}

fn range_of(pc: Vec3, pt: Vec3) -> f64 {
    let rx = pc.x - pt.x;
    let ry = pc.y - pt.y;
    let rz = pc.z - pt.z;
    (rx * rx + ry * ry + rz * rz).sqrt()
}

// ⟦距离缩小时为正。坐标系旋转会从中消去：omega x|Positive when the range shrinks. The frame rotation drops out of it: omega x⟧
// ⟦rho 在 rho 方向上没有分量。|rho has no component along rho.⟧
fn closing_rate(pc: Vec3, vc: Vec3, pt: Vec3, vt: Vec3) -> f64 {
    let rx = pc.x - pt.x;
    let ry = pc.y - pt.y;
    let rz = pc.z - pt.z;
    let dx = vc.x - vt.x;
    let dy = vc.y - vt.y;
    let dz = vc.z - vt.z;
    let r = (rx * rx + ry * ry + rz * rz).sqrt();
    if !(r > 0.0) {
        return 0.0;
    }
    -(rx * dx + ry * dy + rz * dz) / r
}

// ⟦一次 (dvx, dvy, dvz) 脉冲。反解点火步，使其|One impulse of (dvx, dvy, dvz). The burn step is inverted so that its⟧
// ⟦平均质量规则正好产生这个 delta-v：consumed = m dv / (Isp g0 +|average-mass rule buys exactly this delta-v: consumed = m dv / (Isp g0 +⟧
// ⟦dv / 2)，而单步质量流量就是该值除以 dt。|dv / 2), and the mass flow over one step is that over dt.⟧
unsafe fn burn(
    w: *mut CosmosWorld,
    body: u64,
    dvx: f64,
    dvy: f64,
    dvz: f64,
    mass: &mut f64,
) -> bool {
    unsafe {
        let dv = (dvx * dvx + dvy * dvy + dvz * dvz).sqrt();
        if dv <= 0.0 {
            return true;
        }
        let m = cosmos_body_mass(w, body);
        if !(m > M_DRY) {
            return false;
        }
        let mut consumed = m * dv / (ISP * G0 + 0.5 * dv);
        if consumed > m - M_DRY {
            consumed = m - M_DRY;
        }
        let dir = Vec3 {
            x: dvx,
            y: dvy,
            z: dvz,
        };
        cosmos_apply_body_burn(w, body, M_DRY, ISP, consumed / DT, dir, DT, mass) == 0
    }
}

fn main() {
    unsafe {
        // ⟦1. 一个世界，地球是唯一的引力场：0 阶即质点。|1. One world, Earth as the only field: degree 0 is a point mass.⟧
        let w = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
        assert!(!w.is_null());
        assert_ne!(cosmos_world_set_central_body(w, 3), 0);
        assert!(cosmos_world_add_celestial(w, 3, 0) >= 0);

        // ⟦2. 目标运行在 7 000 km 圆轨道上；追踪器低 100 km，且|2. The target runs the 7 000 km circle; the chaser is 100 km lower and⟧
        //    ⟦落后它 10 deg，因此较短的周期会闭合该夹角。|10 deg behind it, so its shorter period closes the angle.⟧
        let v_t = (MU / R_T).sqrt();
        let v_c = (MU / R_C).sqrt();
        let target = cosmos_world_insert_body(
            w,
            cosmos_satellite_builder(M_TGT, R_T, 0.0, 0.0, 0.0, v_t, 0.0, 5.0),
        );
        let chaser = cosmos_world_insert_body(
            w,
            cosmos_satellite_builder(
                M_DRY + M_PROP,
                R_C * PHASE.cos(),
                -R_C * PHASE.sin(),
                0.0,
                v_c * PHASE.sin(),
                v_c * PHASE.cos(),
                0.0,
                5.0,
            ),
        );
        assert!(target != 0 && chaser != 0);
        let mut mass = M_DRY + M_PROP;

        // ⟦3. 转移所需的导引角，然后等待相位。|3. The lead angle the transfer needs, then wait for the phase.⟧
        let a_t = 0.5 * (R_C + R_T);
        let t_tr = PI * (a_t * a_t * a_t / MU).sqrt();
        let mut n_t = 0.0;
        assert_eq!(cosmos_mean_motion(MU, R_T, &mut n_t), 0);
        let lead = PI - n_t * t_tr; // ⟦0.0335997 rad|0.0335997 rad⟧

        let mut pc = Vec3::default();
        let mut vpc = Vec3::default();
        let mut pt = Vec3::default();
        let mut vpt = Vec3::default();
        let mut phi = 0.0;
        let mut steps = 0;
        while steps < 40_000 {
            assert_eq!(cosmos_body_translation_out(w, chaser, &mut pc), 1);
            assert_eq!(cosmos_body_translation_out(w, target, &mut pt), 1);
            phi = pt.y.atan2(pt.x) - pc.y.atan2(pc.x);
            if phi < 0.0 {
                phi += 2.0 * PI;
            }
            if phi <= lead {
                break;
            }
            assert!(cosmos_world_step(w, DT) >= 0);
            steps += 1;
        }
        assert!(steps < 40_000, "phase window not reached");
        println!(
            "phase {steps} steps, {:.0} s, target lead {:.4} deg",
            steps as f64 * DT,
            phi * 180.0 / PI
        );

        // ⟦4. 出发：引擎自带的转移入口沿 v 增加 dv1。|4. Departure: the engine's own transfer entry adds dv1 along v.⟧
        assert_eq!(cosmos_body_linvel_out(w, chaser, &mut vpc), 1);
        let mut departure = Vec3::default();
        assert_eq!(
            cosmos_hohmann_departure_velocity(MU, R_C, R_T, vpc, &mut departure),
            0
        );
        let dv1 = ((departure.x - vpc.x) * (departure.x - vpc.x)
            + (departure.y - vpc.y) * (departure.y - vpc.y)
            + (departure.z - vpc.z) * (departure.z - vpc.z))
            .sqrt();
        assert!(burn(
            w,
            chaser,
            departure.x - vpc.x,
            departure.y - vpc.y,
            departure.z - vpc.z,
            &mut mass
        ));
        println!("departure {dv1:.3} m/s, mass {mass:.2} kg");

        // ⟦5. 滑行半个转移椭圆，然后匹配速度向量。|5. Coast half the transfer ellipse, then match the velocity vector.⟧
        let coast = (t_tr + 0.5) as i32; // ⟦2 883 步，每步 1 s|2 883 steps of 1 s⟧
        for _ in 0..coast {
            assert!(cosmos_world_step(w, DT) >= 0);
        }
        assert_eq!(cosmos_body_linvel_out(w, chaser, &mut vpc), 1);
        assert_eq!(cosmos_body_linvel_out(w, target, &mut vpt), 1);
        let dv2 = ((vpt.x - vpc.x) * (vpt.x - vpc.x)
            + (vpt.y - vpc.y) * (vpt.y - vpc.y)
            + (vpt.z - vpc.z) * (vpt.z - vpc.z))
            .sqrt();
        assert!(burn(
            w,
            chaser,
            vpt.x - vpc.x,
            vpt.y - vpc.y,
            vpt.z - vpc.z,
            &mut mass
        ));
        println!("arrival {dv2:.3} m/s, mass {mass:.2} kg");

        // ⟦6. 接近：在 Hill 坐标系中用 CW 状态矩阵进行规划。|6. The approach: plan in the Hill frame with the CW state matrix.⟧
        assert_eq!(cosmos_body_translation_out(w, target, &mut pt), 1);
        assert_eq!(cosmos_body_linvel_out(w, target, &mut vpt), 1);
        assert_eq!(cosmos_body_translation_out(w, chaser, &mut pc), 1);
        assert_eq!(cosmos_body_linvel_out(w, chaser, &mut vpc), 1);
        let f = hill_frame(pt, vpt).expect("hill frame");
        let s0 = relative_state(pc, vpc, pt, vpt, n_t, &f);
        println!(
            "after the transfer: range {:.1} m, x {:.1} y {:.1} z {:.1}",
            range_of(pc, pt),
            s0[0],
            s0[1],
            s0[2]
        );

        let th = n_t * T_APP;
        let c = th.cos();
        let s = th.sin();
        let r00 = 4.0 - 3.0 * c; // ⟦Phi_rr 第 1 行，第 1 列|Phi_rr row 1, column 1⟧
        let r10 = 6.0 * (s - th); // ⟦Phi_rr 第 2 行，第 1 列|Phi_rr row 2, column 1⟧
        let b0 = 0.0 - r00 * s0[0];
        let b1 = -STANDOFF - (r10 * s0[0] + s0[1]);
        let p00 = s / n_t; // ⟦Phi_rv 第 1 行，第 1 列|Phi_rv row 1, column 1⟧
        let p01 = 2.0 * (1.0 - c) / n_t; // ⟦Phi_rv 第 1 行，第 2 列|Phi_rv row 1, column 2⟧
        let p10 = -p01;
        let p11 = 4.0 * s / n_t - 3.0 * T_APP; // ⟦Phi_rv 第 2 行，第 2 列|Phi_rv row 2, column 2⟧
        let det = p00 * p11 - p01 * p10;
        let v0x = (b0 * p11 - p01 * b1) / det;
        let v0y = (p00 * b1 - b0 * p10) / det;
        let v0z = -s0[2] * c * n_t / s; // ⟦z(T) = z c + (vz / n) s|z(T) = z c + (vz / n) s⟧

        let ax = v0x - s0[3];
        let ay = v0y - s0[4];
        let az = v0z - s0[5];
        println!("approach impulse {:.3} m/s", (ax * ax + ay * ay + az * az).sqrt());
        assert!(burn(
            w,
            chaser,
            ax * f.ux + ay * f.tx + az * f.hx,
            ax * f.uy + ay * f.ty + az * f.hy,
            ax * f.uz + ay * f.tz + az * f.hz,
            &mut mass
        ));

        // ⟦7. 飞完接近段，按旋转坐标系速度制动，然后检查。|7. Fly the approach, brake on the rotating-frame velocity, then check.⟧
        let app = (T_APP / DT + 0.5) as i32;
        for _ in 0..app {
            assert!(cosmos_world_step(w, DT) >= 0);
        }
        assert_eq!(cosmos_body_translation_out(w, target, &mut pt), 1);
        assert_eq!(cosmos_body_linvel_out(w, target, &mut vpt), 1);
        assert_eq!(cosmos_body_translation_out(w, chaser, &mut pc), 1);
        assert_eq!(cosmos_body_linvel_out(w, chaser, &mut vpc), 1);
        let f = hill_frame(pt, vpt).expect("hill frame");
        let s1 = relative_state(pc, vpc, pt, vpt, n_t, &f);
        println!(
            "stand-off: range {:.1} m, closing {:.3} m/s",
            range_of(pc, pt),
            closing_rate(pc, vpc, pt, vpt)
        );
        assert!(burn(
            w,
            chaser,
            -(s1[3] * f.ux + s1[4] * f.tx + s1[5] * f.hx),
            -(s1[3] * f.uy + s1[4] * f.ty + s1[5] * f.hy),
            -(s1[3] * f.uz + s1[4] * f.tz + s1[5] * f.hz),
            &mut mass
        ));

        assert_eq!(cosmos_body_linvel_out(w, chaser, &mut vpc), 1);
        let range = range_of(pc, pt);
        let closing = closing_rate(pc, vpc, pt, vpt);
        println!(
            "dock check: range {range:.1} m (limit 50), closing {closing:.3} m/s (limit 0.10), mass {mass:.2} kg"
        );
        cosmos_world_destroy(w);
        if range > 50.0 || closing.abs() > 0.10 {
            println!("dock check failed");
            std::process::exit(1);
        }
        println!("docked");
    }
}"##;

/// Rendezvous and docking - a chaser meets a target in low Earth orbit.
///
/// Prose lives in `i18n/locales/*.ftl`; the code lives in the constants above,
/// so a snippet can never be mangled by the i18n pipeline. The C program is
/// cosmos-only and the formula layer is the Rust block, because `cosmos.h` and
/// `rigid_body.h` both typedef `struct Bool`.
pub fn RendezvousTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-rendezvous", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("rz-tag") } }
                h1 { class: "page-title", { t!("rz-title") } }
                p { class: "page-desc", { t!("rz-desc") } }
            }
            div { class: "page-index", "T·33" }
        }

            // 1. Page intro
            div { class: "section-card",
                p { class: "p-lead", { t!("rz-intro") } }
            }

            // 2. The phasing wait
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rz-s1-title") } }
                p { class: "p-lead", { t!("rz-s1-p1") } }
                p { class: "p-muted", { t!("rz-s1-p2") } }

                div { class: "table-wrap",
                    table {
                        thead { tr {
                            th { { t!("rz-s1-th1") } }
                            th { { t!("rz-s1-th2") } }
                            th { { t!("rz-s1-th3") } }
                        } }
                        tbody {
                            tr {
                                td { { t!("rz-s1-r1") } }
                                td { "1.0780076e-3 rad/s" }
                                td { "sqrt(mu / r_t^3)" }
                            }
                            tr {
                                td { { t!("rz-s1-r2") } }
                                td { "7.6867 deg" }
                                td { "(n_c - n_t) P_c" }
                            }
                            tr {
                                td { { t!("rz-s1-r3") } }
                                td { "5 992.15 s" }
                                td { "(10 deg - 1.9251 deg) / (n_c - n_t)" }
                            }
                            tr {
                                td { { t!("rz-s1-r4") } }
                                td { "6 894 930 m, 5 697.78 s" }
                                td { "phasing_orbit_semi_major_axis" }
                            }
                        }
                    }
                }

                p { class: "p-muted", { t!("rz-s1-p3") } }
                p { class: "p-muted", { t!("rz-s1-p4") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RZ_PHASE_C) } } }
                }
                p { class: "p-muted", { t!("rz-s1-p5") } }
            }

            // 3. The transfer
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rz-s2-title") } }
                p { class: "p-lead", { t!("rz-s2-p1") } }
                p { class: "p-muted", { t!("rz-s2-p2") } }
                p { class: "p-muted", { t!("rz-s2-p3") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RZ_TRANSFER_C) } } }
                }
                div { class: "callout-note",
                    p { { t!("rz-s2-p4") } }
                }
            }

            // 4. The Hill frame and the CW equations
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rz-s3-title") } }
                p { class: "p-lead", { t!("rz-s3-p1") } }
                p { class: "p-muted", { t!("rz-s3-p2") } }
                p { class: "p-muted", { t!("rz-s3-p3") } }
                p { class: "p-muted", { t!("rz-s3-p4") } }
                p { class: "p-muted", { t!("rz-s3-p5") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RZ_FORMULA_RUST) } } }
                }
                p { class: "p-muted", { t!("rz-s3-p6") } }
            }

            // 5. The approach and the dock check
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rz-s4-title") } }
                p { class: "p-lead", { t!("rz-s4-p1") } }
                p { class: "p-muted", { t!("rz-s4-p2") } }
                div { class: "code-block",
                    pre { code { { crate::code_loc::loc(RZ_APPROACH_C) } } }
                }
                p { class: "p-muted", { t!("rz-s4-p3") } }
                p { class: "p-muted", { t!("rz-s4-p4") } }
                p { class: "p-muted", { t!("rz-s4-p5") } }
            }

            // 6. Pitfalls
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rz-s5-title") } }
                ul { class: "ul-plain",
                    li { { t!("rz-s5-li-1") } }
                    li { { t!("rz-s5-li-2") } }
                    li { { t!("rz-s5-li-3") } }
                    li { { t!("rz-s5-li-4") } }
                    li { { t!("rz-s5-li-5") } }
                    li { { t!("rz-s5-li-6") } }
                }
            }

            // 7. The complete program
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("rz-s6-title") } }
                p { class: "p-lead", { t!("rz-s6-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(RZ_FULL_C) } } }
                    // No jni frame: cosmos_hohmann_departure_velocity and cosmos_apply_body_burn have no MPSNative entry.
                    pre { "data-lang": "ffm", code { { crate::code_loc::loc(RZ_FULL_FFM) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(RZ_FULL_RUST) } } }
                }
            }

        }
    }
}
