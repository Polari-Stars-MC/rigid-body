use dioxus::prelude::*;
use dioxus_i18n::t;

// The budget is a Rust block against mps-formula; the four C fragments
// concatenate into one program against cosmos.h. The code lives in module
// constants because an rsx! string literal is parsed as a format string, and a
// brace in C or Rust would start an interpolation.

const JU_BUDGET_RS: &str = r##"use mps_formula::astrophysics::hill_sphere_radius;
use mps_formula::celestial_data::{
    AU, G, JUPITER_EQ_RADIUS, JUPITER_FLATTENING, JUPITER_GM, JUPITER_J2, SUN_GM,
};
use mps_formula::spaceflight::{hohmann_transfer, kepler_period};

// The table states Jupiter's orbital radius once, as the divisor of its solar
// pressure: JUPITER.solar_pressure_constant is SOLAR_PRESSURE_AT_1AU / 5.2^2.
let r_jup = 5.2 * AU;                          // m
let v_jup = (SUN_GM / r_jup).sqrt();           // m/s, circular at 5.2 AU
let budget = hohmann_transfer(SUN_GM, AU, r_jup).expect("valid radii");
let v_arr = v_jup - budget.delta_v2;           // m/s, vis-viva at 5.2 AU on the ellipse
let v_inf = v_jup - v_arr;                     // m/s, and this is the budget's delta_v2
let period = kepler_period(SUN_GM, r_jup).expect("positive gm and axis");
let phase = std::f64::consts::PI - std::f64::consts::TAU / period * budget.transfer_time;

// One aim radius sets the whole encounter.
let r_p = 1.0e8;                               // m, aimed closest approach
let e = 1.0 + r_p * v_inf * v_inf / JUPITER_GM;
let turn = 2.0 * (1.0 / e).asin();             // rad, the deflection of v_inf
let b = r_p * (1.0 + 2.0 * JUPITER_GM / (r_p * v_inf * v_inf)).sqrt();
let v_p = (v_inf * v_inf + 2.0 * JUPITER_GM / r_p).sqrt();
let dv_max = 2.0 * v_inf * (turn / 2.0).sin();

// Jupiter moves along +y and the probe arrives along -y, so the deflected
// relative velocity is (sin turn, -cos turn) and the Sun-frame speed follows.
let v_out = (v_inf * turn.sin()).hypot(v_jup - v_inf * turn.cos());
let e_before = 0.5 * v_arr * v_arr - SUN_GM / r_jup;
let e_after = 0.5 * v_out * v_out - SUN_GM / r_jup;
let a_after = -SUN_GM / (2.0 * e_after);

// The fence the program can afford: 10 s is the ABI cap, so the encounter is
// measured at 2.0e9 m and the same hyperbola is sampled there.
let fence = 2.0e9;                             // m
let v_fence = (v_inf * v_inf + 2.0 * JUPITER_GM / fence).sqrt();
let p_semi = r_p * (1.0 + e);
let nu_0 = ((p_semi / fence - 1.0) / e).acos();
let nu_inf = (-1.0 / e).acos();
let psi_in = (e + nu_inf.cos()).atan2(nu_inf.sin());
let psi_0 = (e + nu_0.cos()).atan2(nu_0.sin());
let left = psi_0 - psi_in;                     // rad still to turn at the fence
let turn_fence = turn - 2.0 * left;
let beta_in = -std::f64::consts::FRAC_PI_2 + left;
let beta_out = -std::f64::consts::FRAC_PI_2 + turn - left;
let speed_in = (v_fence * beta_in.cos()).hypot(v_jup + v_fence * beta_in.sin());
let speed_out = (v_fence * beta_out.cos()).hypot(v_jup + v_fence * beta_out.sin());

// The encounter clock from the hyperbolic Kepler equation, and the Sun's
// differential pull over that leg: the two numbers that size step and aim.
let n_enc = v_inf * v_inf * v_inf / JUPITER_GM;
let f_hyp = 2.0 * (((e - 1.0) / (e + 1.0)).sqrt() * (nu_0 / 2.0).tan()).atanh();
let t_fence = 2.0 * (e * f_hyp.sinh() - f_hyp) / n_enc;
let tide = 2.0 * SUN_GM * fence / (r_jup * r_jup * r_jup);
let miss = 0.5 * tide * t_fence * t_fence;

// Jupiter as the table publishes it, and what the point-mass field leaves out.
let m_jup = JUPITER_GM / G;
let hill = hill_sphere_radius(SUN_GM / G, m_jup, r_jup, 0.0).expect("valid masses");
let r_polar = JUPITER_EQ_RADIUS * (1.0 - JUPITER_FLATTENING);
let j2_at_peri = 1.5 * JUPITER_J2 * (JUPITER_EQ_RADIUS / r_p).powi(2);

println!("v_jup {v_jup:.2}  dv1 {:.2}  v_arr {v_arr:.2}  v_inf {v_inf:.2}",
         budget.delta_v1);
println!("tof {:.1} s  period {period:.1} s  phase {:.3} deg",
         budget.transfer_time, phase.to_degrees());
println!("e {e:.6}  turn {:.4} deg  b {b:.4e} m  v_p {v_p:.2}", turn.to_degrees());
println!("dv_max {dv_max:.2}  v_out {v_out:.2}  gain {:.2} m/s", v_out - v_arr);
println!("E {e_before:.4e} -> {e_after:.4e}  a_after {a_after:.4e} m");
println!("fence {fence:.1e} m  v_rel {v_fence:.2}  ratio {:.6}", v_fence / v_inf);
println!("fence turn {:.4} deg  speeds {speed_in:.2} -> {speed_out:.2}",
         turn_fence.to_degrees());
println!("fence gain {:.2} m/s  left {:.4} deg", speed_out - speed_in, left.to_degrees());
println!("t_fence {t_fence:.1} s  steps {:.0}  tide {tide:.4e}  miss {miss:.4e}",
         t_fence / 10.0);
println!("m_jup {m_jup:.5e} kg  hill {hill:.4e} m  r_polar {r_polar:.0f} m");
println!("j2 at r_p {j2_at_peri:.4e} of the monopole");"##;

const JU_WORLD_C: &str = r##"// One probe past Jupiter: a heliocentric encounter at 5.2 AU, measured at a
// fence the integrator can afford. Only cosmos.h is included: rigid_body.h
// typedefs struct Bool too, so the two headers cannot share one translation
// unit, and the formula layer is shown from Rust instead.
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU_SUN     1.3271244004193938e20  // m^3/s^2, SUN_GM
#define MU_JUPITER 1.266865349218048e17   // m^3/s^2, JUPITER_GM
#define R_JUPITER  71492000.0             // m, JUPITER_EQ_RADIUS
#define G_SI       6.6743e-11             // m^3/(kg s^2), G
#define AU_M       1.495978707e11         // m, AU
#define R_ORBIT    (5.2 * AU_M)           // m, the 5.2 in JUPITER.solar_pressure_constant
#define R_PERI     1.0e8                  // m, aimed closest approach
#define R_FENCE    2.0e9                  // m, where the encounter is measured
#define M_PROBE    1000.0                 // kg
#define DT         10.0                   // s, one world step (the ABI cap)

int main(void) {
    const double PI = 3.141592653589793;

    // ---- 1. the heliocentric budget -------------------------------------
    // Both calls return 0 on success: the departure vector is delta_v1 applied
    // along the given velocity, and the mean motions are n = sqrt(gm / a^3).
    double v_earth = sqrt(MU_SUN / AU_M);
    double a_t     = 0.5 * (AU_M + R_ORBIT);
    struct Vec3 v0 = { 0.0, v_earth, 0.0 }, v_tli = { 0.0, 0.0, 0.0 };
    if (cosmos_hohmann_departure_velocity(MU_SUN, AU_M, R_ORBIT, v0, &v_tli) != 0) return 1;
    double dv1   = sqrt(v_tli.x * v_tli.x + v_tli.y * v_tli.y + v_tli.z * v_tli.z) - v_earth;
    double v_jup = sqrt(MU_SUN / R_ORBIT);
    double v_arr = sqrt(MU_SUN * (2.0 / R_ORBIT - 1.0 / a_t));
    double v_inf = v_jup - v_arr;

    double n_jup = 0.0, n_t = 0.0;
    if (cosmos_mean_motion(MU_SUN, R_ORBIT, &n_jup) != 0) return 1;
    if (cosmos_mean_motion(MU_SUN, a_t, &n_t) != 0) return 1;
    double tof   = PI / n_t;
    double phase = PI - n_jup * tof;
    printf("dv1 %.2f  v_jup %.2f  v_arr %.2f  v_inf %.2f m/s\n", dv1, v_jup, v_arr, v_inf);
    printf("tof %.1f s  phase %.3f deg\n", tof, phase * 180.0 / PI);

    // ---- 2. the flyby the budget implies --------------------------------
    double e      = 1.0 + R_PERI * v_inf * v_inf / MU_JUPITER;
    double turn   = 2.0 * asin(1.0 / e);
    double b      = R_PERI * sqrt(1.0 + 2.0 * MU_JUPITER / (R_PERI * v_inf * v_inf));
    double v_p    = sqrt(v_inf * v_inf + 2.0 * MU_JUPITER / R_PERI);
    double dv_max = 2.0 * v_inf * sin(turn / 2.0);
    double v_out  = hypot(v_inf * sin(turn), v_jup - v_inf * cos(turn));
    printf("e %.6f  turn %.4f deg  b %.4e m  v_p %.2f\n", e, turn * 180.0 / PI, b, v_p);
    printf("dv_max %.2f  v_out %.2f  gain %.2f m/s\n", dv_max, v_out, v_out - v_arr);

    // ---- 3. the world: the Sun at the centre, Jupiter as a moving source --
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world create failed\n"); return 1; }
    if (!cosmos_world_set_central_body(world, 0)) return 1;     // Sun: Hill radius + diagnostics
    if (cosmos_world_add_celestial(world, 0, 0) < 0) return 1;  // the Sun's field, point mass

    // Jupiter has to move: a field anchored at the origin would do no work on
    // the probe. add_celestial(6, 0) registers its GM at the world origin, where
    // the Sun already is, and no cosmos entry moves a celestial source, so the
    // source has to be a body on a circular heliocentric orbit.
    double m_jup = MU_JUPITER / G_SI;
    uint64_t jupiter = cosmos_world_insert_body_as_gravity_source(world,
            cosmos_satellite_builder(m_jup, R_ORBIT, 0.0, 0.0, 0.0, v_jup, 0.0, R_JUPITER),
            m_jup);
    if (jupiter == 0) { printf("jupiter insert failed\n"); return 1; }
    printf("hill %.4e m  m_jup %.5e kg\n",
           cosmos_hill_radius_for(world, jupiter, R_ORBIT, 0.0), m_jup);
"##;

const JU_AIM_C: &str = r##"    // ---- 4. the aim: the fence state of the same hyperbola ---------------
    // The asymptote is along -y and Jupiter moves along +y. The probe enters at
    // the true anomaly -nu_0, so its position and velocity sit one rotation of
    // the periapsis frame away from the axes this program uses.
    double p_semi  = R_PERI * (1.0 + e);
    double nu_0    = acos((p_semi / R_FENCE - 1.0) / e);
    double nu_inf  = acos(-1.0 / e);
    double psi_in  = atan2(e + cos(nu_inf), sin(nu_inf));
    double psi_0   = atan2(e + cos(nu_0), sin(nu_0));
    double left    = psi_0 - psi_in;                  // rad still to turn at the fence
    double alpha   = -PI / 2.0 - psi_in - nu_0;       // fence position angle
    double beta    = -PI / 2.0 + left;                // fence velocity angle
    double beta_out = -PI / 2.0 + turn - left;
    double v_fence = sqrt(v_inf * v_inf + 2.0 * MU_JUPITER / R_FENCE);
    double vx_in   = v_fence * cos(beta), vy_in = v_jup + v_fence * sin(beta);
    double vx_out  = v_fence * cos(beta_out), vy_out = v_jup + v_fence * sin(beta_out);
    double fence_gain = hypot(vx_out, vy_out) - hypot(vx_in, vy_in);
    printf("fence %.1e m  v_rel %.2f  turn %.4f deg  left %.4f deg\n",
           R_FENCE, v_fence, (turn - 2.0 * left) * 180.0 / PI, left * 180.0 / PI);
    printf("fence speeds %.2f -> %.2f  gain %.2f m/s\n",
           hypot(vx_in, vy_in), hypot(vx_out, vy_out), fence_gain);

    uint64_t probe = cosmos_world_insert_body_as_gravity_source(world,
            cosmos_satellite_builder(M_PROBE, R_ORBIT + R_FENCE * cos(alpha),
                                     R_FENCE * sin(alpha), 0.0,
                                     vx_in, vy_in, 0.0, 10.0),
            M_PROBE);
    if (probe == 0) { printf("probe insert failed\n"); return 1; }
"##;

const JU_READ_C: &str = r##"    // ---- 5. the encounter: fence in, periapsis, fence out -----------------
    struct Vec3 p, v, jp, jv;
    int inside = 0, steps = 0;
    double dist = 0.0, r_min = 1.0e30;
    double speed_in = 0.0, speed_out = 0.0, vrel_in = 0.0, vrel_out = 0.0;
    double ux_in = 0.0, uy_in = 0.0, ux_out = 0.0, uy_out = 0.0;
    double rx_in = 0.0, ry_in = 0.0, l_in = 0.0, l_out = 0.0;
    double lp_in = 0.0, lp_out = 0.0;
    for (; steps < 200000; steps++) {
        if (cosmos_world_step(world, DT) < 0) return 1;
        cosmos_body_translation_out(world, probe, &p);
        cosmos_body_linvel_out(world, probe, &v);
        cosmos_body_translation_out(world, jupiter, &jp);
        cosmos_body_linvel_out(world, jupiter, &jv);

        double dx = p.x - jp.x, dy = p.y - jp.y, dz = p.z - jp.z;
        double wx = v.x - jv.x, wy = v.y - jv.y, wz = v.z - jv.z;
        dist = sqrt(dx * dx + dy * dy + dz * dz);
        if (dist < r_min) r_min = dist;

        double speed = sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        double vrel  = sqrt(wx * wx + wy * wy + wz * wz);
        if (!inside && dist < R_FENCE) {
            inside   = 1;
            speed_in = speed;
            vrel_in  = vrel;
            ux_in    = wx;
            uy_in    = wy;
            rx_in    = dx;
            ry_in    = dy;
            lp_in    = M_PROBE * (p.x * v.y - p.y * v.x);
            l_in     = m_jup * (jp.x * jv.y - jp.y * jv.x) + lp_in;
        } else if (inside && dist > R_FENCE) {
            speed_out = speed;
            vrel_out  = vrel;
            ux_out    = wx;
            uy_out    = wy;
            lp_out    = M_PROBE * (p.x * v.y - p.y * v.x);
            l_out     = m_jup * (jp.x * jv.y - jp.y * jv.x) + lp_out;
            break;
        }
    }
    if (!inside || steps >= 200000) {
        printf("no second fence crossing\n");
        cosmos_world_destroy(world);
        return 1;
    }

    // ---- 6. read-back: what the encounter did ----------------------------
    // The eccentricity vector of the measured relative state: its magnitude is
    // the eccentricity and it points at the periapsis that was actually flown.
    struct Vec3 ecc = { 0.0, 0.0, 0.0 };
    if (cosmos_eccentricity_vector(rx_in, ry_in, 0.0, ux_in, uy_in, 0.0,
                                   MU_JUPITER, &ecc) != 0) {
        cosmos_world_destroy(world);
        return 1;
    }
    double turn_measured = acos((ux_in * ux_out + uy_in * uy_out) / (vrel_in * vrel_out));
    printf("steps %d  r_min %.4e m (aim %.1e m)\n", steps, r_min, R_PERI);
    printf("v_rel %.2f -> %.2f  v_inf %.2f -> %.2f m/s\n", vrel_in, vrel_out,
           sqrt(vrel_in * vrel_in - 2.0 * MU_JUPITER / R_FENCE),
           sqrt(vrel_out * vrel_out - 2.0 * MU_JUPITER / R_FENCE));
    printf("turn %.4f deg (fence %.4f, infinity %.4f)\n", turn_measured * 180.0 / PI,
           (turn - 2.0 * left) * 180.0 / PI, turn * 180.0 / PI);
    printf("ecc %.6f  speed_sun %.2f -> %.2f  gain %.2f m/s (fence %.2f)\n",
           sqrt(ecc.x * ecc.x + ecc.y * ecc.y + ecc.z * ecc.z),
           speed_in, speed_out, speed_out - speed_in, fence_gain);
"##;

const JU_CONSERVE_C: &str = r##"    // ---- 7. conservation: the same two fences, one more time -------------
    // The pair's total angular momentum about the Sun cannot change: the Sun's
    // pull is central and the pair's own force is internal. The probe's share
    // of it moves by the whole encounter.
    printf("L_probe %.4e -> %.4e  L_pair %.6e -> %.6e kg m^2/s\n",
           lp_in, lp_out, l_in, l_out);

    cosmos_world_destroy(world);
    return 0;
}
"##;

const JU_RUN_C: &str = r##"// One probe past Jupiter: a heliocentric encounter at 5.2 AU, measured at a
// fence the integrator can afford. Only cosmos.h is included: rigid_body.h
// typedefs struct Bool too, so the two headers cannot share one translation
// unit, and the formula layer is shown from Rust instead.
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU_SUN     1.3271244004193938e20  // m^3/s^2, SUN_GM
#define MU_JUPITER 1.266865349218048e17   // m^3/s^2, JUPITER_GM
#define R_JUPITER  71492000.0             // m, JUPITER_EQ_RADIUS
#define G_SI       6.6743e-11             // m^3/(kg s^2), G
#define AU_M       1.495978707e11         // m, AU
#define R_ORBIT    (5.2 * AU_M)           // m, the 5.2 in JUPITER.solar_pressure_constant
#define R_PERI     1.0e8                  // m, aimed closest approach
#define R_FENCE    2.0e9                  // m, where the encounter is measured
#define M_PROBE    1000.0                 // kg
#define DT         10.0                   // s, one world step (the ABI cap)

int main(void) {
    const double PI = 3.141592653589793;

    // ---- 1. the heliocentric budget -------------------------------------
    // Both calls return 0 on success: the departure vector is delta_v1 applied
    // along the given velocity, and the mean motions are n = sqrt(gm / a^3).
    double v_earth = sqrt(MU_SUN / AU_M);
    double a_t     = 0.5 * (AU_M + R_ORBIT);
    struct Vec3 v0 = { 0.0, v_earth, 0.0 }, v_tli = { 0.0, 0.0, 0.0 };
    if (cosmos_hohmann_departure_velocity(MU_SUN, AU_M, R_ORBIT, v0, &v_tli) != 0) return 1;
    double dv1   = sqrt(v_tli.x * v_tli.x + v_tli.y * v_tli.y + v_tli.z * v_tli.z) - v_earth;
    double v_jup = sqrt(MU_SUN / R_ORBIT);
    double v_arr = sqrt(MU_SUN * (2.0 / R_ORBIT - 1.0 / a_t));
    double v_inf = v_jup - v_arr;

    double n_jup = 0.0, n_t = 0.0;
    if (cosmos_mean_motion(MU_SUN, R_ORBIT, &n_jup) != 0) return 1;
    if (cosmos_mean_motion(MU_SUN, a_t, &n_t) != 0) return 1;
    double tof   = PI / n_t;
    double phase = PI - n_jup * tof;
    printf("dv1 %.2f  v_jup %.2f  v_arr %.2f  v_inf %.2f m/s\n", dv1, v_jup, v_arr, v_inf);
    printf("tof %.1f s  phase %.3f deg\n", tof, phase * 180.0 / PI);

    // ---- 2. the flyby the budget implies --------------------------------
    double e      = 1.0 + R_PERI * v_inf * v_inf / MU_JUPITER;
    double turn   = 2.0 * asin(1.0 / e);
    double b      = R_PERI * sqrt(1.0 + 2.0 * MU_JUPITER / (R_PERI * v_inf * v_inf));
    double v_p    = sqrt(v_inf * v_inf + 2.0 * MU_JUPITER / R_PERI);
    double dv_max = 2.0 * v_inf * sin(turn / 2.0);
    double v_out  = hypot(v_inf * sin(turn), v_jup - v_inf * cos(turn));
    printf("e %.6f  turn %.4f deg  b %.4e m  v_p %.2f\n", e, turn * 180.0 / PI, b, v_p);
    printf("dv_max %.2f  v_out %.2f  gain %.2f m/s\n", dv_max, v_out, v_out - v_arr);

    // ---- 3. the world: the Sun at the centre, Jupiter as a moving source --
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world create failed\n"); return 1; }
    if (!cosmos_world_set_central_body(world, 0)) return 1;     // Sun: Hill radius + diagnostics
    if (cosmos_world_add_celestial(world, 0, 0) < 0) return 1;  // the Sun's field, point mass

    // Jupiter has to move: a field anchored at the origin would do no work on
    // the probe. add_celestial(6, 0) registers its GM at the world origin, where
    // the Sun already is, and no cosmos entry moves a celestial source, so the
    // source has to be a body on a circular heliocentric orbit.
    double m_jup = MU_JUPITER / G_SI;
    uint64_t jupiter = cosmos_world_insert_body_as_gravity_source(world,
            cosmos_satellite_builder(m_jup, R_ORBIT, 0.0, 0.0, 0.0, v_jup, 0.0, R_JUPITER),
            m_jup);
    if (jupiter == 0) { printf("jupiter insert failed\n"); return 1; }
    printf("hill %.4e m  m_jup %.5e kg\n",
           cosmos_hill_radius_for(world, jupiter, R_ORBIT, 0.0), m_jup);

    // ---- 4. the aim: the fence state of the same hyperbola ---------------
    // The asymptote is along -y and Jupiter moves along +y. The probe enters at
    // the true anomaly -nu_0, so its position and velocity sit one rotation of
    // the periapsis frame away from the axes this program uses.
    double p_semi  = R_PERI * (1.0 + e);
    double nu_0    = acos((p_semi / R_FENCE - 1.0) / e);
    double nu_inf  = acos(-1.0 / e);
    double psi_in  = atan2(e + cos(nu_inf), sin(nu_inf));
    double psi_0   = atan2(e + cos(nu_0), sin(nu_0));
    double left    = psi_0 - psi_in;                  // rad still to turn at the fence
    double alpha   = -PI / 2.0 - psi_in - nu_0;       // fence position angle
    double beta    = -PI / 2.0 + left;                // fence velocity angle
    double beta_out = -PI / 2.0 + turn - left;
    double v_fence = sqrt(v_inf * v_inf + 2.0 * MU_JUPITER / R_FENCE);
    double vx_in   = v_fence * cos(beta), vy_in = v_jup + v_fence * sin(beta);
    double vx_out  = v_fence * cos(beta_out), vy_out = v_jup + v_fence * sin(beta_out);
    double fence_gain = hypot(vx_out, vy_out) - hypot(vx_in, vy_in);
    printf("fence %.1e m  v_rel %.2f  turn %.4f deg  left %.4f deg\n",
           R_FENCE, v_fence, (turn - 2.0 * left) * 180.0 / PI, left * 180.0 / PI);
    printf("fence speeds %.2f -> %.2f  gain %.2f m/s\n",
           hypot(vx_in, vy_in), hypot(vx_out, vy_out), fence_gain);

    uint64_t probe = cosmos_world_insert_body_as_gravity_source(world,
            cosmos_satellite_builder(M_PROBE, R_ORBIT + R_FENCE * cos(alpha),
                                     R_FENCE * sin(alpha), 0.0,
                                     vx_in, vy_in, 0.0, 10.0),
            M_PROBE);
    if (probe == 0) { printf("probe insert failed\n"); return 1; }

    // ---- 5. the encounter: fence in, periapsis, fence out -----------------
    struct Vec3 p, v, jp, jv;
    int inside = 0, steps = 0;
    double dist = 0.0, r_min = 1.0e30;
    double speed_in = 0.0, speed_out = 0.0, vrel_in = 0.0, vrel_out = 0.0;
    double ux_in = 0.0, uy_in = 0.0, ux_out = 0.0, uy_out = 0.0;
    double rx_in = 0.0, ry_in = 0.0, l_in = 0.0, l_out = 0.0;
    double lp_in = 0.0, lp_out = 0.0;
    for (; steps < 200000; steps++) {
        if (cosmos_world_step(world, DT) < 0) return 1;
        cosmos_body_translation_out(world, probe, &p);
        cosmos_body_linvel_out(world, probe, &v);
        cosmos_body_translation_out(world, jupiter, &jp);
        cosmos_body_linvel_out(world, jupiter, &jv);

        double dx = p.x - jp.x, dy = p.y - jp.y, dz = p.z - jp.z;
        double wx = v.x - jv.x, wy = v.y - jv.y, wz = v.z - jv.z;
        dist = sqrt(dx * dx + dy * dy + dz * dz);
        if (dist < r_min) r_min = dist;

        double speed = sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        double vrel  = sqrt(wx * wx + wy * wy + wz * wz);
        if (!inside && dist < R_FENCE) {
            inside   = 1;
            speed_in = speed;
            vrel_in  = vrel;
            ux_in    = wx;
            uy_in    = wy;
            rx_in    = dx;
            ry_in    = dy;
            lp_in    = M_PROBE * (p.x * v.y - p.y * v.x);
            l_in     = m_jup * (jp.x * jv.y - jp.y * jv.x) + lp_in;
        } else if (inside && dist > R_FENCE) {
            speed_out = speed;
            vrel_out  = vrel;
            ux_out    = wx;
            uy_out    = wy;
            lp_out    = M_PROBE * (p.x * v.y - p.y * v.x);
            l_out     = m_jup * (jp.x * jv.y - jp.y * jv.x) + lp_out;
            break;
        }
    }
    if (!inside || steps >= 200000) {
        printf("no second fence crossing\n");
        cosmos_world_destroy(world);
        return 1;
    }

    // ---- 6. read-back: what the encounter did ----------------------------
    // The eccentricity vector of the measured relative state: its magnitude is
    // the eccentricity and it points at the periapsis that was actually flown.
    struct Vec3 ecc = { 0.0, 0.0, 0.0 };
    if (cosmos_eccentricity_vector(rx_in, ry_in, 0.0, ux_in, uy_in, 0.0,
                                   MU_JUPITER, &ecc) != 0) {
        cosmos_world_destroy(world);
        return 1;
    }
    double turn_measured = acos((ux_in * ux_out + uy_in * uy_out) / (vrel_in * vrel_out));
    printf("steps %d  r_min %.4e m (aim %.1e m)\n", steps, r_min, R_PERI);
    printf("v_rel %.2f -> %.2f  v_inf %.2f -> %.2f m/s\n", vrel_in, vrel_out,
           sqrt(vrel_in * vrel_in - 2.0 * MU_JUPITER / R_FENCE),
           sqrt(vrel_out * vrel_out - 2.0 * MU_JUPITER / R_FENCE));
    printf("turn %.4f deg (fence %.4f, infinity %.4f)\n", turn_measured * 180.0 / PI,
           (turn - 2.0 * left) * 180.0 / PI, turn * 180.0 / PI);
    printf("ecc %.6f  speed_sun %.2f -> %.2f  gain %.2f m/s (fence %.2f)\n",
           sqrt(ecc.x * ecc.x + ecc.y * ecc.y + ecc.z * ecc.z),
           speed_in, speed_out, speed_out - speed_in, fence_gain);

    // ---- 7. conservation: the same two fences, one more time -------------
    // The pair's total angular momentum about the Sun cannot change: the Sun's
    // pull is central and the pair's own force is internal. The probe's share
    // of it moves by the whole encounter.
    printf("L_probe %.4e -> %.4e  L_pair %.6e -> %.6e kg m^2/s\n",
           lp_in, lp_out, l_in, l_out);

    cosmos_world_destroy(world);
    return 0;
}
"##;

const JU_RUN_FFM: &str = r##"// JupiterFfm.java -- the same heliocentric encounter with no binding layer:
// Linker, SymbolLookup and MethodHandle, plus the abi_supports_ffm probe.
package org.polaris2023.mps;

import java.lang.foreign.*;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

import static java.lang.foreign.ValueLayout.*;

public final class JupiterFfm {
    static final Linker LINKER = Linker.nativeLinker();
    static final MemoryLayout VEC3  = MemoryLayout.structLayout(C_DOUBLE, C_DOUBLE, C_DOUBLE);
    static final MemoryLayout BOOL  = MemoryLayout.structLayout(JAVA_BYTE);   // struct Bool

    static final double MU_SUN      = 1.3271244004193938e20;  // m^3/s^2, SUN_GM
    static final double MU_JUPITER  = 1.266865349218048e17;   // m^3/s^2, JUPITER_GM
    static final double R_JUPITER   = 71492000.0;             // m, JUPITER_EQ_RADIUS
    static final double G_SI        = 6.6743e-11;             // m^3/(kg s^2), G
    static final double AU_M        = 1.495978707e11;         // m, AU
    static final double R_ORBIT     = 5.2 * AU_M;             // m
    static final double R_PERI      = 1.0e8;                  // m, aimed closest approach
    static final double R_FENCE     = 2.0e9;                  // m
    static final double M_PROBE     = 1000.0;                 // kg
    static final double DT          = 10.0;                   // s, one world step (the ABI cap)
    static final double PI          = Math.PI;

    static MethodHandle fn(SymbolLookup lib, String name, FunctionDescriptor descriptor) {
        return LINKER.downcallHandle(lib.find(name).orElseThrow(), descriptor);
    }

    static double at(MemorySegment s, long offset) {
        return s.get(C_DOUBLE, offset);
    }

    static MemorySegment vec(Arena arena, double x, double y, double z) {
        MemorySegment v = arena.allocate(VEC3);
        v.set(C_DOUBLE, 0L, x);
        v.set(C_DOUBLE, 8L, y);
        v.set(C_DOUBLE, 16L, z);
        return v;
    }

    public static void main(String[] args) throws Throwable {
        String probeLib = args[0];                  // mps_ffm.dll / libmps_ffm.so
        String worldLib = args[1];                  // the mps-jni cdylib: mps.dll / libmps.so

        try (Arena arena = Arena.ofConfined()) {
            SymbolLookup probe = SymbolLookup.libraryLookup(Path.of(probeLib), arena);
            SymbolLookup lib   = SymbolLookup.libraryLookup(Path.of(worldLib), arena);

            // Probe first: struct Bool is one byte, so a probe call returns a group
            // layout and the handle takes the arena as its first argument.
            MethodHandle supportsFfm = fn(probe, "abi_supports_ffm",
                    FunctionDescriptor.of(BOOL));
            if (((MemorySegment) supportsFfm.invokeExact((SegmentAllocator) arena)).get(JAVA_BYTE, 0L) == 0)
                throw new IllegalStateException("cdylib reports no FFM surface");

            MethodHandle hohmann = fn(lib, "cosmos_hohmann_departure_velocity",
                    FunctionDescriptor.of(JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            VEC3, ADDRESS));
            MethodHandle meanMotion = fn(lib, "cosmos_mean_motion",
                    FunctionDescriptor.of(JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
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
            MethodHandle insertSource = fn(lib, "cosmos_world_insert_body_as_gravity_source",
                    FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_DOUBLE));
            MethodHandle hillRadius = fn(lib, "cosmos_hill_radius_for",
                    FunctionDescriptor.of(JAVA_DOUBLE, ADDRESS, JAVA_LONG,
                            JAVA_DOUBLE, JAVA_DOUBLE));
            MethodHandle translationOut = fn(lib, "cosmos_body_translation_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle linvelOut = fn(lib, "cosmos_body_linvel_out",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, ADDRESS));
            MethodHandle worldStep = fn(lib, "cosmos_world_step",
                    FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_DOUBLE));
            MethodHandle eccentricityVector = fn(lib, "cosmos_eccentricity_vector",
                    FunctionDescriptor.of(JAVA_INT, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                            JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, ADDRESS));
            MethodHandle worldDestroy = fn(lib, "cosmos_world_destroy",
                    FunctionDescriptor.ofVoid(ADDRESS));

            // ---- 1. the heliocentric budget -------------------------------------
            double vEarth = Math.sqrt(MU_SUN / AU_M);
            double aT = 0.5 * (AU_M + R_ORBIT);
            MemorySegment v0 = vec(arena, 0.0, vEarth, 0.0);
            MemorySegment vTli = arena.allocate(VEC3);
            if ((int) hohmann.invokeExact(MU_SUN, AU_M, R_ORBIT, v0, vTli) != 0)
                throw new IllegalStateException("hohmann departure");
            double dv1 = Math.sqrt(at(vTli, 0) * at(vTli, 0) + at(vTli, 8) * at(vTli, 8)
                    + at(vTli, 16) * at(vTli, 16)) - vEarth;
            double vJup = Math.sqrt(MU_SUN / R_ORBIT);
            double vArr = Math.sqrt(MU_SUN * (2.0 / R_ORBIT - 1.0 / aT));
            double vInf = vJup - vArr;

            MemorySegment nJupBuf = arena.allocate(JAVA_DOUBLE);
            MemorySegment nTBuf = arena.allocate(JAVA_DOUBLE);
            if ((int) meanMotion.invokeExact(MU_SUN, R_ORBIT, nJupBuf) != 0)
                throw new IllegalStateException("mean motion");
            if ((int) meanMotion.invokeExact(MU_SUN, aT, nTBuf) != 0)
                throw new IllegalStateException("mean motion");
            double tof = PI / nTBuf.get(JAVA_DOUBLE, 0L);
            double phase = PI - nJupBuf.get(JAVA_DOUBLE, 0L) * tof;
            System.out.printf("dv1 %.2f  v_jup %.2f  v_arr %.2f  v_inf %.2f m/s%n",
                    dv1, vJup, vArr, vInf);
            System.out.printf("tof %.1f s  phase %.3f deg%n", tof, phase * 180.0 / PI);

            // ---- 2. the flyby the budget implies --------------------------------
            double e = 1.0 + R_PERI * vInf * vInf / MU_JUPITER;
            double turn = 2.0 * Math.asin(1.0 / e);
            double b = R_PERI * Math.sqrt(1.0 + 2.0 * MU_JUPITER / (R_PERI * vInf * vInf));
            double vP = Math.sqrt(vInf * vInf + 2.0 * MU_JUPITER / R_PERI);
            double dvMax = 2.0 * vInf * Math.sin(turn / 2.0);
            double vOut = Math.hypot(vInf * Math.sin(turn), vJup - vInf * Math.cos(turn));
            System.out.printf("e %.6f  turn %.4f deg  b %.4e m  v_p %.2f%n",
                    e, turn * 180.0 / PI, b, vP);
            System.out.printf("dv_max %.2f  v_out %.2f  gain %.2f m/s%n",
                    dvMax, vOut, vOut - vArr);

            // ---- 3. the world: the Sun at the centre, Jupiter as a moving source -
            MemorySegment world = (MemorySegment) worldCreate.invokeExact(DT, 8, 0, 2, 1, 0.0);
            if (world.address() == 0L) throw new IllegalStateException("world create failed");
            if ((byte) setCentralBody.invokeExact(world, 0) == 0)
                throw new IllegalStateException("central body");
            if ((int) addCelestial.invokeExact(world, 0, 0) < 0)
                throw new IllegalStateException("celestial");

            // Jupiter has to move: a field anchored at the origin would do no work
            // on the probe, so the source is a body on a circular heliocentric orbit.
            double mJup = MU_JUPITER / G_SI;
            MemorySegment jupiterBuilder = (MemorySegment) satelliteBuilder.invokeExact(
                    mJup, R_ORBIT, 0.0, 0.0, 0.0, vJup, 0.0, R_JUPITER);
            long jupiter = (long) insertSource.invokeExact(world, jupiterBuilder, mJup);
            if (jupiter == 0L) throw new IllegalStateException("jupiter insert failed");
            System.out.printf("hill %.4e m  m_jup %.5e kg%n",
                    (double) hillRadius.invokeExact(world, jupiter, R_ORBIT, 0.0), mJup);

            // ---- 4. the aim: the fence state of the same hyperbola --------------
            double pSemi = R_PERI * (1.0 + e);
            double nu0 = Math.acos((pSemi / R_FENCE - 1.0) / e);
            double nuInf = Math.acos(-1.0 / e);
            double psiIn = Math.atan2(e + Math.cos(nuInf), Math.sin(nuInf));
            double psi0 = Math.atan2(e + Math.cos(nu0), Math.sin(nu0));
            double left = psi0 - psiIn;                  // rad still to turn at the fence
            double alpha = -PI / 2.0 - psiIn - nu0;      // fence position angle
            double beta = -PI / 2.0 + left;              // fence velocity angle
            double betaOut = -PI / 2.0 + turn - left;
            double vFence = Math.sqrt(vInf * vInf + 2.0 * MU_JUPITER / R_FENCE);
            double vxIn = vFence * Math.cos(beta);
            double vyIn = vJup + vFence * Math.sin(beta);
            double vxOut = vFence * Math.cos(betaOut);
            double vyOut = vJup + vFence * Math.sin(betaOut);
            double fenceGain = Math.hypot(vxOut, vyOut) - Math.hypot(vxIn, vyIn);
            System.out.printf("fence %.1e m  v_rel %.2f  turn %.4f deg  left %.4f deg%n",
                    R_FENCE, vFence, (turn - 2.0 * left) * 180.0 / PI, left * 180.0 / PI);
            System.out.printf("fence speeds %.2f -> %.2f  gain %.2f m/s%n",
                    Math.hypot(vxIn, vyIn), Math.hypot(vxOut, vyOut), fenceGain);

            MemorySegment probeBuilder = (MemorySegment) satelliteBuilder.invokeExact(
                    M_PROBE, R_ORBIT + R_FENCE * Math.cos(alpha),
                    R_FENCE * Math.sin(alpha), 0.0, vxIn, vyIn, 0.0, 10.0);
            long probeBody = (long) insertSource.invokeExact(world, probeBuilder, M_PROBE);
            if (probeBody == 0L) throw new IllegalStateException("probe insert failed");

            // ---- 5. the encounter: fence in, periapsis, fence out ----------------
            MemorySegment pBuf = arena.allocate(VEC3);
            MemorySegment vBuf = arena.allocate(VEC3);
            MemorySegment jpBuf = arena.allocate(VEC3);
            MemorySegment jvBuf = arena.allocate(VEC3);
            int inside = 0, steps = 0;
            double dist = 0.0, rMin = 1.0e30;
            double speedIn = 0.0, speedOut = 0.0, vrelIn = 0.0, vrelOut = 0.0;
            double uxIn = 0.0, uyIn = 0.0, uxOut = 0.0, uyOut = 0.0;
            double rxIn = 0.0, ryIn = 0.0, lIn = 0.0, lOut = 0.0;
            double lpIn = 0.0, lpOut = 0.0;
            for (; steps < 200000; steps++) {
                if ((int) worldStep.invokeExact(world, DT) < 0)
                    throw new IllegalStateException("step failed");
                if ((int) translationOut.invokeExact(world, probeBody, pBuf) != 1)
                    throw new IllegalStateException("probe position");
                if ((int) linvelOut.invokeExact(world, probeBody, vBuf) != 1)
                    throw new IllegalStateException("probe velocity");
                if ((int) translationOut.invokeExact(world, jupiter, jpBuf) != 1)
                    throw new IllegalStateException("jupiter position");
                if ((int) linvelOut.invokeExact(world, jupiter, jvBuf) != 1)
                    throw new IllegalStateException("jupiter velocity");

                double dx = at(pBuf, 0) - at(jpBuf, 0);
                double dy = at(pBuf, 8) - at(jpBuf, 8);
                double dz = at(pBuf, 16) - at(jpBuf, 16);
                double wx = at(vBuf, 0) - at(jvBuf, 0);
                double wy = at(vBuf, 8) - at(jvBuf, 8);
                double wz = at(vBuf, 16) - at(jvBuf, 16);
                dist = Math.sqrt(dx * dx + dy * dy + dz * dz);
                if (dist < rMin) rMin = dist;

                double speed = Math.sqrt(at(vBuf, 0) * at(vBuf, 0) + at(vBuf, 8) * at(vBuf, 8)
                        + at(vBuf, 16) * at(vBuf, 16));
                double vrel = Math.sqrt(wx * wx + wy * wy + wz * wz);
                if (inside == 0 && dist < R_FENCE) {
                    inside = 1;
                    speedIn = speed;
                    vrelIn = vrel;
                    uxIn = wx;
                    uyIn = wy;
                    rxIn = dx;
                    ryIn = dy;
                    lpIn = M_PROBE * (at(pBuf, 0) * at(vBuf, 8) - at(pBuf, 8) * at(vBuf, 0));
                    lIn = mJup * (at(jpBuf, 0) * at(jvBuf, 8) - at(jpBuf, 8) * at(jvBuf, 0))
                            + lpIn;
                } else if (inside == 1 && dist > R_FENCE) {
                    speedOut = speed;
                    vrelOut = vrel;
                    uxOut = wx;
                    uyOut = wy;
                    lpOut = M_PROBE * (at(pBuf, 0) * at(vBuf, 8) - at(pBuf, 8) * at(vBuf, 0));
                    lOut = mJup * (at(jpBuf, 0) * at(jvBuf, 8) - at(jpBuf, 8) * at(jvBuf, 0))
                            + lpOut;
                    break;
                }
            }
            if (inside == 0 || steps >= 200000) {
                worldDestroy.invokeExact(world);
                throw new IllegalStateException("no second fence crossing");
            }

            // ---- 6. read-back: what the encounter did ---------------------------
            MemorySegment ecc = arena.allocate(VEC3);
            if ((int) eccentricityVector.invokeExact(rxIn, ryIn, 0.0, uxIn, uyIn, 0.0,
                    MU_JUPITER, ecc) != 0) {
                worldDestroy.invokeExact(world);
                throw new IllegalStateException("eccentricity vector");
            }
            double turnMeasured = Math.acos((uxIn * uxOut + uyIn * uyOut) / (vrelIn * vrelOut));
            System.out.printf("steps %d  r_min %.4e m (aim %.1e m)%n", steps, rMin, R_PERI);
            System.out.printf("v_rel %.2f -> %.2f  v_inf %.2f -> %.2f m/s%n",
                    vrelIn, vrelOut,
                    Math.sqrt(vrelIn * vrelIn - 2.0 * MU_JUPITER / R_FENCE),
                    Math.sqrt(vrelOut * vrelOut - 2.0 * MU_JUPITER / R_FENCE));
            System.out.printf("turn %.4f deg (fence %.4f, infinity %.4f)%n",
                    turnMeasured * 180.0 / PI,
                    (turn - 2.0 * left) * 180.0 / PI, turn * 180.0 / PI);
            System.out.printf("ecc %.6f  speed_sun %.2f -> %.2f  gain %.2f m/s (fence %.2f)%n",
                    Math.sqrt(at(ecc, 0) * at(ecc, 0) + at(ecc, 8) * at(ecc, 8)
                            + at(ecc, 16) * at(ecc, 16)),
                    speedIn, speedOut, speedOut - speedIn, fenceGain);

            // ---- 7. conservation: the same two fences, one more time ------------
            System.out.printf("L_probe %.4e -> %.4e  L_pair %.6e -> %.6e kg m^2/s%n",
                    lpIn, lpOut, lIn, lOut);

            worldDestroy.invokeExact(world);
        }
    }
}"##;

const JU_RUN_RUST: &str = r##"// jupiter.rs -- the same heliocentric encounter as a Rust host: cosmos.h is the
// only contract, so the opaque handles, the by-value Vec3 and every entry are
// declared here.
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
    fn cosmos_hohmann_departure_velocity(
        mu: f64,
        radius1: f64,
        radius2: f64,
        velocity: Vec3,
        out: *mut Vec3,
    ) -> u32;
    fn cosmos_mean_motion(gm: f64, semi_major_axis: f64, out: *mut f64) -> u32;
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
    fn cosmos_world_insert_body_as_gravity_source(
        world: *mut CosmosWorld,
        builder: *mut CosmosRigidBodyBuilder,
        mass: f64,
    ) -> u64;
    fn cosmos_hill_radius_for(
        world: *const CosmosWorld,
        body: u64,
        semi_major_axis: f64,
        eccentricity: f64,
    ) -> f64;
    fn cosmos_body_translation_out(
        world: *const CosmosWorld,
        body: u64,
        out: *mut Vec3,
    ) -> i32;
    fn cosmos_body_linvel_out(world: *const CosmosWorld, body: u64, out: *mut Vec3) -> i32;
    fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32;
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
    fn cosmos_world_destroy(world: *mut CosmosWorld);
}

const MU_SUN: f64 = 1.3271244004193938e20; // m^3/s^2, SUN_GM
const MU_JUPITER: f64 = 1.266865349218048e17; // m^3/s^2, JUPITER_GM
const R_JUPITER: f64 = 71492000.0; // m, JUPITER_EQ_RADIUS
const G_SI: f64 = 6.6743e-11; // m^3/(kg s^2), G
const AU_M: f64 = 1.495978707e11; // m, AU
const R_ORBIT: f64 = 5.2 * AU_M; // m
const R_PERI: f64 = 1.0e8; // m, aimed closest approach
const R_FENCE: f64 = 2.0e9; // m
const M_PROBE: f64 = 1000.0; // kg
const DT: f64 = 10.0; // s, one world step (the ABI cap)
const STEPS: usize = 200_000;

fn main() {
    unsafe {
        // ---- 1. the heliocentric budget ------------------------------------
        let v_earth = (MU_SUN / AU_M).sqrt();
        let a_t = 0.5 * (AU_M + R_ORBIT);
        let v0 = Vec3 {
            x: 0.0,
            y: v_earth,
            z: 0.0,
        };
        let mut v_tli = Vec3::default();
        assert_eq!(
            cosmos_hohmann_departure_velocity(MU_SUN, AU_M, R_ORBIT, v0, &mut v_tli),
            0
        );
        let dv1 = (v_tli.x * v_tli.x + v_tli.y * v_tli.y + v_tli.z * v_tli.z).sqrt() - v_earth;
        let v_jup = (MU_SUN / R_ORBIT).sqrt();
        let v_arr = (MU_SUN * (2.0 / R_ORBIT - 1.0 / a_t)).sqrt();
        let v_inf = v_jup - v_arr;

        let mut n_jup = 0.0;
        let mut n_t = 0.0;
        assert_eq!(cosmos_mean_motion(MU_SUN, R_ORBIT, &mut n_jup), 0);
        assert_eq!(cosmos_mean_motion(MU_SUN, a_t, &mut n_t), 0);
        let tof = PI / n_t;
        let phase = PI - n_jup * tof;
        println!("dv1 {dv1:.2}  v_jup {v_jup:.2}  v_arr {v_arr:.2}  v_inf {v_inf:.2} m/s");
        println!("tof {tof:.1} s  phase {:.3} deg", phase * 180.0 / PI);

        // ---- 2. the flyby the budget implies -------------------------------
        let e = 1.0 + R_PERI * v_inf * v_inf / MU_JUPITER;
        let turn = 2.0 * (1.0 / e).asin();
        let b = R_PERI * (1.0 + 2.0 * MU_JUPITER / (R_PERI * v_inf * v_inf)).sqrt();
        let v_p = (v_inf * v_inf + 2.0 * MU_JUPITER / R_PERI).sqrt();
        let dv_max = 2.0 * v_inf * (turn / 2.0).sin();
        let v_out = (v_inf * turn.sin()).hypot(v_jup - v_inf * turn.cos());
        println!("e {e:.6}  turn {:.4} deg  b {b:.4e} m  v_p {v_p:.2}", turn * 180.0 / PI);
        println!("dv_max {dv_max:.2}  v_out {v_out:.2}  gain {:.2} m/s", v_out - v_arr);

        // ---- 3. the world: the Sun at the centre, Jupiter as a moving source
        let world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
        assert!(!world.is_null(), "world create failed");
        assert_ne!(cosmos_world_set_central_body(world, 0), 0, "central body");
        assert!(cosmos_world_add_celestial(world, 0, 0) >= 0, "celestial");

        // Jupiter has to move: a field anchored at the origin would do no work
        // on the probe, so the source is a body on a circular heliocentric orbit.
        let m_jup = MU_JUPITER / G_SI;
        let jupiter = cosmos_world_insert_body_as_gravity_source(
            world,
            cosmos_satellite_builder(m_jup, R_ORBIT, 0.0, 0.0, 0.0, v_jup, 0.0, R_JUPITER),
            m_jup,
        );
        assert_ne!(jupiter, 0, "jupiter insert failed");
        println!(
            "hill {:.4e} m  m_jup {m_jup:.5e} kg",
            cosmos_hill_radius_for(world, jupiter, R_ORBIT, 0.0)
        );

        // ---- 4. the aim: the fence state of the same hyperbola -------------
        let p_semi = R_PERI * (1.0 + e);
        let nu_0 = ((p_semi / R_FENCE - 1.0) / e).acos();
        let nu_inf = (-1.0 / e).acos();
        let psi_in = (e + nu_inf.cos()).atan2(nu_inf.sin());
        let psi_0 = (e + nu_0.cos()).atan2(nu_0.sin());
        let left = psi_0 - psi_in; // rad still to turn at the fence
        let alpha = -PI / 2.0 - psi_in - nu_0; // fence position angle
        let beta = -PI / 2.0 + left; // fence velocity angle
        let beta_out = -PI / 2.0 + turn - left;
        let v_fence = (v_inf * v_inf + 2.0 * MU_JUPITER / R_FENCE).sqrt();
        let vx_in = v_fence * beta.cos();
        let vy_in = v_jup + v_fence * beta.sin();
        let vx_out = v_fence * beta_out.cos();
        let vy_out = v_jup + v_fence * beta_out.sin();
        let fence_gain = vx_out.hypot(vy_out) - vx_in.hypot(vy_in);
        println!(
            "fence {R_FENCE:.1e} m  v_rel {v_fence:.2}  turn {:.4} deg  left {:.4} deg",
            (turn - 2.0 * left) * 180.0 / PI,
            left * 180.0 / PI
        );
        println!(
            "fence speeds {:.2} -> {:.2}  gain {fence_gain:.2} m/s",
            vx_in.hypot(vy_in),
            vx_out.hypot(vy_out)
        );

        let probe = cosmos_world_insert_body_as_gravity_source(
            world,
            cosmos_satellite_builder(
                M_PROBE,
                R_ORBIT + R_FENCE * alpha.cos(),
                R_FENCE * alpha.sin(),
                0.0,
                vx_in,
                vy_in,
                0.0,
                10.0,
            ),
            M_PROBE,
        );
        assert_ne!(probe, 0, "probe insert failed");

        // ---- 5. the encounter: fence in, periapsis, fence out --------------
        let mut p = Vec3::default();
        let mut v = Vec3::default();
        let mut jp = Vec3::default();
        let mut jv = Vec3::default();
        let mut inside = false;
        let mut steps = 0usize;
        let mut r_min = 1.0e30;
        let mut speed_in = 0.0;
        let mut speed_out = 0.0;
        let mut vrel_in = 0.0;
        let mut vrel_out = 0.0;
        let mut ux_in = 0.0;
        let mut uy_in = 0.0;
        let mut ux_out = 0.0;
        let mut uy_out = 0.0;
        let mut rx_in = 0.0;
        let mut ry_in = 0.0;
        let mut l_in = 0.0;
        let mut l_out = 0.0;
        let mut lp_in = 0.0;
        let mut lp_out = 0.0;
        while steps < STEPS {
            assert!(cosmos_world_step(world, DT) >= 0, "step failed");
            assert_eq!(cosmos_body_translation_out(world, probe, &mut p), 1);
            assert_eq!(cosmos_body_linvel_out(world, probe, &mut v), 1);
            assert_eq!(cosmos_body_translation_out(world, jupiter, &mut jp), 1);
            assert_eq!(cosmos_body_linvel_out(world, jupiter, &mut jv), 1);

            let dx = p.x - jp.x;
            let dy = p.y - jp.y;
            let dz = p.z - jp.z;
            let wx = v.x - jv.x;
            let wy = v.y - jv.y;
            let wz = v.z - jv.z;
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();
            if dist < r_min {
                r_min = dist;
            }

            let speed = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
            let vrel = (wx * wx + wy * wy + wz * wz).sqrt();
            if !inside && dist < R_FENCE {
                inside = true;
                speed_in = speed;
                vrel_in = vrel;
                ux_in = wx;
                uy_in = wy;
                rx_in = dx;
                ry_in = dy;
                lp_in = M_PROBE * (p.x * v.y - p.y * v.x);
                l_in = m_jup * (jp.x * jv.y - jp.y * jv.x) + lp_in;
            } else if inside && dist > R_FENCE {
                speed_out = speed;
                vrel_out = vrel;
                ux_out = wx;
                uy_out = wy;
                lp_out = M_PROBE * (p.x * v.y - p.y * v.x);
                l_out = m_jup * (jp.x * jv.y - jp.y * jv.x) + lp_out;
                break;
            }
            steps += 1;
        }
        assert!(inside && steps < STEPS, "no second fence crossing");

        // ---- 6. read-back: what the encounter did --------------------------
        let mut ecc = Vec3::default();
        assert_eq!(
            cosmos_eccentricity_vector(
                rx_in, ry_in, 0.0, ux_in, uy_in, 0.0, MU_JUPITER, &mut ecc
            ),
            0,
            "eccentricity vector"
        );
        let turn_measured = ((ux_in * ux_out + uy_in * uy_out) / (vrel_in * vrel_out)).acos();
        println!("steps {steps}  r_min {r_min:.4e} m (aim {R_PERI:.1e} m)");
        println!(
            "v_rel {vrel_in:.2} -> {vrel_out:.2}  v_inf {:.2} -> {:.2} m/s",
            (vrel_in * vrel_in - 2.0 * MU_JUPITER / R_FENCE).sqrt(),
            (vrel_out * vrel_out - 2.0 * MU_JUPITER / R_FENCE).sqrt()
        );
        println!(
            "turn {:.4} deg (fence {:.4}, infinity {:.4})",
            turn_measured * 180.0 / PI,
            (turn - 2.0 * left) * 180.0 / PI,
            turn * 180.0 / PI
        );
        println!(
            "ecc {:.6}  speed_sun {speed_in:.2} -> {speed_out:.2}  gain {:.2} m/s (fence {fence_gain:.2})",
            (ecc.x * ecc.x + ecc.y * ecc.y + ecc.z * ecc.z).sqrt(),
            speed_out - speed_in
        );

        // ---- 7. conservation: the same two fences, one more time -----------
        println!("L_probe {lp_in:.4e} -> {lp_out:.4e}  L_pair {l_in:.6e} -> {l_out:.6e} kg m^2/s");

        cosmos_world_destroy(world);
    }
}"##;

/// Jupiter gravity assist — a heliocentric flyby on `mps-cosmos`.
///
/// Prose lives in `i18n/locales/*.ftl`; the code lives in the constants above so
/// a snippet can never be mangled by the i18n pipeline.
pub fn JupiterTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-jupiter", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ju-tag") } }
                h1 { class: "page-title", { t!("ju-title") } }
                p { class: "page-desc", { t!("ju-desc") } }
            }
            div { class: "page-index", "T·31" }
        }

            // ── Page intro ──────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("ju-intro") } }
            }

            // ── 1. Budget ─────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ju-s1-title") } }
                p { class: "p-lead", { t!("ju-s1-p1") } }
                div { class: "code-block",
                    pre { code { { JU_BUDGET_RS } } }
                }
                p { class: "p-muted", { t!("ju-s1-p2") } }
                p { class: "p-muted", { t!("ju-s1-p3") } }
                p { class: "p-muted", { t!("ju-s1-p4") } }
            }

            // ── 2. World ──────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ju-s2-title") } }
                p { class: "p-lead", { t!("ju-s2-p1") } }
                div { class: "code-block",
                    pre { code { { JU_WORLD_C } } }
                }
                p { class: "p-muted", { t!("ju-s2-p2") } }
                p { class: "p-muted", { t!("ju-s2-p3") } }
                div { class: "callout-note",
                    p { { t!("ju-s2-note") } }
                }
            }

            // ── 3. Aim ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ju-s3-title") } }
                p { class: "p-lead", { t!("ju-s3-p1") } }
                div { class: "code-block",
                    pre { code { { JU_AIM_C } } }
                }
                p { class: "p-muted", { t!("ju-s3-p2") } }
                p { class: "p-muted", { t!("ju-s3-p3") } }
            }

            // ── 4. Encounter ──────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ju-s4-title") } }
                p { class: "p-lead", { t!("ju-s4-p1") } }
                div { class: "code-block",
                    pre { code { { JU_READ_C } } }
                }
                p { class: "p-muted", { t!("ju-s4-p2") } }
                p { class: "p-muted", { t!("ju-s4-p3") } }
            }

            // ── 5. Conservation ───────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ju-s5-title") } }
                p { class: "p-lead", { t!("ju-s5-p1") } }
                div { class: "code-block",
                    pre { code { { JU_CONSERVE_C } } }
                }
                p { class: "p-muted", { t!("ju-s5-p2") } }
                p { class: "p-muted", { t!("ju-s5-p3") } }
                p { class: "p-muted", { t!("ju-s5-p4") } }
                p { class: "p-muted", { t!("ju-s5-p5") } }
            }

            // ── 6. The complete run ─────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("ju-s6-title") } }
                p { class: "p-lead", { t!("ju-s6-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { JU_RUN_C } } }
                    // No jni frame: cosmos_hohmann_departure_velocity has no MPSNative entry.
                    pre { "data-lang": "ffm", code { { JU_RUN_FFM } } }
                    pre { "data-lang": "rust", code { { JU_RUN_RUST } } }
                }
                p { class: "p-muted", { t!("ju-s6-p2") } }
            }

        }
    }
}
