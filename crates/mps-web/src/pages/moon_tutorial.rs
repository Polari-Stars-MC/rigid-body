use dioxus::prelude::*;
use dioxus_i18n::t;

// The budget is a Rust block against mps-formula; the five C fragments
// concatenate into one program against cosmos.h. The code lives in module
// constants because an rsx! string literal is parsed as a format string, and a
// brace in C or Rust would start an interpolation.

const MO_BUDGET_RS: &str = r##"use mps_formula::astrophysics::hill_sphere_radius;
use mps_formula::celestial_data::{EARTH_GM, G, MOONS};
use mps_formula::spaceflight::{hohmann_transfer, kepler_period};

// The three entries this transfer is sized from, called where the layer lives.
let r_leo   = 7.0e6;      // m, 622 km above the equator
let r_moon  = 3.844e8;    // m, the Moon's semi-major axis
let aim     = 1.0e7;      // m, aimed miss distance from the Moon's centre
let mu_moon = MOONS[0].gm;  // the same GM the body is inserted with

// hohmann_transfer fills delta_v1, delta_v2, total_delta_v, transfer_time.
let budget = hohmann_transfer(EARTH_GM, r_leo, r_moon).expect("valid radii");
let plan   = hohmann_transfer(EARTH_GM, r_leo, r_moon - aim).expect("valid radii");

let v_leo  = (EARTH_GM / r_leo).sqrt();
let v_moon = (EARTH_GM / r_moon).sqrt();
let period = kepler_period(EARTH_GM, r_moon).expect("positive gm and axis");
let phase  = std::f64::consts::PI - std::f64::consts::TAU / period * plan.transfer_time;

// delta_v2 is "circular speed at the target radius minus arrival speed", so the
// arrival speed at the aim radius follows from it, and v_inf is its difference
// from the Moon's own speed.
let v_apo = (EARTH_GM / (r_moon - aim)).sqrt() - plan.delta_v2;
let v_inf = v_moon - v_apo;

// The cosmos entry divides the central GM by G and takes the satellite's mass
// from the body, so both sides use these masses.
let hill = hill_sphere_radius(EARTH_GM / G, mu_moon / G, r_moon, 0.0549).expect("valid masses");

println!("v_leo {v_leo:.2}  v_inf {v_inf:.2} m/s");
println!("dv1 budget {:.2}  flown {:.2}  dv2 {:.2}",
         budget.delta_v1, plan.delta_v1, budget.delta_v2);
println!("tof {:.1} s  period {period:.1} s  phase {:.3} deg",
         plan.transfer_time, phase.to_degrees());
println!("hill {hill:.4e} m  mass ratio {:.4}",
         (plan.delta_v1 / (320.0 * 9.80665)).exp());
"##;

const MO_WORLD_C: &str = r##"// One probe from a 622 km low Earth orbit to the Moon, in five stages.
// Only cosmos.h is included; the formula layer is asked through its wrappers.
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU_EARTH  3.986004415e14   // m^3/s^2, EARTH_GM
#define MU_MOON   4.9028e12        // m^3/s^2, MOONS[0].gm
#define G_SI      6.6743e-11       // m^3/(kg s^2)
#define R_LEO     7.0e6            // m, 622 km above the equator
#define R_MOON    3.844e8          // m, the Moon's semi-major axis
#define E_MOON    0.0549           // eccentricity of the lunar orbit
#define R_SELENE  1.7374e6         // m, the Moon's mean radius
#define AIM       1.0e7            // m, aimed miss distance from the Moon's centre
#define DT        10.0             // s, one world step (the ABI cap)
#define PROBE_KG  1000.0

int main(void) {
    const double PI = 3.141592653589793;

    // ---- 1. the analytic budget -----------------------------------------
    // cosmos_hohmann_departure_velocity runs hohmann_transfer and applies
    // delta_v1 along the velocity it is given, so it returns the TLI vector.
    double v_leo = sqrt(MU_EARTH / R_LEO);
    struct Vec3 v0 = { 0.0, v_leo, 0.0 }, v_tli = { 0.0, 0.0, 0.0 };
    if (cosmos_hohmann_departure_velocity(MU_EARTH, R_LEO, R_MOON - AIM, v0, &v_tli) != 0) return 1;
    double dv1 = sqrt(v_tli.x * v_tli.x + v_tli.y * v_tli.y + v_tli.z * v_tli.z) - v_leo;

    // Mean motion n = sqrt(gm / a^3) twice: the transfer's half period is
    // pi / n, and the Moon's n says how far it travels in that time.
    double n_tli = 0.0, n_moon = 0.0;
    if (cosmos_mean_motion(MU_EARTH, 0.5 * (R_LEO + R_MOON - AIM), &n_tli) == 0) return 1;
    if (cosmos_mean_motion(MU_EARTH, R_MOON, &n_moon) == 0) return 1;
    double tof   = PI / n_tli;
    double phase = PI - n_moon * tof;
    printf("v_leo %.2f  dv1 %.2f  v_tli %.2f m/s\n", v_leo, dv1, v_tli.y);
    printf("tof %.1f s  phase %.3f deg\n", tof, phase * 180.0 / PI);
"##;

const MO_STAGE_C: &str = r##"    // ---- 2. the world: Earth's field, the Moon as a moving source --------
    // dt 10 s, 8 solver iterations, no CCD, 2 = Yoshida4, 1 Verlet substep,
    // no n-body softening.
    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world create failed\n"); return 1; }

    if (!cosmos_world_set_central_body(world, 3)) return 1;     // Earth: Hill radius + diagnostics
    if (cosmos_world_add_celestial(world, 3, 0) < 0) return 1;  // Earth's field, no SH expansion

    // The probe goes in first: the command ring addresses bodies by arena
    // index, which is insertion order, so the probe is index 0.
    uint64_t probe = cosmos_world_insert_body(world,
            cosmos_satellite_builder(PROBE_KG, R_LEO, 0.0, 0.0, 0.0, v_leo, 0.0, 10.0));
    if (probe == 0) { printf("probe insert failed\n"); return 1; }

    // The Moon is a body, not add_moon: add_moon registers MOONS[0] as a
    // celestial source anchored at the world origin, and no cosmos entry moves
    // a celestial source, so the probe would feel the Moon's GM at the centre
    // of the Earth. A body inserted as a gravity source is where the Moon is.
    double v_moon = sqrt(MU_EARTH / R_MOON);
    double m_moon = MU_MOON / G_SI;      // the mass whose GM the world feels
    uint64_t moon = cosmos_world_insert_body_as_gravity_source(world,
            cosmos_satellite_builder(m_moon, R_MOON * cos(phase), R_MOON * sin(phase), 0.0,
                                     -v_moon * sin(phase), v_moon * cos(phase), 0.0, R_SELENE),
            m_moon);
    if (moon == 0) { printf("moon insert failed\n"); return 1; }

    // The cosmos wrapper of the formula layer's Hill radius.
    double hill = cosmos_hill_radius_for(world, moon, R_MOON, E_MOON);
    printf("hill %.4e m  v_moon %.2f m/s\n", hill, v_moon);
"##;

const MO_TLI_C: &str = r##"    // ---- 3. trans-lunar injection through the command ring ---------------
    uint64_t base = 0, size = 0;
    if (cosmos_world_create_shared_arena(world, 4, 8, &base, &size) != 1) return 1;
    unsigned char *a = (unsigned char *)base;

    // Mandatory handshake: flags bits 16..32 declare command protocol 3, and
    // the drain rejects every command until that word is written.
    uint32_t flags = *(uint32_t *)(a + 12);
    *(uint32_t *)(a + 12) = (flags & 0xFFFFu) | (3u << 16);

    // CommandType 2 = SetVelocity: a0..a2 is the absolute velocity in m/s. The
    // probe is still at (R_LEO, 0, 0) with its insertion velocity, so the
    // vector the formula layer returned is the whole burn.
    uint64_t ring   = *(uint64_t *)(a + 96);   // cmd_ring_offset
    uint32_t stride = *(uint32_t *)(a + 56);   // cmd_slot_stride
    uint32_t cap    = *(uint32_t *)(a + 28);   // max_commands
    uint32_t n      = *(uint32_t *)(a + 44);   // cmd_write: pending commands
    unsigned char *slot = a + ring + (uint64_t)(n % cap) * stride;
    *(uint32_t *)(slot + 0)  = 2;              // SetVelocity
    *(uint32_t *)(slot + 4)  = 0;              // arena index of the probe
    *(double *)(slot + 8)    = v_tli.x;
    *(double *)(slot + 16)   = v_tli.y;
    *(double *)(slot + 24)   = v_tli.z;
    *(uint32_t *)(a + 44)    = n + 1;          // commit: the next step drains it

    if (cosmos_world_step(world, DT) < 0) return 1;
    if (cosmos_world_get_shared_arena_rejected_commands(world) != 0) {
        printf("the injection command was rejected\n");
        return 1;
    }
"##;

const MO_COAST_C: &str = r##"    // ---- 4. the coast to the lunar periapsis -----------------------------
    struct Vec3 p, v, mp, mv;
    int inside = 0, reached = 0, steps = 0;
    double prev = 0.0, dist = 0.0, v_rel = 0.0;
    for (; steps < 60000; steps++) {
        if (cosmos_world_step(world, DT) < 0) return 1;
        cosmos_body_translation_out(world, probe, &p);
        cosmos_body_linvel_out(world, probe, &v);
        cosmos_body_translation_out(world, moon, &mp);
        cosmos_body_linvel_out(world, moon, &mv);

        double dx = p.x - mp.x, dy = p.y - mp.y, dz = p.z - mp.z;
        double wx = v.x - mv.x, wy = v.y - mv.y, wz = v.z - mv.z;
        dist  = sqrt(dx * dx + dy * dy + dz * dz);
        v_rel = sqrt(wx * wx + wy * wy + wz * wz);
        double rdot = dx * wx + dy * wy + dz * wz;

        if (!inside) {                              // wait for the Hill sphere
            if (dist < hill) { inside = 1; prev = rdot; }
            continue;
        }
        if (prev <= 0.0 && rdot > 0.0) {             // the range rate turns
            reached = 1;
            break;
        }
        prev = rdot;
    }
    if (!reached) {
        printf("no lunar periapsis in %d steps\n", steps);
        cosmos_world_destroy(world);
        return 1;
    }
    printf("steps %d  r_min %.4e m  v_rel %.2f m/s\n", steps, dist, v_rel);
"##;

const MO_READ_C: &str = r##"    // ---- 5. read-back: state entries, batch snapshot, capture budget -----
    struct Vec3 pos, vel;
    if (cosmos_body_translation_out(world, probe, &pos) != 1) return 1;
    if (cosmos_body_linvel_out(world, probe, &vel) != 1) return 1;

    // 7 f64 per dynamic body: position x y z, then the quaternion i j k w.
    uint64_t handles[4];
    double values[4 * 7];
    uint32_t written = cosmos_world_dynamic_body_snapshot(world, handles, values, 4);
    if (written == 0) return 1;

    uint32_t row = 0;                       // match the handle, never the order
    for (uint32_t i = 0; i < written; i++) {
        if (handles[i] == probe) row = i;
    }

    double r_geo = sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
    double speed = sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z);
    printf("state r %.6e m  speed %.2f m/s\n", r_geo, speed);
    printf("slot %u (%.6e, %.6e, %.6e) m\n", row,
           values[row * 7], values[row * 7 + 1], values[row * 7 + 2]);

    // Capture at the measured periapsis: circularise where the probe is.
    double v_circ = sqrt(MU_MOON / dist);
    double a_lun  = 1.0 / (2.0 / dist - v_rel * v_rel / MU_MOON);
    printf("lunar alt %.0f km  v_circ %.2f  burn %.2f m/s  a %.4e m %s\n",
           (dist - R_SELENE) / 1e3, v_circ, v_rel - v_circ, a_lun,
           a_lun > 0.0 ? "bound" : "hyperbolic");

    cosmos_world_destroy(world);
    return 0;
}
"##;

const MO_RUN_C: &str = r##"// The complete Earth-Moon transfer: budget, world, injection, coast, read-back.
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU_EARTH  3.986004415e14   // m^3/s^2, EARTH_GM
#define MU_MOON   4.9028e12        // m^3/s^2, MOONS[0].gm
#define G_SI      6.6743e-11       // m^3/(kg s^2)
#define R_LEO     7.0e6            // m, 622 km above the equator
#define R_MOON    3.844e8          // m, the Moon's semi-major axis
#define E_MOON    0.0549           // eccentricity of the lunar orbit
#define R_SELENE  1.7374e6         // m, the Moon's mean radius
#define AIM       1.0e7            // m, aimed miss distance from the Moon's centre
#define DT        10.0             // s, one world step (the ABI cap)
#define PROBE_KG  1000.0

int main(void) {
    const double PI = 3.141592653589793;

    double v_leo = sqrt(MU_EARTH / R_LEO);
    struct Vec3 v0 = { 0.0, v_leo, 0.0 }, v_tli = { 0.0, 0.0, 0.0 };
    if (cosmos_hohmann_departure_velocity(MU_EARTH, R_LEO, R_MOON - AIM, v0, &v_tli) != 0) return 1;
    double dv1 = sqrt(v_tli.x * v_tli.x + v_tli.y * v_tli.y + v_tli.z * v_tli.z) - v_leo;

    double n_tli = 0.0, n_moon = 0.0;
    if (cosmos_mean_motion(MU_EARTH, 0.5 * (R_LEO + R_MOON - AIM), &n_tli) == 0) return 1;
    if (cosmos_mean_motion(MU_EARTH, R_MOON, &n_moon) == 0) return 1;
    double tof   = PI / n_tli;
    double phase = PI - n_moon * tof;
    printf("v_leo %.2f  dv1 %.2f  v_tli %.2f m/s\n", v_leo, dv1, v_tli.y);
    printf("tof %.1f s  phase %.3f deg\n", tof, phase * 180.0 / PI);

    struct CosmosWorld *world = cosmos_world_create(DT, 8, 0, 2, 1, 0.0);
    if (world == NULL) { printf("world create failed\n"); return 1; }
    if (!cosmos_world_set_central_body(world, 3)) return 1;
    if (cosmos_world_add_celestial(world, 3, 0) < 0) return 1;

    uint64_t probe = cosmos_world_insert_body(world,
            cosmos_satellite_builder(PROBE_KG, R_LEO, 0.0, 0.0, 0.0, v_leo, 0.0, 10.0));
    if (probe == 0) { printf("probe insert failed\n"); return 1; }

    double v_moon = sqrt(MU_EARTH / R_MOON);
    double m_moon = MU_MOON / G_SI;
    uint64_t moon = cosmos_world_insert_body_as_gravity_source(world,
            cosmos_satellite_builder(m_moon, R_MOON * cos(phase), R_MOON * sin(phase), 0.0,
                                     -v_moon * sin(phase), v_moon * cos(phase), 0.0, R_SELENE),
            m_moon);
    if (moon == 0) { printf("moon insert failed\n"); return 1; }

    double hill = cosmos_hill_radius_for(world, moon, R_MOON, E_MOON);
    printf("hill %.4e m  v_moon %.2f m/s\n", hill, v_moon);

    uint64_t base = 0, size = 0;
    if (cosmos_world_create_shared_arena(world, 4, 8, &base, &size) != 1) return 1;
    unsigned char *a = (unsigned char *)base;

    uint32_t flags = *(uint32_t *)(a + 12);
    *(uint32_t *)(a + 12) = (flags & 0xFFFFu) | (3u << 16);

    uint64_t ring   = *(uint64_t *)(a + 96);
    uint32_t stride = *(uint32_t *)(a + 56);
    uint32_t cap    = *(uint32_t *)(a + 28);
    uint32_t n      = *(uint32_t *)(a + 44);
    unsigned char *slot = a + ring + (uint64_t)(n % cap) * stride;
    *(uint32_t *)(slot + 0)  = 2;              // SetVelocity
    *(uint32_t *)(slot + 4)  = 0;              // arena index of the probe
    *(double *)(slot + 8)    = v_tli.x;
    *(double *)(slot + 16)   = v_tli.y;
    *(double *)(slot + 24)   = v_tli.z;
    *(uint32_t *)(a + 44)    = n + 1;

    if (cosmos_world_step(world, DT) < 0) return 1;
    if (cosmos_world_get_shared_arena_rejected_commands(world) != 0) {
        printf("the injection command was rejected\n");
        return 1;
    }

    struct Vec3 p, v, mp, mv;
    int inside = 0, reached = 0, steps = 0;
    double prev = 0.0, dist = 0.0, v_rel = 0.0;
    for (; steps < 60000; steps++) {
        if (cosmos_world_step(world, DT) < 0) return 1;
        cosmos_body_translation_out(world, probe, &p);
        cosmos_body_linvel_out(world, probe, &v);
        cosmos_body_translation_out(world, moon, &mp);
        cosmos_body_linvel_out(world, moon, &mv);

        double dx = p.x - mp.x, dy = p.y - mp.y, dz = p.z - mp.z;
        double wx = v.x - mv.x, wy = v.y - mv.y, wz = v.z - mv.z;
        dist  = sqrt(dx * dx + dy * dy + dz * dz);
        v_rel = sqrt(wx * wx + wy * wy + wz * wz);
        double rdot = dx * wx + dy * wy + dz * wz;

        if (!inside) {
            if (dist < hill) { inside = 1; prev = rdot; }
            continue;
        }
        if (prev <= 0.0 && rdot > 0.0) {
            reached = 1;
            break;
        }
        prev = rdot;
    }
    if (!reached) {
        printf("no lunar periapsis in %d steps\n", steps);
        cosmos_world_destroy(world);
        return 1;
    }
    printf("steps %d  r_min %.4e m  v_rel %.2f m/s\n", steps, dist, v_rel);

    struct Vec3 pos, vel;
    if (cosmos_body_translation_out(world, probe, &pos) != 1) return 1;
    if (cosmos_body_linvel_out(world, probe, &vel) != 1) return 1;

    uint64_t handles[4];
    double values[4 * 7];
    uint32_t written = cosmos_world_dynamic_body_snapshot(world, handles, values, 4);
    if (written == 0) return 1;

    uint32_t row = 0;
    for (uint32_t i = 0; i < written; i++) {
        if (handles[i] == probe) row = i;
    }

    double r_geo = sqrt(pos.x * pos.x + pos.y * pos.y + pos.z * pos.z);
    double speed = sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z);
    printf("state r %.6e m  speed %.2f m/s\n", r_geo, speed);
    printf("slot %u (%.6e, %.6e, %.6e) m\n", row,
           values[row * 7], values[row * 7 + 1], values[row * 7 + 2]);

    double v_circ = sqrt(MU_MOON / dist);
    double a_lun  = 1.0 / (2.0 / dist - v_rel * v_rel / MU_MOON);
    printf("lunar alt %.0f km  v_circ %.2f  burn %.2f m/s  a %.4e m %s\n",
           (dist - R_SELENE) / 1e3, v_circ, v_rel - v_circ, a_lun,
           a_lun > 0.0 ? "bound" : "hyperbolic");

    cosmos_world_destroy(world);
    return 0;
}
"##;

/// Earth-Moon transfer — a patched-conic walkthrough on `mps-cosmos`.
///
/// Prose lives in `i18n/locales/*.ftl`; the code lives in the constants above so
/// a snippet can never be mangled by the i18n pipeline.
pub fn MoonTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-moon", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("mo-tag") } }
                h1 { class: "page-title", { t!("mo-title") } }
                p { class: "page-desc", { t!("mo-desc") } }
            }
            div { class: "page-index", "T·22" }
        }

            // ── Page intro ─────────────────────────────────────────────
            div { class: "section-card",
                p { class: "p-lead", { t!("mo-intro") } }
            }

            // ── 1. Budget ──────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s1-title") } }
                p { class: "p-lead", { t!("mo-s1-p1") } }
                div { class: "code-block",
                    pre { code { { MO_BUDGET_RS } } }
                }
                p { class: "p-muted", { t!("mo-s1-p2") } }
                p { class: "p-muted", { t!("mo-s1-p3") } }
                p { class: "p-muted", { t!("mo-s1-p4") } }
            }

            // ── 2. World ───────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s2-title") } }
                p { class: "p-lead", { t!("mo-s2-p1") } }
                div { class: "code-block",
                    pre { code { { MO_WORLD_C } } }
                }
                p { class: "p-muted", { t!("mo-s2-p2") } }
                div { class: "code-block",
                    pre { code { { MO_STAGE_C } } }
                }
                p { class: "p-muted", { t!("mo-s2-p3") } }
                p { class: "p-muted", { t!("mo-s2-p4") } }
                div { class: "callout-note",
                    p { { t!("mo-s2-note") } }
                }
            }

            // ── 3. Injection ───────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s3-title") } }
                p { class: "p-lead", { t!("mo-s3-p1") } }
                div { class: "code-block",
                    pre { code { { MO_TLI_C } } }
                }
                p { class: "p-muted", { t!("mo-s3-p2") } }
                p { class: "p-muted", { t!("mo-s3-p3") } }
            }

            // ── 4. Coast ───────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s4-title") } }
                p { class: "p-lead", { t!("mo-s4-p1") } }
                div { class: "code-block",
                    pre { code { { MO_COAST_C } } }
                }
                p { class: "p-muted", { t!("mo-s4-p2") } }
                p { class: "p-muted", { t!("mo-s4-p3") } }
            }

            // ── 5. Read-back ───────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s5-title") } }
                p { class: "p-lead", { t!("mo-s5-p1") } }
                div { class: "code-block",
                    pre { code { { MO_READ_C } } }
                }
                p { class: "p-muted", { t!("mo-s5-p2") } }
                p { class: "p-muted", { t!("mo-s5-p3") } }
                p { class: "p-muted", { t!("mo-s5-p4") } }
            }

            // ── 6. The complete run ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("mo-s6-title") } }
                p { class: "p-lead", { t!("mo-s6-p1") } }
                div { class: "code-block",
                    pre { code { { MO_RUN_C } } }
                }
                p { class: "p-muted", { t!("mo-s6-p2") } }
            }

        }
    }
}
