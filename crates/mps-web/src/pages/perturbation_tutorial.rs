use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets are C against cosmos.h and live in module-level constants: a
// literal inside `rsx!` is parsed as a format string, so every brace in C would
// start an interpolation. Interpolating the constant as an expression renders
// the text verbatim.

const PT_WORLD_C: &str = r##"// One world per degree: dt 10 s, 8 solver iterations, no CCD, mode 2 = Yoshida4,
// one substep, no n-body softening.
struct CosmosWorld *w = cosmos_world_create(DT_STEP, 8, 0, 2, 1, 0.0);
if (w == NULL) return 1;

// Earth twice: the central body (drag and diagnostic reference) and the field.
if (!cosmos_world_set_central_body(w, 3)) return fail(w);
// The degree is a request: the field caps it at Earth's own max_degree, 8.
if (cosmos_world_add_celestial(w, 3, (uint32_t)degree) < 0) return fail(w);

// The probe starts at periapsis, at the vis-viva speed of a 2.0e7 m orbit.
double rp = A_ORBIT * (1.0 - E_ORBIT);
double vp = sqrt(MU_EARTH * (2.0 / rp - 1.0 / A_ORBIT));
uint64_t probe = cosmos_world_insert_body(w, cosmos_satellite_builder(
        PROBE_KG, rp, 0.0, 0.0, 0.0, vp * cos(INC_RAD), vp * sin(INC_RAD), 10.0));
if (probe == 0) return fail(w);"##;

const PT_THIRD_C: &str = r##"// The Moon: a dynamic body on its own orbit, then a point source.
// add_n_body takes a body that is already inserted, plus the mass in kg.
double m_moon = MU_MOON / G_SI;
uint64_t moon = cosmos_world_insert_body(w, cosmos_satellite_builder(
        m_moon, MOON_A, 0.0, 0.0, 0.0, sqrt(MU_EARTH / MOON_A), 0.0, MOON_R));
if (moon == 0) return fail(w);
if (!cosmos_world_add_n_body(w, moon, m_moon)) return fail(w);

// The Sun: fixed at 1 AU on +x, inserted and registered in one call.
double m_sun = MU_SUN / G_SI;
if (cosmos_world_insert_body_as_gravity_source(w,
        cosmos_fixed_body_builder(AU_M, 0.0, 0.0), m_sun) == 0) {
    return fail(w);
}"##;

const PT_ELEMENTS_C: &str = r##"// Read the probe back and rebuild the elements from its state.
// 1 = ok, 0 = a read failed.
static int measure(struct CosmosWorld *w, uint64_t probe, Orbit *o) {
    struct Vec3 p, v, ev;
    if (cosmos_body_translation_out(w, probe, &p) != 1) return 0;
    if (cosmos_body_linvel_out(w, probe, &v) != 1) return 0;
    // 0 = ERR_OK. The vector points at periapsis and its length is e.
    if (cosmos_eccentricity_vector(p.x, p.y, p.z, v.x, v.y, v.z, MU_EARTH, &ev) != 0) return 0;

    double r  = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    double v2 = v.x * v.x + v.y * v.y + v.z * v.z;
    double hx = p.y * v.z - p.z * v.y;
    double hy = p.z * v.x - p.x * v.z;
    double hz = p.x * v.y - p.y * v.x;
    double h  = sqrt(hx * hx + hy * hy + hz * hz);
    double nm = sqrt(hx * hx + hy * hy);              // |z_hat x h|
    double e  = sqrt(ev.x * ev.x + ev.y * ev.y + ev.z * ev.z);

    o->a      = 1.0 / (2.0 / r - v2 / MU_EARTH);      // vis-viva, analytic
    o->energy = 0.5 * v2 - MU_EARTH / r;              // specific energy, analytic
    o->e      = e;
    double ci = hz / h;                               // clamp before acos
    if (ci > 1.0) ci = 1.0;
    if (ci < -1.0) ci = -1.0;
    o->inc    = acos(ci);
    o->raan   = atan2(hx, -hy);                       // the node line is (-hy, hx, 0)

    if (e > 1e-12 && nm > 1e-12) {
        // cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat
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

const PT_RATES_C: &str = r##"// ANALYTIC: mps-formula spaceflight::perturbation::sgp4_j2_secular_rates,
//   n        = sqrt(gm / a^3)                       (cosmos_mean_motion)
//   p        = a (1 - e^2)
//   raan_dot = -1.5  J2 n (Re/p)^2 cos i
//   argp_dot =  0.75 J2 n (Re/p)^2 (5 cos^2 i - 1)
// The same two lines are published as space_sgp4_j2_secular_rates in
// rigid_body.h; that header cannot share a translation unit with cosmos.h
// (both define struct Bool), so they are written here.
double n_mm = 0.0;
if (cosmos_mean_motion(MU_EARTH, A_ORBIT, &n_mm) != 0) return fail(w);  // 0 = ERR_OK

double pp   = A_ORBIT * (1.0 - E_ORBIT * E_ORBIT);
double j2f  = 1.5 * J2_EARTH * n_mm * pow(R_EQ / pp, 2.0);
double r_an = -j2f * cos(INC_RAD);
double w_an =  0.75 * J2_EARTH * n_mm * pow(R_EQ / pp, 2.0)
               * (5.0 * cos(INC_RAD) * cos(INC_RAD) - 1.0);"##;

const PT_LOOP_C: &str = r##"// Fly the run and accumulate what changed.
Orbit start, prev, now;
if (!measure(w, probe, &start)) return fail(w);
prev = start;

double raan_arc = 0.0, argp_arc = 0.0;
double da_max = 0.0, de_max = 0.0, err_max = 0.0, err_last = 0.0;
int steps = DAYS * DAY_STEPS;

for (int s = 0; s < steps; s++) {
    // -2 non-finite, -3 non-positive, -4 above the 10 s cap: nothing advanced.
    int rc = cosmos_world_step(w, DT_STEP);
    if (rc == -2 || rc == -3 || rc == -4) return fail(w);
    if (!measure(w, probe, &now)) return fail(w);

    // Unwrap both angles: a difference across the wrap is not a rotation.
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

const PT_RUN_C: &str = r##"// Orbital perturbations over a long run: harmonic degree, third bodies, energy bound.
// Includes cosmos.h only. The element reconstruction and the two analytic J2 rates
// are written inline, because the exits that publish them (space_state_to_elements,
// space_sgp4_j2_secular_rates) live in rigid_body.h, which cannot share a
// translation unit with cosmos.h: both headers define struct Bool.
#include "cosmos.h"
#include <math.h>
#include <stdio.h>

#define MU_EARTH   3.986004415e14         // m^3/s^2, EARTH_GM
#define R_EQ       6378136.3              // m, EARTH_EQ_RADIUS
#define J2_EARTH   0.00108262668355       // EARTH_J2
#define MU_MOON    4.9028e12              // m^3/s^2, MOONS[0].gm
#define MU_SUN     1.3271244004193938e20  // m^3/s^2, SUN_GM
#define G_SI       6.6743e-11             // m^3/(kg s^2), constants.rs G
#define AU_M       1.495978707e11         // m, constants.rs AU
#define MOON_A     3.844e8                // m, MOONS[0].semi_major_axis
#define MOON_R     1737400.0              // m, MOONS[0].radius
#define A_ORBIT    2.0e7                  // m, 3.1 Earth radii
#define E_ORBIT    0.01                   // eccentricity of the test orbit
#define INC_RAD    0.7853981633974483     // rad, 45 deg
#define DT_STEP    10.0                   // s, the ABI cap
#define DAY_STEPS  8640                   // steps in one day at DT_STEP
#define DAYS       10                     // length of every run
#define PROBE_KG   1000.0                 // kg

static const double PI = 3.141592653589793;

typedef struct {
    double a, e, inc, raan, argp, energy;
} Orbit;

// Destroy the world and answer "failed", so no error path leaks it.
static int fail(struct CosmosWorld *w) {
    cosmos_world_destroy(w);
    return 1;
}

// Keep an angle difference inside (-pi, pi].
static double wrap(double d) {
    while (d >  PI) d -= 2.0 * PI;
    while (d <= -PI) d += 2.0 * PI;
    return d;
}

// Read the probe back and rebuild the elements from its state.
// 1 = ok, 0 = a read failed.
static int measure(struct CosmosWorld *w, uint64_t probe, Orbit *o) {
    struct Vec3 p, v, ev;
    if (cosmos_body_translation_out(w, probe, &p) != 1) return 0;
    if (cosmos_body_linvel_out(w, probe, &v) != 1) return 0;
    // 0 = ERR_OK. The vector points at periapsis and its length is e.
    if (cosmos_eccentricity_vector(p.x, p.y, p.z, v.x, v.y, v.z, MU_EARTH, &ev) != 0) return 0;

    double r  = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    double v2 = v.x * v.x + v.y * v.y + v.z * v.z;
    double hx = p.y * v.z - p.z * v.y;
    double hy = p.z * v.x - p.x * v.z;
    double hz = p.x * v.y - p.y * v.x;
    double h  = sqrt(hx * hx + hy * hy + hz * hz);
    double nm = sqrt(hx * hx + hy * hy);              // |z_hat x h|
    double e  = sqrt(ev.x * ev.x + ev.y * ev.y + ev.z * ev.z);

    o->a      = 1.0 / (2.0 / r - v2 / MU_EARTH);      // vis-viva, analytic
    o->energy = 0.5 * v2 - MU_EARTH / r;              // specific energy, analytic
    o->e      = e;
    double ci = hz / h;                               // clamp before acos
    if (ci > 1.0) ci = 1.0;
    if (ci < -1.0) ci = -1.0;
    o->inc    = acos(ci);
    o->raan   = atan2(hx, -hy);                       // the node line is (-hy, hx, 0)

    if (e > 1e-12 && nm > 1e-12) {
        // cos(w) = n_hat . e_hat, sin(w) = (n_hat x e_hat) . h_hat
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

// One run: build the world, fly it, print what changed.
// 0 = ok, 1 = failed.
static int run(const char *label, int degree, int third_bodies, int integration) {
    // dt 10 s, 8 solver iterations, no CCD, the integration ordinal, 1 substep,
    // no n-body softening.
    struct CosmosWorld *w = cosmos_world_create(
            DT_STEP, 8, 0, (uint32_t)integration, 1, 0.0);
    if (w == NULL) return 1;

    // Earth twice: the central body for the diagnostics, the field at `degree`.
    if (!cosmos_world_set_central_body(w, 3)) return fail(w);
    // The degree is a request: the field caps it at Earth's own max_degree, 8.
    if (cosmos_world_add_celestial(w, 3, (uint32_t)degree) < 0) return fail(w);

    // The probe starts at periapsis, at the vis-viva speed of a 2.0e7 m orbit.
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
        // -2 non-finite, -3 non-positive, -4 above the 10 s cap: nothing advanced.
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

    // ANALYTIC: mps-formula spaceflight::perturbation::sgp4_j2_secular_rates.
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
    // 1. degree by degree: the same orbit, the field cut at 2, 3, 4, 5, 6.
    for (int d = 2; d <= 6; d++) {
        if (run("harmonics", d, 0, 2)) return 1;
    }
    // 2. the full field with the Moon and the Sun on top.
    if (run("with moon+sun", 8, 1, 2)) return 1;
    // 3. the same conservative run under three symplectic orders.
    if (run("verlet", 8, 0, 1)) return 1;
    if (run("yoshida4", 8, 0, 2)) return 1;
    if (run("forest-ruth8", 8, 0, 4)) return 1;
    return 0;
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
            div { class: "page-index", "T·27" }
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
                    pre { code { { PT_WORLD_C } } }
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
                    pre { code { { PT_THIRD_C } } }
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
                    pre { code { { PT_ELEMENTS_C } } }
                }

                p { class: "p-muted", { t!("pt-s4-p2") } }

                div { class: "code-block",
                    pre { code { { PT_RATES_C } } }
                }

                p { class: "p-muted", { t!("pt-s4-p3") } }
                p { class: "p-muted", { t!("pt-s4-p4") } }
            }

            // ── 5. Step options and the energy bound ───────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("pt-s5-title") } }
                p { class: "p-lead", { t!("pt-s5-p1") } }

                div { class: "code-block",
                    pre { code { { PT_LOOP_C } } }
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

                div { class: "code-block",
                    pre { code { { PT_RUN_C } } }
                }

                p { class: "p-muted", { t!("pt-s6-p2") } }
            }

        }
    }
}
