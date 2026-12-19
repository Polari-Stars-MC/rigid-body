use dioxus::prelude::*;
use dioxus_i18n::t;

// The snippets stay in module-level constants: a literal inside `rsx!` is parsed
// as a format string, so a brace in C or Java would start an interpolation.
// Every C name below is a published entry of the generated header
// (`include/rigid_body.h`); every Java name is the JNI surface of `mps-jni`.
// The arithmetic and the 400 m/s solver cap are the ones the engine actually
// implements, not values copied from a design note.

const CCD_S1_C1: &str = r##"// The arithmetic of one 1/60 s step at 900 m/s
#include <stdio.h>

int main(void) {
    double travel   = 900.0 / 60.0;    // 15.000 m
    double walls    = travel / 0.02;   // 750 walls of 20 mm
    double crossing = 0.02 / 900.0;    // 22.2 microseconds

    printf("%.3f m per step, %.0f walls, %.1f us to cross\n",
           travel, walls, crossing * 1e6);

    double realized = 400.0 / 60.0;    // the solver caps speed at 400 m/s
    printf("%.4f m realized, %.0f wall thicknesses\n", realized, realized / 0.02);
    return 0;
}

// 15.000 m per step, 750 walls, 22.2 us to cross
// 6.6667 m realized, 333 wall thicknesses"##;

const CCD_S2_C1: &str = r##"// The C entries behind the Java names: a struct Bool and a byte twin
struct Bool enabled = rigid_body_enable_ccd(world, body, Bool_TRUE);
if (!enabled._0) { /* last_error_code() */ }

if (!rigid_body_enable_ccd_flag(world, body, Bool_TRUE)) { /* same call, byte result */ }

uint8_t ccd = rigid_body_ccd_enabled(world, body);   // 0 = off, or the query failed
if (!ccd) { /* a real off still leaves the error slot clear */ }

// The budget belongs to the world, not to the body
// dt = 1/60 s, 4 solver iterations, 4 CCD substeps
struct Bool budget = world_set_integration_parameters(world, 1.0 / 60.0, 4, 4);
if (!budget._0) { /* last_error_code() */ }"##;

const CCD_S3_C1: &str = r##"// Java: the budget first, then the body flag; read both back after writing
if (!worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 4))
    throw new IllegalStateException("substeps: " + abiLastErrorCode());
if (!rigidBodyEnableCcd(world, bullet, 1))
    throw new IllegalStateException("enable: " + abiLastErrorCode());
if (!rigidBodyGetCcdEnabled(world, bullet))
    throw new IllegalStateException("readback: " + abiLastErrorCode());

// Budget off, body flag untouched; put the budget back to restore the sweep
worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 0);
worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 4);"##;

const CCD_S4_C1: &str = r##"// Time only worldStep; the per-frame reset stands outside the measured region
static long timeSteps(long world, long bullet, int frames) {
    long ns = 0;
    for (int f = 0; f < frames; f++) {
        rigidBodySetTranslation(world, bullet, 0, 0, 0, 1);
        rigidBodySetLinvel(world, bullet, 900, 0, 0, 1);
        long t0 = System.nanoTime();
        worldStep(world, 1.0 / 60.0);
        ns += System.nanoTime() - t0;
    }
    return ns;
}

long on  = timeSteps(worldOn,  bulletOn,  600);   // ccd_substeps = 4
long off = timeSteps(worldOff, bulletOff, 600);   // ccd_substeps = 0
System.out.printf("ccd on : %.3f ms/step%n", on  / 6.0e8);
System.out.printf("ccd off: %.3f ms/step%n", off / 6.0e8);"##;

const CCD_S6_C1: &str = r##"// Complete scene: a 900 m/s bullet against a 20 mm wall, CCD on then off
long world = worldCreate(0, 0, 0);
try (Arena arena = Arena.ofConfined()) {
    // 1. The bullet: dynamic, 10 mm diameter
    long builder = rigidBodyBuilderCreate(0);            // BodyStatus_Dynamic
    rigidBodyBuilderSetTranslation(builder, 0, 0, 0);
    rigidBodyBuilderSetLinvel(builder, 900, 0, 0);
    long bullet = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));
    if (bullet < 0) throw new IllegalStateException("bullet: " + abiLastErrorCode());
    if (worldInsertColliderWithParent(world, colliderBuilderBuild(
            colliderBuilderCreateSphere(0, 0, 0, 0.005)), bullet) < 0)
        throw new IllegalStateException("bullet collider: " + abiLastErrorCode());

    // 2. The wall: 20 mm thick, parentless, so it never moves
    if (worldInsertCollider(world, colliderBuilderBuild(
            colliderBuilderCreateObb(4, 0, 0, 0.01, 1, 1, 0, 0, 0, 1))) < 0)
        throw new IllegalStateException("wall: " + abiLastErrorCode());

    // 3. CCD: four substeps and the bullet flag
    if (!worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 4))
        throw new IllegalStateException("substeps: " + abiLastErrorCode());
    if (!rigidBodyEnableCcd(world, bullet, 1))
        throw new IllegalStateException("enable: " + abiLastErrorCode());

    // 4. One shot with CCD, then the same shot with the budget at zero
    MemorySegment x = arena.allocate(24);
    worldStep(world, 1.0 / 60.0);
    rigidBodyGetTranslationOut(world, bullet, x.address());
    System.out.printf("ccd on : x = %.4f m%n", x.get(ValueLayout.JAVA_DOUBLE, 0));

    rigidBodySetTranslation(world, bullet, 0, 0, 0, 1);
    rigidBodySetLinvel(world, bullet, 900, 0, 0, 1);
    worldSetIntegrationParameters(world, 1.0 / 60.0, 4, 0);
    worldStep(world, 1.0 / 60.0);
    rigidBodyGetTranslationOut(world, bullet, x.address());
    System.out.printf("ccd off: x = %.4f m%n", x.get(ValueLayout.JAVA_DOUBLE, 0));
} finally {
    worldDestroy(world);
}"##;

/// CCD and fast projectiles — the arithmetic of tunnelling, the two switches,
/// the measured cost, and one complete bullet-versus-thin-wall scene.
///
/// Prose lives in `i18n/locales/*.ftl` (`ccd-*`); the code lives in the
/// constants above so a snippet can never be mangled by the i18n pipeline.
pub fn CcdTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-ccd", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("ccd-tag") } }
                h1 { class: "page-title", { t!("ccd-title") } }
                p { class: "page-desc", { t!("ccd-desc") } }
            }
            div { class: "page-index", "T·19" }
        }

        // ── Opening ─────────────────────────────────────────────────────
        div { class: "section-card",
            p { class: "p-lead", { t!("ccd-intro") } }
        }

        // ── 1. The arithmetic of a missed wall ──────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s1-title") } }
            p { class: "p-lead", { t!("ccd-s1-p1") } }
            p { class: "p-muted", { t!("ccd-s1-p2") } }
            p { class: "p-muted", { t!("ccd-s1-p3") } }
            div { class: "code-block",
                pre { code { { CCD_S1_C1 } } }
            }
            p { class: "p-muted", { t!("ccd-s1-p4") } }
        }

        // ── 2. The two switches ────────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s2-title") } }
            p { class: "p-lead", { t!("ccd-s2-p1") } }
            div { class: "table-wrap",
                table {
                    thead { tr {
                        th { { t!("ccd-s2-th1") } }
                        th { { t!("ccd-s2-th2") } }
                    } }
                    tbody {
                        tr {
                            td { "rigid_body_enable_ccd / rigidBodyEnableCcd" }
                            td { { t!("ccd-s2-r1c2") } }
                        }
                        tr {
                            td { "rigid_body_enable_ccd_flag" }
                            td { { t!("ccd-s2-r2c2") } }
                        }
                        tr {
                            td { "rigid_body_ccd_enabled / rigidBodyGetCcdEnabled" }
                            td { { t!("ccd-s2-r3c2") } }
                        }
                        tr {
                            td { "world_set_integration_parameters / worldSetIntegrationParameters" }
                            td { { t!("ccd-s2-r4c2") } }
                        }
                        tr {
                            td { "world_apply_runtime_settings / worldApplyRuntimeSettings" }
                            td { { t!("ccd-s2-r5c2") } }
                        }
                    }
                }
            }
            div { class: "code-block",
                pre { code { { CCD_S2_C1 } } }
            }
            p { class: "p-muted", { t!("ccd-s2-p2") } }
            p { class: "p-muted", { t!("ccd-s2-p3") } }
        }

        // ── 3. Spending the budget in the step ─────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s3-title") } }
            p { class: "p-lead", { t!("ccd-s3-p1") } }
            div { class: "code-block",
                pre { code { { CCD_S3_C1 } } }
            }
            p { class: "p-muted", { t!("ccd-s3-p2") } }
            p { class: "p-muted", { t!("ccd-s3-p3") } }
        }

        // ── 4. The measured cost ───────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s4-title") } }
            p { class: "p-lead", { t!("ccd-s4-p1") } }
            div { class: "code-block",
                pre { code { { CCD_S4_C1 } } }
            }
            p { class: "p-muted", { t!("ccd-s4-p2") } }
            p { class: "p-muted", { t!("ccd-s4-p3") } }
        }

        // ── 5. What CCD does not fix ───────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s5-title") } }
            p { class: "p-lead", { t!("ccd-s5-p1") } }
            ul { class: "ul-plain",
                li { { t!("ccd-s5-li1") } }
                li { { t!("ccd-s5-li2") } }
                li { { t!("ccd-s5-li3") } }
                li { { t!("ccd-s5-li4") } }
            }
            p { class: "p-muted", { t!("ccd-s5-p2") } }
        }

        // ── 6. The complete scene ──────────────────────────────────────
        div { class: "section-divider",
            h2 { class: "section-heading", { t!("ccd-s6-title") } }
            p { class: "p-lead", { t!("ccd-s6-p1") } }
            p { class: "p-muted", { t!("ccd-s6-p2") } }
            div { class: "code-block",
                pre { code { { CCD_S6_C1 } } }
            }
        }

        }
    }
}
