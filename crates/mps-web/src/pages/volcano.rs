use dioxus::prelude::*;
use dioxus_i18n::t;

/// Volcano — eruptive plume flow, lava-bomb ejecta, heating and progressive
/// melting of rigid bodies.
pub fn Volcano() -> Element {
    rsx! {
        section { id: "sec-volcano", class: "doc-section",

            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("vol-tag") } }
                    h1 { class: "page-title", { t!("vol-title") } }
                    p { class: "page-desc", { t!("vol-desc") } }
                }
                div { class: "page-index", "09·B" }
            }

            // ── Models ──────────────────────────────────────────────────
            div { class: "section-card",
                h2 { { t!("vol-model-title") } }
                p { class: "p-lead", { t!("vol-model-lead") } }
                div { class: "feature-grid",
                    div { class: "feature-card",
                        h3 { { t!("vol-model-plume-title") } }
                        p { { t!("vol-model-plume-desc") } }
                    }
                    div { class: "feature-card",
                        h3 { { t!("vol-model-bomb-title") } }
                        p { { t!("vol-model-bomb-desc") } }
                    }
                    div { class: "feature-card",
                        h3 { { t!("vol-model-melt-title") } }
                        p { { t!("vol-model-melt-desc") } }
                    }
                }
            }

            // ── Melt pipeline ───────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vol-melt-title") } }
                p { class: "p-lead", { t!("vol-melt-lead") } }
                div { class: "code-block",
                    pre { code {
                        r#"dT/dt = heatExchangeRate · (T_exposure − T_body)     // Newtonian heat exchange
loss  = meltRate · (T − meltPoint) / meltPoint        // fraction of the remaining mass lost per second above the melting point
totalMass = originalMass · massScale                  // set_additional_mass rescales the additional-mass slot
massScale <= 5%  ->  set_enabled(false), the handle is written to out_melted"#
                    } }
                }
                p { class: "p-note", { t!("vol-melt-note") } }
            }

            // ── C ABI ───────────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vol-api-title") } }
                div { class: "code-block",
                    code {
                        "volcano_add(world, vent, plume_radius, plume_height, max_updraft, lava_temperature, ejecta_rate, out_id) -> u8\n"
                        "volcano_remove(world, id) / volcano_clear(world) -> u8\n"
                        "volcano_advance(world, dt) -> u8\n"
                        "volcano_sample_flow(world, point, out_flow) -> u8\n"
                        "volcano_sample_temperature(world, point, out_temp) -> u8\n"
                        "volcano_body_temperature(world, body_handle, out_temp) -> u8\n"
                        "volcano_set_body_temperature(world, body_handle, temperature) -> u8\n"
                        "volcano_apply(world, dt, melt_point, melt_rate, heat_exchange_rate, wake_up, out_bomb_count, out_melted, melted_capacity, out_melted_count) -> u8\n"
                    }
                }
                p { class: "p-note", { t!("vol-api-note") } }
            }

            // ── Java example ────────────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vol-java-title") } }
                p { class: "p-lead", { t!("vol-java-lead") } }
                div { class: "code-block",
                    pre { code {
                        r#"// Java -- RapierNative. Each frame a volcano takes two steps: advance -> apply -> worldStep
long world = RapierNative.worldCreate(0, -9.81, 0);
long body  = ...; // a wooden cart (a flammable/meltable object with a low melting point)

// 1) Register a volcano: base radius 200 m, column height 2000 m, core updraft 60 m/s,
//    lava temperature 0 -> basalt default 1473.15 K (~1200 C), 3 ejecta per second
long volcano = RapierNative.volcanoAdd(
        world,
        0, 0, 0,           // vent x/y/z (the vent; the column axis is vertical)
        200.0, 2000.0,     // plumeRadius (m), plumeHeight (m)
        60.0,              // maxUpdraft (m/s)
        0.0,               // lavaTemperature (K, 0 = default)
        3.0,               // ejectaRate (ejecta per second, 0 = no ejection)
        pVolcanoId);

// 2) Visualisation: sample the plume flow field and the exposure temperature
RapierNative.volcanoSampleFlow(world, 0, 500, 0, pFlow);        // out: 3×f64
RapierNative.volcanoSampleTemperature(world, 0, 500, 0, pTemp); // out: f64 (K)

// 3) Scripted preheating (optional): set an object straight to a red-hot state
RapierNative.volcanoSetBodyTemperature(world, body, 900.0);

// 4) Every frame: heating + melting. The cart melts at 600 K, melt rate 1.0, exchange rate 0.8 (1/s)
RapierNative.volcanoAdvance(world, dt);
RapierNative.volcanoApply(world,
        dt,
        600.0,   // meltPoint (K)
        1.0,     // meltRate (the fraction lost per second at twice the superheat)
        0.8,     // heatExchangeRate (1/s)
        1,       // wakeUp
        pBombs,          // out: ejecta count this call
        pMelted, 4,      // out: melted-handle slots (packed handles) + capacity
        pMeltedCount);   // out: melted count this call (per-call semantics)
RapierNative.worldStep(world, dt);

// 5) Read a rigid body's temperature for a UI health bar / smoke effect
RapierNative.volcanoBodyTemperature(world, body, pTemp);

// 6) The eruption is over
RapierNative.volcanoRemove(world, volcano);"#
                    } }
                }
                p { class: "p-note", { t!("vol-java-note") } }
            }

            // ── Stale-property notes ────────────────────────────────────
            div { class: "section-divider",
                h2 { class: "section-heading", { t!("vol-det-title") } }
                p { class: "p-lead", { t!("vol-det-lead") } }
                div { class: "callout-note",
                    p { { t!("vol-det-body") } }
                }
            }
        }
    }
}
