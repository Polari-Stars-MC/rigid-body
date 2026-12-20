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
                        { crate::code_loc::loc(r#"dT/dt = heatExchangeRate · (T_exposure − T_body)     // ⟦牛顿热交换|Newtonian heat exchange⟧
loss  = meltRate · (T − meltPoint) / meltPoint        // ⟦超过熔点后每秒损失的剩余质量比例|fraction of the remaining mass lost per second above the melting point⟧
totalMass = originalMass · massScale                  // ⟦set_additional_mass 重新缩放附加质量槽|set_additional_mass rescales the additional-mass slot⟧
massScale <= 5%  ->  set_enabled(false), ⟦句柄会写入 out_melted|the handle is written to out_melted⟧"#) }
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
                        { crate::code_loc::loc(r#"// ⟦Java -- RapierNative。每一帧火山分两步：advance -> apply -> worldStep|Java -- RapierNative. Each frame a volcano takes two steps: advance -> apply -> worldStep⟧
long world = RapierNative.worldCreate(0, -9.81, 0);
long body  = ...; // ⟦一辆木车（熔点低的可燃/可熔物体）|a wooden cart (a flammable/meltable object with a low melting point)⟧

// ⟦1) 注册火山：底部半径 200 m，柱高 2000 m，核心上升气流 60 m/s，|1) Register a volcano: base radius 200 m, column height 2000 m, core updraft 60 m/s,⟧
//    ⟦熔岩温度 0 -> 玄武岩默认 1473.15 K（约 1200 C），每秒 3 个喷发物|lava temperature 0 -> basalt default 1473.15 K (~1200 C), 3 ejecta per second⟧
long volcano = RapierNative.volcanoAdd(
        world,
        0, 0, 0,           // ⟦vent x/y/z（火山口；柱轴为竖直方向）|vent x/y/z (the vent; the column axis is vertical)⟧
        200.0, 2000.0,     // ⟦plumeRadius (m)，plumeHeight (m)|plumeRadius (m), plumeHeight (m)⟧
        60.0,              // ⟦maxUpdraft (m/s)|maxUpdraft (m/s)⟧
        0.0,               // ⟦lavaTemperature（K，0 = 默认）|lavaTemperature (K, 0 = default)⟧
        3.0,               // ⟦ejectaRate（每秒喷发物数，0 = 不喷发）|ejectaRate (ejecta per second, 0 = no ejection)⟧
        pVolcanoId);

// ⟦2) 可视化：采样羽流流场和暴露温度|2) Visualisation: sample the plume flow field and the exposure temperature⟧
RapierNative.volcanoSampleFlow(world, 0, 500, 0, pFlow);        // ⟦输出：3×f64|out: 3×f64⟧
RapierNative.volcanoSampleTemperature(world, 0, 500, 0, pTemp); // ⟦输出：f64 (K)|out: f64 (K)⟧

// ⟦3) 脚本预热（可选）：将物体直接置为赤热状态|3) Scripted preheating (optional): set an object straight to a red-hot state⟧
RapierNative.volcanoSetBodyTemperature(world, body, 900.0);

// ⟦4) 每帧：加热 + 熔化。木车在 600 K 熔化，melt rate 1.0，exchange rate 0.8 (1/s)|4) Every frame: heating + melting. The cart melts at 600 K, melt rate 1.0, exchange rate 0.8 (1/s)⟧
RapierNative.volcanoAdvance(world, dt);
RapierNative.volcanoApply(world,
        dt,
        600.0,   // ⟦meltPoint (K)|meltPoint (K)⟧
        1.0,     // ⟦meltRate（两倍过热度下每秒损失的比例）|meltRate (the fraction lost per second at twice the superheat)⟧
        0.8,     // ⟦heatExchangeRate (1/s)|heatExchangeRate (1/s)⟧
        1,       // ⟦wakeUp|wakeUp⟧
        pBombs,          // ⟦输出：本次调用的喷发物数量|out: ejecta count this call⟧
        pMelted, 4,      // ⟦输出：熔化句柄槽（打包句柄）+ 容量|out: melted-handle slots (packed handles) + capacity⟧
        pMeltedCount);   // ⟦输出：本次调用的熔化数量（按次调用语义）|out: melted count this call (per-call semantics)⟧
RapierNative.worldStep(world, dt);

// ⟦5) 读取刚体温度，用于 UI 血条 / 烟雾效果|5) Read a rigid body's temperature for a UI health bar / smoke effect⟧
RapierNative.volcanoBodyTemperature(world, body, pTemp);

// ⟦6) 喷发结束|6) The eruption is over⟧
RapierNative.volcanoRemove(world, volcano);"#) }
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
