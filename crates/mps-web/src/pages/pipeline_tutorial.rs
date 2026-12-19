use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S5_C1: &str = r##"softPipelineSetPushPop(world, 1);
softPipelineSetStrainLimit(world, 1.05, 0.9, 4);       // limit / omega / iterations
softPipelineSetBudget(world, 200_000, 600_000);        // per-step particle / edge caps

long rope = softBodyBuildRope(world,
        0, 0, 5, 0, 0, 0,     // start / end
        8, 1.0, 1e-5, 4,      // particles / particle mass / compliance / iterations
        1, 1, 0, 1);          // pin_start / pin_end / closed / bending

worldStep(world, 1.0 / 60.0);"##;

/// Pipelines and budgets — a focused tutorial split out of the old examples chapter.
pub fn PipelineTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-pipeline", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-pipe-tag") } }
                h1 { class: "page-title", { t!("tut-pipe-title") } }
                p { class: "page-desc", { t!("tut-pipe-desc") } }
            }
            div { class: "page-index", "T·4" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s5-title") } }
                div { class: "code-block",
                    pre { code { { EX_S5_C1 } } }
                }
                p { class: "p-muted", { t!("ex-s5-p2") } }
            }

        }
    }
}
