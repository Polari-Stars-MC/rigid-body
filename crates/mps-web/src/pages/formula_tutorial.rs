use dioxus::prelude::*;
use dioxus_i18n::t;

const EX_S4_C2: &str = r##"use mps_formula::celestial_data::EARTH_GM;
use mps_formula::spaceflight::{kepler_period, plane_change_delta_v};

let (r_leo, r_geo) = (6_778_137.0, 42_164_000.0);          // 400 km LEO / GEO, metres

let period = kepler_period(EARTH_GM, r_leo).expect("r > 0");
let v_leo = (EARTH_GM / r_leo).sqrt();
let dv_plane = plane_change_delta_v(v_leo, 28.5_f64.to_radians()).unwrap();

println!("LEO period {:.1} min, 28.5 deg plane change {:.0} m/s", period / 60.0, dv_plane);"##;

/// Formulas offline — a focused tutorial split out of the old examples chapter.
pub fn FormulaTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-formula", class: "doc-section",

        div { class: "page-head",
            div {
                div { class: "page-tag", { t!("tut-form-tag") } }
                h1 { class: "page-title", { t!("tut-form-title") } }
                p { class: "page-desc", { t!("tut-form-desc") } }
            }
            div { class: "page-index", "T·3" }
        }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ex-s4-title") } }
                p { class: "p-lead", { t!("ex-s4-p1") } }
                div { class: "code-block",
                    pre { code { { EX_S4_C2 } } }
                }
                p { class: "p-muted", { t!("ex-s4-p3") } }
            }

        }
    }
}
