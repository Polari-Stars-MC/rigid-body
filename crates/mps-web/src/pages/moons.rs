//! Solar-system major-planet regular-satellite table (from `mps_formula::celestial_data::MOONS`).
//!
//! One section of the single-page SSR, anchor `#sec-moons`. The data is injected at compile time from `mps-formula`
//! so it is not hard-coded and stays single-sourced with the physics library.

use crate::metrics::MOON_COUNT;
use dioxus::prelude::*;
use dioxus_i18n::t;
use mps_formula::celestial_data::MOONS;

/// Format metres as kilometres (with an approximate thousands separator).
fn km(meters: f64) -> String {
    format!("{:.1}", meters / 1_000.0)
}

/// Format seconds as days.
fn days(seconds: f64) -> String {
    format!("{:.2}", seconds / 86_400.0)
}

/// Format GM (m^3/s^2) in units of 10^9.
fn gm_g(m: f64) -> String {
    format!("{:.3}", m / 1e9)
}

pub fn Moons() -> Element {
    rsx! {
        section { id: "sec-moons", class: "doc-section",
            div { class: "page-head",
                div {
                    h1 { class: "page-title", { t!("moons-title") } }
                    p { class: "page-desc", { t!("moons-desc", count: MOON_COUNT) } }
                }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("moons-catalog-title") } }
                p { class: "p-lead", { t!("moons-catalog-lead") } }
                p { class: "p-muted", { t!("moons-source-note") } }

                div { class: "table-wrap",
                    table {
                        thead {
                            tr {
                                th { { t!("moons-col-planet") } }
                                th { { t!("moons-col-name") } }
                                th { { t!("moons-col-gm") } }
                                th { { t!("moons-col-radius") } }
                                th { { t!("moons-col-sma") } }
                                th { { t!("moons-col-period") } }
                            }
                        }
                        tbody {
                            for moon in MOONS.iter() {
                                tr {
                                    td { { moon.parent_planet } }
                                    td { { moon.name } }
                                    td { { gm_g(moon.gm) } }
                                    td { { km(moon.radius) } }
                                    td { { km(moon.semi_major_axis) } }
                                    td { { days(moon.orbital_period) } }
                                }
                            }
                        }
                    }
                }
            }

            div { class: "section-divider",
                h2 { class: "section-heading", { t!("moons-ffi-title") } }
                p { class: "p-lead", { t!("moons-ffi-lead") } }
                div { class: "code-block",
                    pre { code { { t!("moons-ffi-body") } } }
                }
            }
        }
    }
}
