use dioxus::prelude::*;
use dioxus_i18n::t;

const HYDRO_MAIN_C: &str = r##"/* ⟦托里拆利、文丘里与雷诺数。|Torricelli, Venturi and the Reynolds number.⟧ */
#include <stdio.h>

int main(void) {
    /* ⟦托里拆利水银柱：h = p / (rho g)。|Torricelli's mercury column: h = p / (rho g).⟧ */
    double pressure = 101325.0, mercury_density = 13546.0, gravity = 9.80665;
    double column = pressure / (mercury_density * gravity);
    printf("torricelli h=%.4f m  (%.1f mmHg)\n", column, column * 1000.0);

    /* ⟦文丘里：4:1 收缩，入口 2 m/s，水 1000 kg/m^3。|Venturi: 4:1 contraction, 2 m/s inlet, water at 1000 kg/m^3.⟧ */
    double density = 1000.0, v1 = 2.0, area_ratio = 4.0;
    double v2 = v1 * area_ratio;
    double drop = 0.5 * density * (v2 * v2 - v1 * v1);
    printf("venturi v2=%.1f m/s  dp=%.0f Pa\n", v2, drop);

    /* ⟦雷诺数：50 mm 管、1 m/s、mu = 1e-3 Pa s。|Reynolds number: 50 mm pipe, 1 m/s, mu = 1e-3 Pa s.⟧ */
    double viscosity = 1.0e-3, diameter = 0.05, speed = 1.0;
    double re = density * speed * diameter / viscosity;
    double critical = 2300.0 * viscosity / (density * diameter);
    printf("reynolds Re=%.0f  critical v=%.4f m/s\n", re, critical);
    return 0;
}"##;

const HYDRO_MAIN_JNI: &str = r##"public final class FluidMechanics {
    // ⟦这三个闭式不在 JNI 面里，宿主直接重复公式。|These three closed forms are not on the JNI surface, so the host repeats the formulas.⟧
    public static void main(String[] args) {
        double pressure = 101325.0, mercuryDensity = 13546.0, gravity = 9.80665;
        double column = pressure / (mercuryDensity * gravity);
        System.out.printf("torricelli h=%.4f m  (%.1f mmHg)%n", column, column * 1000.0);

        double density = 1000.0, v1 = 2.0, areaRatio = 4.0;
        double v2 = v1 * areaRatio;
        double drop = 0.5 * density * (v2 * v2 - v1 * v1);
        System.out.printf("venturi v2=%.1f m/s  dp=%.0f Pa%n", v2, drop);

        double viscosity = 1.0e-3, diameter = 0.05, speed = 1.0;
        double re = density * speed * diameter / viscosity;
        double critical = 2300.0 * viscosity / (density * diameter);
        System.out.printf("reynolds Re=%.0f  critical v=%.4f m/s%n", re, critical);
    }
}"##;

const HYDRO_MAIN_RUST: &str = r##"// ⟦托里拆利、文丘里与雷诺数；公式层直接调用。|Torricelli, Venturi and Reynolds; the formula layer is called directly.⟧
use mps_formula::fluid::flow_regime;
use mps_formula::scientists::osborne_reynolds::formulas::{
    critical_velocity, reynolds_number_pipe,
};

fn main() {
    // ⟦水银柱高度。|Mercury column height.⟧
    let pressure = 101_325.0;
    let mercury_density = 13_546.0;
    let gravity = 9.806_65;
    let column = pressure / (mercury_density * gravity);
    println!("torricelli h={column:.4} m  ({:.1} mmHg)", column * 1000.0);

    // ⟦文丘里：同一高度下的总压守恒。|Venturi: total pressure is conserved at one elevation.⟧
    let density = 1000.0_f64;
    let (v1, area_ratio) = (2.0_f64, 4.0_f64);
    let v2 = v1 * area_ratio;
    let p1 = mps_formula::fluid::bernoulli_pressure_checked(0.0, density, v1, 0.0, 0.0)
        .expect("v1 is finite");
    let p2 = mps_formula::fluid::bernoulli_pressure_checked(0.0, density, v2, 0.0, 0.0)
        .expect("v2 is finite");
    println!("venturi v2={v2:.1} m/s  dp={:.0} Pa", p1 - p2);

    // ⟦雷诺数与 2300 对应的临界速度。|Reynolds number and the critical speed for 2300.⟧
    let (viscosity, diameter, speed) = (1.0e-3_f64, 0.05_f64, 1.0_f64);
    let re = reynolds_number_pipe(density, speed, diameter, viscosity).expect("positive inputs");
    let critical = critical_velocity(2300.0, viscosity, density, diameter).expect("positive inputs");
    println!(
        "reynolds Re={re:.0}  regime={}  critical v={critical:.4} m/s",
        flow_regime(re)
    );
}"##;

/// Fluid mechanics chapter.
pub fn HydrodynamicsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-hydrodynamics", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("hydro-tag") } }
                    h1 { class: "page-title", { t!("hydro-title") } }
                    p { class: "page-desc", { t!("hydro-desc") } }
                }
                div { class: "page-index", "T·65" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("hydro-s1-title") } }
                p { class: "p-lead", { t!("hydro-s1-p1") } }
                p { class: "p-muted", { t!("hydro-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("hydro-s2-title") } }
                p { class: "p-lead", { t!("hydro-s2-p1") } }
                p { class: "p-muted", { t!("hydro-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("hydro-s3-title") } }
                p { class: "p-lead", { t!("hydro-s3-p1") } }
                p { class: "p-muted", { t!("hydro-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("hydro-s4-title") } }
                p { class: "p-lead", { t!("hydro-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(HYDRO_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(HYDRO_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(HYDRO_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("hydro-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("hydro-s5-title") } }
                p { class: "p-lead", { t!("hydro-s5-p1") } }
            }
        }
    }
}
