use dioxus::prelude::*;
use dioxus_i18n::t;

const LF_MAIN_C: &str = r##"/* ⟦ALADDIN电偶极矩、ISOLDE银同位素质量、nTOF飞行时间。|ALADDIN EDM, ISOLDE silver masses and nTOF time of flight.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define C0 299792458.0
#define E 1.602176634e-19
#define U 1.66053906660e-27
#define PI 3.141592653589793

int main(void) {
    double edm = 1.0e-26 * E * 1.0e-2;
    printf("aladdin delta_f=%.3e Hz delta_E=%.1e eV\n",
           2.0 * edm * 1.0e6 / H, edm * 1.0e6 / E);

    double mass = 130.0 * U;
    double fc = E * 7.0 / (2.0 * PI * mass);
    printf("isolde 130Ag B=7 T f_c=%.4f MHz 1keV=%.4f Hz\n",
           fc / 1.0e6, fc * (1.0e3 / (130.0 * 931.5e6)));

    double energies[2] = { 1.0, 1000.0 };
    for (int i = 0; i < 2; i++) {
        double v = sqrt(2.0 * energies[i] * E / 1.675e-27);
        printf("ntof E=%.0f eV t=%.3f ms v=%.3e m/s\n",
               energies[i], 185.0 / v * 1000.0, v);
    }
    return 0;
}"##;

const LF_MAIN_JNI: &str = r##"public final class LargeFacilities {
    static final double H = 6.62607015e-34;
    static final double E = 1.602176634e-19;
    static final double U = 1.66053906660e-27;

    public static void main(String[] args) {
        double edm = 1.0e-26 * E * 1.0e-2;
        System.out.printf("aladdin delta_f=%.3e Hz delta_E=%.1e eV%n",
                2.0 * edm * 1.0e6 / H, edm * 1.0e6 / E);

        double mass = 130.0 * U;
        double fc = E * 7.0 / (2.0 * Math.PI * mass);
        System.out.printf("isolde 130Ag B=7 T f_c=%.4f MHz 1keV=%.4f Hz%n",
                fc / 1.0e6, fc * (1.0e3 / (130.0 * 931.5e6)));

        for (double energy : new double[] { 1.0, 1000.0 }) {
            double v = Math.sqrt(2.0 * energy * E / 1.675e-27);
            System.out.printf("ntof E=%.0f eV t=%.3f ms v=%.3e m/s%n",
                    energy, 185.0 / v * 1000.0, v);
        }
    }
}"##;

const LF_MAIN_RUST: &str = r##"// ⟦ALADDIN电偶极矩、ISOLDE银同位素质量、nTOF飞行时间。|ALADDIN EDM, ISOLDE silver masses and nTOF time of flight.⟧
use mps_formula::constants::H_PLANCK;

const E: f64 = 1.602_176_634e-19;
const U: f64 = 1.660_539_066_60e-27;

fn main() {
    let edm = 1.0e-26 * E * 1.0e-2;
    println!(
        "aladdin delta_f={:.3e} Hz delta_E={:.1e} eV",
        2.0 * edm * 1.0e6 / H_PLANCK,
        edm * 1.0e6 / E
    );

    let mass = 130.0 * U;
    let fc = E * 7.0 / (2.0 * std::f64::consts::PI * mass);
    println!(
        "isolde 130Ag B=7 T f_c={:.4} MHz 1keV={:.4} Hz",
        fc / 1.0e6,
        fc * (1.0e3 / (130.0 * 931.5e6))
    );

    for energy in [1.0_f64, 1000.0] {
        let velocity = (2.0 * energy * E / 1.675e-27).sqrt();
        println!(
            "ntof E={energy:.0} eV t={:.3} ms v={:.3e} m/s",
            185.0 / velocity * 1000.0,
            velocity
        );
    }
}"##;

/// Large-facility basic-physics chapter.
pub fn LargeFacilitiesExperimentsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-large-facilities-experiments", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("lf-tag") } }
                    h1 { class: "page-title", { t!("lf-title") } }
                    p { class: "page-desc", { t!("lf-desc") } }
                }
                div { class: "page-index", "T·84" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("lf-s1-title") } }
                p { class: "p-lead", { t!("lf-s1-p1") } }
                p { class: "p-muted", { t!("lf-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("lf-s2-title") } }
                p { class: "p-lead", { t!("lf-s2-p1") } }
                p { class: "p-muted", { t!("lf-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("lf-s3-title") } }
                p { class: "p-lead", { t!("lf-s3-p1") } }
                p { class: "p-muted", { t!("lf-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("lf-s4-title") } }
                p { class: "p-lead", { t!("lf-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(LF_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(LF_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(LF_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("lf-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("lf-s5-title") } }
                p { class: "p-lead", { t!("lf-s5-p1") } }
            }
        }
    }
}
