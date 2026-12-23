use dioxus::prelude::*;
use dioxus_i18n::t;

const OF_MAIN_C: &str = r##"/* ⟦激光全息、光镊、表面等离激元。|Holography, optical tweezers and surface plasmon resonance.⟧ */
#include <math.h>
#include <stdio.h>

#define C0 299792458.0
#define PI 3.141592653589793

int main(void) {
    double lambda = 532.0e-9;
    double angle = 30.0 * PI / 180.0;
    double fringe = lambda / (2.0 * sin(angle / 2.0));
    printf("holography fringe=%.4f um\n", fringe * 1.0e6);

    double power = 0.1, radius = 0.5e-6, waist = 1.0e-6;
    double medium = 1.33, particle = 1.5;
    double contrast = (particle * particle - medium * medium)
                    / (particle * particle + 2.0 * medium * medium);
    double stiffness = 32.0 * contrast * power * radius * radius * radius
                     / (medium * C0 * waist * waist * waist * waist);
    printf("tweezers contrast=%.4f stiffness=%.4e N/m\n", contrast, stiffness);

    double metal = -11.8, prism = 1.5;
    double dielectrics[2] = { 1.33, 1.0 };
    for (int i = 0; i < 2; i++) {
        double eps = dielectrics[i] * dielectrics[i];
        double ksp = sqrt(metal * eps / (metal + eps));
        printf("spr n=%.2f ksp=%.4f angle=%.3f deg\n", dielectrics[i], ksp,
               asin(ksp / prism) * 180.0 / PI);
    }
    return 0;
}"##;

const OF_MAIN_JNI: &str = r##"public final class OpticsFrontier {
    static final double C0 = 299792458.0;

    public static void main(String[] args) {
        double lambda = 532.0e-9, angle = Math.toRadians(30.0);
        double fringe = lambda / (2.0 * Math.sin(angle / 2.0));
        System.out.printf("holography fringe=%.4f um%n", fringe * 1.0e6);

        double power = 0.1, radius = 0.5e-6, waist = 1.0e-6;
        double medium = 1.33, particle = 1.5;
        double contrast = (particle * particle - medium * medium)
                / (particle * particle + 2.0 * medium * medium);
        double stiffness = 32.0 * contrast * power * radius * radius * radius
                / (medium * C0 * waist * waist * waist * waist);
        System.out.printf("tweezers contrast=%.4f stiffness=%.4e N/m%n", contrast, stiffness);

        double metal = -11.8, prism = 1.5;
        double[] dielectrics = { 1.33, 1.0 };
        for (double dielectric : dielectrics) {
            double eps = dielectric * dielectric;
            double ksp = Math.sqrt(metal * eps / (metal + eps));
            System.out.printf("spr n=%.2f ksp=%.4f angle=%.3f deg%n",
                    dielectric, ksp, Math.toDegrees(Math.asin(ksp / prism)));
        }
    }
}"##;

const OF_MAIN_RUST: &str = r##"// ⟦激光全息、光镊、表面等离激元。|Holography, optical tweezers and surface plasmon resonance.⟧
use mps_formula::constants::C;

fn main() {
    let lambda = 532.0e-9_f64;
    let angle = 30.0_f64.to_radians();
    let fringe = lambda / (2.0 * (angle / 2.0).sin());
    println!("holography fringe={:.4} um", fringe * 1.0e6);

    let power = 0.1_f64;
    let radius = 0.5e-6_f64;
    let waist = 1.0e-6_f64;
    let medium = 1.33_f64;
    let particle = 1.5_f64;
    let contrast = (particle * particle - medium * medium)
        / (particle * particle + 2.0 * medium * medium);
    let stiffness = 32.0 * contrast * power * radius.powi(3) / (medium * C * waist.powi(4));
    println!("tweezers contrast={contrast:.4} stiffness={stiffness:.4e} N/m");

    let metal = -11.8_f64;
    let prism = 1.5_f64;
    for dielectric in [1.33_f64, 1.0] {
        let eps = dielectric * dielectric;
        let ksp = (metal * eps / (metal + eps)).sqrt();
        println!(
            "spr n={dielectric:.2} ksp={ksp:.4} angle={:.3} deg",
            (ksp / prism).asin().to_degrees()
        );
    }
}"##;

/// Optics and frontier chapter.
pub fn OpticsFrontierTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-optics-frontier", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("of-tag") } }
                    h1 { class: "page-title", { t!("of-title") } }
                    p { class: "page-desc", { t!("of-desc") } }
                }
                div { class: "page-index", "T·77" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("of-s1-title") } }
                p { class: "p-lead", { t!("of-s1-p1") } }
                p { class: "p-muted", { t!("of-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("of-s2-title") } }
                p { class: "p-lead", { t!("of-s2-p1") } }
                p { class: "p-muted", { t!("of-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("of-s3-title") } }
                p { class: "p-lead", { t!("of-s3-p1") } }
                p { class: "p-muted", { t!("of-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("of-s4-title") } }
                p { class: "p-lead", { t!("of-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(OF_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(OF_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(OF_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("of-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("of-s5-title") } }
                p { class: "p-lead", { t!("of-s5-p1") } }
            }
        }
    }
}
