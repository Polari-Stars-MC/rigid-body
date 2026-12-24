use dioxus::prelude::*;
use dioxus_i18n::t;

const SP_MAIN_C: &str = r##"/* ⟦单光子双缝、法拉第旋转、磁扭秤、法布里-珀罗。|Single-photon two-slit, Faraday rotation, magnetic torsion and Fabry-Perot.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define C0 299792458.0
#define PI 3.141592653589793

int main(void) {
    double lambda = 632.8e-9, slit = 0.1e-3, distance = 1.0;
    printf("two-slit fringe=%.3f mm photons@1pW=%.3e/s\n",
           lambda * distance / slit * 1000.0, 1.0e-12 / (H * C0 / lambda));

    double theta = 4.4 * 0.5 * 0.1;
    printf("faraday theta=%.3f rad (%.2f deg)\n", theta, theta * 180.0 / PI);

    printf("magnetic torque tau=%.3e N m torsion T=%.3f s\n",
           1.0e-3 * 0.5, 2.0 * PI * sqrt(1.0e-5 / 1.0e-3));

    double fsr = C0 / (2.0 * 0.01), fsr_w = 633.0e-9 * 633.0e-9 / (2.0 * 0.01);
    double finesse = PI * sqrt(0.95) / (1.0 - 0.95);
    printf("fabry-perot FSR=%.3f GHz (%.4f nm) finesse=%.2f resolution=%.1f MHz\n",
           fsr / 1.0e9, fsr_w * 1.0e9, finesse, fsr / finesse / 1.0e6);
    return 0;
}"##;

const SP_MAIN_JNI: &str = r##"public final class SinglePhotonMagneto {
    static final double H = 6.62607015e-34;
    static final double C0 = 299792458.0;

    public static void main(String[] args) {
        double lambda = 632.8e-9, slit = 0.1e-3, distance = 1.0;
        System.out.printf("two-slit fringe=%.3f mm photons@1pW=%.3e/s%n",
                lambda * distance / slit * 1000.0, 1.0e-12 / (H * C0 / lambda));
        double theta = 4.4 * 0.5 * 0.1;
        System.out.printf("faraday theta=%.3f rad (%.2f deg)%n", theta, Math.toDegrees(theta));
        System.out.printf("magnetic torque tau=%.3e N m torsion T=%.3f s%n",
                1.0e-3 * 0.5, 2.0 * Math.PI * Math.sqrt(1.0e-5 / 1.0e-3));

        double fsr = C0 / (2.0 * 0.01), fsrW = 633.0e-9 * 633.0e-9 / (2.0 * 0.01);
        double finesse = Math.PI * Math.sqrt(0.95) / (1.0 - 0.95);
        System.out.printf("fabry-perot FSR=%.3f GHz (%.4f nm) finesse=%.2f resolution=%.1f MHz%n",
                fsr / 1.0e9, fsrW * 1.0e9, finesse, fsr / finesse / 1.0e6);
    }
}"##;

const SP_MAIN_RUST: &str = r##"// ⟦单光子双缝、法拉第旋转、磁扭秤、法布里-珀罗。|Single-photon two-slit, Faraday rotation, magnetic torsion and Fabry-Perot.⟧
use mps_formula::constants::{C, H_PLANCK};

fn main() {
    let lambda = 632.8e-9_f64;
    let slit = 0.1e-3_f64;
    let distance = 1.0_f64;
    println!(
        "two-slit fringe={:.3} mm photons@1pW={:.3e}/s",
        lambda * distance / slit * 1000.0,
        1.0e-12 / (H_PLANCK * C / lambda)
    );

    let theta = 4.4_f64 * 0.5 * 0.1;
    println!(
        "faraday theta={theta:.3} rad ({:.2} deg)",
        theta.to_degrees()
    );
    println!(
        "magnetic torque tau={:.3e} N m torsion T={:.3} s",
        1.0e-3 * 0.5,
        2.0 * std::f64::consts::PI * (1.0e-5_f64 / 1.0e-3).sqrt()
    );

    let fsr = C / (2.0 * 0.01);
    let fsr_w = 633.0e-9 * 633.0e-9 / (2.0 * 0.01);
    let finesse = std::f64::consts::PI * 0.95_f64.sqrt() / (1.0 - 0.95);
    println!(
        "fabry-perot FSR={:.3} GHz ({:.4} nm) finesse={finesse:.2} resolution={:.1} MHz",
        fsr / 1.0e9,
        fsr_w * 1.0e9,
        fsr / finesse / 1.0e6
    );
}"##;

/// Single-photon, magneto-optics and interferometry chapter.
pub fn SinglePhotonMagnetoOpticsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-single-photon-magneto-optics", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("sp-tag") } }
                    h1 { class: "page-title", { t!("sp-title") } }
                    p { class: "page-desc", { t!("sp-desc") } }
                }
                div { class: "page-index", "T·85" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("sp-s1-title") } }
                p { class: "p-lead", { t!("sp-s1-p1") } }
                p { class: "p-muted", { t!("sp-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("sp-s2-title") } }
                p { class: "p-lead", { t!("sp-s2-p1") } }
                p { class: "p-muted", { t!("sp-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("sp-s3-title") } }
                p { class: "p-lead", { t!("sp-s3-p1") } }
                p { class: "p-muted", { t!("sp-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("sp-s4-title") } }
                p { class: "p-lead", { t!("sp-s4-p1") } }
                p { class: "p-muted", { t!("sp-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("sp-s5-title") } }
                p { class: "p-lead", { t!("sp-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(SP_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(SP_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(SP_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("sp-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("sp-s6-title") } }
                p { class: "p-lead", { t!("sp-s6-p1") } }
            }
        }
    }
}
