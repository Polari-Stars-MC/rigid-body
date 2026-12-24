use dioxus::prelude::*;
use dioxus_i18n::t;

const NC_MAIN_C: &str = r##"/* ⟦约翰逊噪声、散粒噪声、锁相放大、自旋回波。|Johnson noise, shot noise, lock-in detection and spin echo.⟧ */
#include <math.h>
#include <stdio.h>

#define E 1.602176634e-19
#define KB 1.380649e-23
#define PI 3.141592653589793

int main(void) {
    double johnson = sqrt(4.0 * KB * 300.0 * 1.0e6 * 10.0e3);
    printf("johnson Vrms=%.3f uV\n", johnson * 1.0e6);
    double currents[2] = { 1.0e-9, 1.0e-6 };
    for (int i = 0; i < 2; i++)
        printf("shot I=%.0e A Irms=%.3f pA\n", currents[i],
               sqrt(2.0 * E * currents[i] * 10.0e3) * 1.0e12);

    double enbw = 1.0 / (4.0 * 1.0);
    printf("lock-in ENBW=%.3f Hz reduction=%.1f\n", enbw, sqrt(100.0e3 / enbw));

    double t2 = 1.0e-3, tau[2] = { 0.5e-3, 0.1e-3 };
    for (int i = 0; i < 2; i++)
        printf("spin-echo tau=%.1f ms echo=%.4f\n", tau[i] * 1.0e3, exp(-2.0 * tau[i] / t2));
    return 0;
}"##;

const NC_MAIN_JNI: &str = r##"public final class NoiseControl {
    static final double E = 1.602176634e-19;
    static final double KB = 1.380649e-23;

    public static void main(String[] args) {
        double johnson = Math.sqrt(4.0 * KB * 300.0 * 1.0e6 * 10.0e3);
        System.out.printf("johnson Vrms=%.3f uV%n", johnson * 1.0e6);
        for (double current : new double[] { 1.0e-9, 1.0e-6 })
            System.out.printf("shot I=%.0e A Irms=%.3f pA%n", current,
                    Math.sqrt(2.0 * E * current * 10.0e3) * 1.0e12);

        double enbw = 1.0 / (4.0 * 1.0);
        System.out.printf("lock-in ENBW=%.3f Hz reduction=%.1f%n",
                enbw, Math.sqrt(100.0e3 / enbw));
        double t2 = 1.0e-3;
        for (double tau : new double[] { 0.5e-3, 0.1e-3 })
            System.out.printf("spin-echo tau=%.1f ms echo=%.4f%n",
                    tau * 1.0e3, Math.exp(-2.0 * tau / t2));
    }
}"##;

const NC_MAIN_RUST: &str = r##"// ⟦约翰逊噪声、散粒噪声、锁相放大、自旋回波。|Johnson noise, shot noise, lock-in detection and spin echo.⟧
use mps_formula::constants::K_B;

const E: f64 = 1.602_176_634e-19;

fn main() {
    let johnson = (4.0 * K_B * 300.0 * 1.0e6 * 10.0e3).sqrt();
    println!("johnson Vrms={:.3} uV", johnson * 1.0e6);
    for current in [1.0e-9_f64, 1.0e-6] {
        println!(
            "shot I={current:.0e} A Irms={:.3} pA",
            (2.0 * E * current * 10.0e3).sqrt() * 1.0e12
        );
    }

    let enbw = 1.0_f64 / 4.0;
    println!(
        "lock-in ENBW={enbw:.3} Hz reduction={:.1}",
        (100.0e3 / enbw).sqrt()
    );
    let t2 = 1.0e-3_f64;
    for tau in [0.5e-3_f64, 0.1e-3] {
        println!(
            "spin-echo tau={:.1} ms echo={:.4}",
            tau * 1.0e3,
            (-2.0 * tau / t2).exp()
        );
    }
}"##;

/// Noise, lock-in and quantum-control chapter.
pub fn NoiseLockinQuantumControlTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-noise-lockin-quantum-control", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("nc-tag") } }
                    h1 { class: "page-title", { t!("nc-title") } }
                    p { class: "page-desc", { t!("nc-desc") } }
                }
                div { class: "page-index", "T·86" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("nc-s1-title") } }
                p { class: "p-lead", { t!("nc-s1-p1") } }
                p { class: "p-muted", { t!("nc-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("nc-s2-title") } }
                p { class: "p-lead", { t!("nc-s2-p1") } }
                p { class: "p-muted", { t!("nc-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("nc-s3-title") } }
                p { class: "p-lead", { t!("nc-s3-p1") } }
                p { class: "p-muted", { t!("nc-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("nc-s4-title") } }
                p { class: "p-lead", { t!("nc-s4-p1") } }
                p { class: "p-muted", { t!("nc-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("nc-s5-title") } }
                p { class: "p-lead", { t!("nc-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(NC_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(NC_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(NC_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("nc-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("nc-s6-title") } }
                p { class: "p-lead", { t!("nc-s6-p1") } }
            }
        }
    }
}
