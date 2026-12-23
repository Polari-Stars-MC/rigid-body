use dioxus::prelude::*;
use dioxus_i18n::t;

const MO_MAIN_C: &str = r##"/* ⟦非线性光学、涡旋光、光力学、太赫兹。|Nonlinear optics, vortex light, optical forces and terahertz.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define C0 299792458.0
#define E 1.602176634e-19
#define KB 1.380649e-23
#define PI 3.141592653589793

int main(void) {
    printf("shg 1064 nm -> 532 nm; sfg 1064+532 -> 354.7 nm\n");
    double power = 0.1, lambda = 532.0e-9;
    double omega = 2.0 * PI * C0 / lambda;
    printf("vortex l=1 P=0.1 W torque=%.3e N m photon_rate=%.3e s^-1\n",
           power / omega, power / (H * C0 / lambda));
    for (int i = 0; i < 2; i++) {
        double p = i == 0 ? 0.1 : 1.0;
        printf("radiation P=%.1f W absorb=%.3e N reflect=%.3e N\n",
               p, p / C0, 2.0 * p / C0);
    }
    double frequency = 1.0e12;
    printf("thz f=1 THz lambda=%.3f mm photon=%.3f meV T_equiv=%.2f K\n",
           C0 / frequency * 1000.0, H * frequency / E * 1000.0, H * frequency / KB);
    return 0;
}"##;

const MO_MAIN_JNI: &str = r##"public final class ModernOptics {
    static final double H = 6.62607015e-34;
    static final double C0 = 299792458.0;
    static final double E = 1.602176634e-19;
    static final double KB = 1.380649e-23;

    public static void main(String[] args) {
        System.out.println("shg 1064 nm -> 532 nm; sfg 1064+532 -> 354.7 nm");
        double power = 0.1, lambda = 532.0e-9;
        double omega = 2.0 * Math.PI * C0 / lambda;
        System.out.printf("vortex l=1 P=0.1 W torque=%.3e N m photon_rate=%.3e s^-1%n",
                power / omega, power / (H * C0 / lambda));
        for (double p : new double[] { 0.1, 1.0 })
            System.out.printf("radiation P=%.1f W absorb=%.3e N reflect=%.3e N%n",
                    p, p / C0, 2.0 * p / C0);
        double frequency = 1.0e12;
        System.out.printf("thz f=1 THz lambda=%.3f mm photon=%.3f meV T_equiv=%.2f K%n",
                C0 / frequency * 1.0e3, H * frequency / E * 1.0e3, H * frequency / KB);
    }
}"##;

const MO_MAIN_RUST: &str = r##"// ⟦非线性光学、涡旋光、光力学、太赫兹。|Nonlinear optics, vortex light, optical forces and terahertz.⟧
use mps_formula::constants::{C, H_PLANCK, K_B};

const E: f64 = 1.602_176_634e-19;

fn main() {
    println!("shg 1064 nm -> 532 nm; sfg 1064+532 -> 354.7 nm");
    let power = 0.1_f64;
    let lambda = 532.0e-9_f64;
    let omega = 2.0 * std::f64::consts::PI * C / lambda;
    println!(
        "vortex l=1 P=0.1 W torque={:.3e} N m photon_rate={:.3e} s^-1",
        power / omega,
        power / (H_PLANCK * C / lambda)
    );
    for p in [0.1_f64, 1.0] {
        println!(
            "radiation P={p:.1} W absorb={:.3e} N reflect={:.3e} N",
            p / C,
            2.0 * p / C
        );
    }
    let frequency = 1.0e12_f64;
    println!(
        "thz f=1 THz lambda={:.3} mm photon={:.3} meV T_equiv={:.2} K",
        C / frequency * 1000.0,
        H_PLANCK * frequency / E * 1000.0,
        H_PLANCK * frequency / K_B
    );
}"##;

/// Optical information and modern optics chapter.
pub fn ModernOpticsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-modern-optics", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("mo-tag") } }
                    h1 { class: "page-title", { t!("mo-title") } }
                    p { class: "page-desc", { t!("mo-desc") } }
                }
                div { class: "page-index", "T·80" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mo-s1-title") } }
                p { class: "p-lead", { t!("mo-s1-p1") } }
                p { class: "p-muted", { t!("mo-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mo-s2-title") } }
                p { class: "p-lead", { t!("mo-s2-p1") } }
                p { class: "p-muted", { t!("mo-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mo-s3-title") } }
                p { class: "p-lead", { t!("mo-s3-p1") } }
                p { class: "p-muted", { t!("mo-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mo-s4-title") } }
                p { class: "p-lead", { t!("mo-s4-p1") } }
                p { class: "p-muted", { t!("mo-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mo-s5-title") } }
                p { class: "p-lead", { t!("mo-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(MO_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(MO_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(MO_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("mo-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mo-s6-title") } }
                p { class: "p-lead", { t!("mo-s6-p1") } }
            }
        }
    }
}
