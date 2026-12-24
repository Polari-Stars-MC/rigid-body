use dioxus::prelude::*;
use dioxus_i18n::t;

const CU_MAIN_C: &str = r##"/* ⟦量子霍尔、约瑟夫森/SQUID、超声、二极管激光光谱。|Quantum Hall, Josephson/SQUID, ultrasonics and diode-laser spectroscopy.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define C0 299792458.0
#define E 1.602176634e-19
#define KB 1.380649e-23
#define U 1.66053906660e-27

int main(void) {
    printf("quantum Hall R_K=%.3f ohm\n", H / (E * E));
    double flux = H / (2.0 * E);
    printf("josephson Phi0=%.6e Wb V(1GHz)=%.4f uV\n", flux, flux * 1.0e9 * 1.0e6);

    double sound = 1480.0, path = 0.1;
    printf("ultrasonic pulse-echo=%.1f us 1MHz lambda=%.2f mm\n",
           2.0 * path / sound * 1.0e6, sound / 1.0e6 * 1.0e3);

    double lambda = 780.241e-9;
    double frequency = C0 / lambda;
    double mass = 87.0 * U;
    double doppler = frequency / C0 * sqrt(8.0 * KB * 300.0 * log(2.0) / mass);
    printf("rb D2 nu=%.4f THz Doppler=%.1f MHz\n", frequency / 1.0e12, doppler / 1.0e6);
    return 0;
}"##;

const CU_MAIN_JNI: &str = r##"public final class CondensedUltrasoundLaser {
    static final double H = 6.62607015e-34;
    static final double C0 = 299792458.0;
    static final double E = 1.602176634e-19;
    static final double KB = 1.380649e-23;
    static final double U = 1.66053906660e-27;

    public static void main(String[] args) {
        System.out.printf("quantum Hall R_K=%.3f ohm%n", H / (E * E));
        double flux = H / (2.0 * E);
        System.out.printf("josephson Phi0=%.6e Wb V(1GHz)=%.4f uV%n",
                flux, flux * 1.0e9 * 1.0e6);
        System.out.printf("ultrasonic pulse-echo=%.1f us 1MHz lambda=%.2f mm%n",
                2.0 * 0.1 / 1480.0 * 1.0e6, 1480.0 / 1.0e6 * 1.0e3);

        double lambda = 780.241e-9, frequency = C0 / lambda, mass = 87.0 * U;
        double doppler = frequency / C0
                * Math.sqrt(8.0 * KB * 300.0 * Math.log(2.0) / mass);
        System.out.printf("rb D2 nu=%.4f THz Doppler=%.1f MHz%n",
                frequency / 1.0e12, doppler / 1.0e6);
    }
}"##;

const CU_MAIN_RUST: &str = r##"// ⟦量子霍尔、约瑟夫森/SQUID、超声、二极管激光光谱。|Quantum Hall, Josephson/SQUID, ultrasonics and diode-laser spectroscopy.⟧
use mps_formula::constants::{C, H_PLANCK, K_B};

const E: f64 = 1.602_176_634e-19;
const U: f64 = 1.660_539_066_60e-27;

fn main() {
    println!(
        "quantum Hall R_K={:.3} ohm",
        H_PLANCK / (E * E)
    );
    let flux = H_PLANCK / (2.0 * E);
    println!(
        "josephson Phi0={flux:.6e} Wb V(1GHz)={:.4} uV",
        flux * 1.0e9 * 1.0e6
    );
    println!(
        "ultrasonic pulse-echo={:.1} us 1MHz lambda={:.2} mm",
        2.0 * 0.1 / 1480.0 * 1.0e6,
        1480.0 / 1.0e6 * 1.0e3
    );

    let lambda = 780.241e-9_f64;
    let frequency = C / lambda;
    let mass = 87.0 * U;
    let doppler = frequency / C * (8.0 * K_B * 300.0 * 2.0_f64.ln() / mass).sqrt();
    println!(
        "rb D2 nu={:.4} THz Doppler={:.1} MHz",
        frequency / 1.0e12,
        doppler / 1.0e6
    );
}"##;

/// Condensed-matter, ultrasonic and laser-spectroscopy chapter.
pub fn CondensedUltrasoundLaserTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-condensed-ultrasound-laser", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("cu-tag") } }
                    h1 { class: "page-title", { t!("cu-title") } }
                    p { class: "page-desc", { t!("cu-desc") } }
                }
                div { class: "page-index", "T·87" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cu-s1-title") } }
                p { class: "p-lead", { t!("cu-s1-p1") } }
                p { class: "p-muted", { t!("cu-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cu-s2-title") } }
                p { class: "p-lead", { t!("cu-s2-p1") } }
                p { class: "p-muted", { t!("cu-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cu-s3-title") } }
                p { class: "p-lead", { t!("cu-s3-p1") } }
                p { class: "p-muted", { t!("cu-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cu-s4-title") } }
                p { class: "p-lead", { t!("cu-s4-p1") } }
                p { class: "p-muted", { t!("cu-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cu-s5-title") } }
                p { class: "p-lead", { t!("cu-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(CU_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(CU_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(CU_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("cu-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cu-s6-title") } }
                p { class: "p-lead", { t!("cu-s6-p1") } }
            }
        }
    }
}
