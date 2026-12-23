use dioxus::prelude::*;
use dioxus_i18n::t;

const QF_MAIN_C: &str = r##"/* ⟦反冲狭缝、物质波、正电子素衍射、类时Unruh效应。|Recoil slit, matter waves, positronium diffraction and timelike Unruh effect.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define HBAR 1.054571817e-34
#define C0 299792458.0
#define E 1.602176634e-19
#define ME 9.1093837015e-31
#define KB 1.380649e-23
#define U 1.66053906660e-27
#define PI 3.141592653589793

int main(void) {
    double mass_rb = 87.0 * U, lambda = 780.0e-9;
    double k = 2.0 * PI / lambda, p = HBAR * k;
    double er = p * p / (2.0 * mass_rb);
    printf("recoil Rb87 v=%.3f mm/s Er=%.3e J f_r=%.3f kHz T_r=%.3e K\n",
           p / mass_rb * 1000.0, er, er / H / 1000.0, er / KB);

    double electron = H / sqrt(2.0 * ME * 100.0 * E);
    double c60 = 720.0 * U, sodium = 2000.0 * 23.0 * U;
    printf("matter e=%.4f nm C60=%.4f pm Na2000=%.3f fm\n",
           electron * 1.0e9, H / (c60 * 200.0) * 1.0e12, H / (sodium * 100.0) * 1.0e15);

    double positronium = 2.0 * ME, ps_energy = 10.0 * E;
    printf("positronium 10 eV lambda=%.4f nm\n",
           H / sqrt(2.0 * positronium * ps_energy) * 1.0e9);

    double accelerations[2] = { 1.0e18, 1.0e20 };
    for (int i = 0; i < 2; i++)
        printf("unruh a=%.0e T=%.4e K\n", accelerations[i],
               HBAR * accelerations[i] / (2.0 * PI * C0 * KB));
    return 0;
}"##;

const QF_MAIN_JNI: &str = r##"public final class QuantumFoundations {
    static final double H = 6.62607015e-34;
    static final double HBAR = 1.054571817e-34;
    static final double C0 = 299792458.0;
    static final double E = 1.602176634e-19;
    static final double ME = 9.1093837015e-31;
    static final double KB = 1.380649e-23;
    static final double U = 1.66053906660e-27;

    public static void main(String[] args) {
        double mass = 87.0 * U, lambda = 780.0e-9;
        double k = 2.0 * Math.PI / lambda, p = HBAR * k;
        double er = p * p / (2.0 * mass);
        System.out.printf("recoil Rb87 v=%.3f mm/s Er=%.3e J f_r=%.3f kHz T_r=%.3e K%n",
                p / mass * 1000.0, er, er / H / 1000.0, er / KB);

        double electron = H / Math.sqrt(2.0 * ME * 100.0 * E);
        System.out.printf("matter e=%.4f nm C60=%.4f pm Na2000=%.3f fm%n",
                electron * 1.0e9, H / (720.0 * U * 200.0) * 1.0e12,
                H / (2000.0 * 23.0 * U * 100.0) * 1.0e15);

        double ps = 2.0 * ME;
        System.out.printf("positronium 10 eV lambda=%.4f nm%n",
                H / Math.sqrt(2.0 * ps * 10.0 * E) * 1.0e9);
        for (double acceleration : new double[] { 1.0e18, 1.0e20 })
            System.out.printf("unruh a=%.0e T=%.4e K%n", acceleration,
                    HBAR * acceleration / (2.0 * Math.PI * C0 * KB));
    }
}"##;

const QF_MAIN_RUST: &str = r##"// ⟦反冲狭缝、物质波、正电子素衍射、类时Unruh效应。|Recoil slit, matter waves, positronium diffraction and timelike Unruh effect.⟧
use mps_formula::constants::{C, H_BAR, H_PLANCK, K_B, M_ELECTRON};
use std::f64::consts::PI;

const E: f64 = 1.602_176_634e-19;
const U: f64 = 1.660_539_066_60e-27;

fn main() {
    let mass_rb = 87.0 * U;
    let lambda = 780.0e-9_f64;
    let k = 2.0 * PI / lambda;
    let momentum = H_BAR * k;
    let recoil = momentum * momentum / (2.0 * mass_rb);
    println!(
        "recoil Rb87 v={:.3} mm/s Er={:.3e} J f_r={:.3} kHz T_r={:.3e} K",
        momentum / mass_rb * 1000.0,
        recoil,
        recoil / H_PLANCK / 1000.0,
        recoil / K_B
    );

    let electron = H_PLANCK / (2.0 * M_ELECTRON * 100.0 * E).sqrt();
    let c60 = 720.0 * U;
    let sodium = 2000.0 * 23.0 * U;
    println!(
        "matter e={:.4} nm C60={:.4} pm Na2000={:.3} fm",
        electron * 1.0e9,
        H_PLANCK / (c60 * 200.0) * 1.0e12,
        H_PLANCK / (sodium * 100.0) * 1.0e15
    );

    let positronium = 2.0 * M_ELECTRON;
    println!(
        "positronium 10 eV lambda={:.4} nm",
        H_PLANCK / (2.0 * positronium * 10.0 * E).sqrt() * 1.0e9
    );
    for acceleration in [1.0e18_f64, 1.0e20] {
        println!(
            "unruh a={acceleration:.0e} T={:.4e} K",
            H_BAR * acceleration / (2.0 * PI * C * K_B)
        );
    }
}"##;

/// Quantum foundations chapter.
pub fn QuantumFoundationsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-quantum-foundations", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("qf-tag") } }
                    h1 { class: "page-title", { t!("qf-title") } }
                    p { class: "page-desc", { t!("qf-desc") } }
                }
                div { class: "page-index", "T·83" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qf-s1-title") } }
                p { class: "p-lead", { t!("qf-s1-p1") } }
                p { class: "p-muted", { t!("qf-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qf-s2-title") } }
                p { class: "p-lead", { t!("qf-s2-p1") } }
                p { class: "p-muted", { t!("qf-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qf-s3-title") } }
                p { class: "p-lead", { t!("qf-s3-p1") } }
                p { class: "p-muted", { t!("qf-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qf-s4-title") } }
                p { class: "p-lead", { t!("qf-s4-p1") } }
                p { class: "p-muted", { t!("qf-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qf-s5-title") } }
                p { class: "p-lead", { t!("qf-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(QF_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(QF_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(QF_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("qf-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qf-s6-title") } }
                p { class: "p-lead", { t!("qf-s6-p1") } }
            }
        }
    }
}
