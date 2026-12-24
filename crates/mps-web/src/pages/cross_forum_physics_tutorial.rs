use dioxus::prelude::*;
use dioxus_i18n::t;

const CP_MAIN_C: &str = r##"/* ⟦LED普朗克常量、微波光速、共振管声速、杨氏模量、月球激光测距。|LED Planck constant, microwave speed of light, resonance-tube sound speed, Young's modulus and lunar laser ranging.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define C0 299792458.0
#define E 1.602176634e-19

int main(void) {
    double wavelengths[3] = { 470.0e-9, 530.0e-9, 630.0e-9 };
    double inv[3], v0[3];
    double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    for (int i = 0; i < 3; i++) {
        inv[i] = 1.0 / wavelengths[i];
        v0[i] = H * C0 / (E * wavelengths[i]);
        sx += inv[i]; sy += v0[i];
        sxx += inv[i] * inv[i]; sxy += inv[i] * v0[i];
        printf("led lambda=%.0f nm V0=%.4f V\n", wavelengths[i] * 1.0e9, v0[i]);
    }
    double slope = (3.0 * sxy - sx * sy) / (3.0 * sxx - sx * sx);
    printf("led fit h=%.6e\n", slope * E / C0);

    double freq = 2.45e9, lambda = C0 / freq;
    printf("microwave lambda=%.3f cm hot-spot=%.3f cm\n", lambda * 100.0, lambda * 50.0);

    double sound = 343.0, f = 440.0, sl = sound / f;
    printf("resonance lambda=%.4f m L1=%.4f L2=%.4f dL=%.4f\n",
           sl, sl / 4.0, 3.0 * sl / 4.0, sl / 2.0);

    printf("young dL=%.4f mm\n", 9.81 / (1.0e-6 * 200.0e9) * 1000.0);

    double distance = 384400.0e3;
    printf("lunar round-trip=%.3f s 1ns=%.3f m\n",
           2.0 * distance / C0, C0 * 1.0e-9 / 2.0);
    return 0;
}"##;

const CP_MAIN_JNI: &str = r##"public final class CrossForumTwo {
    static final double H = 6.62607015e-34;
    static final double C0 = 299792458.0;
    static final double E = 1.602176634e-19;

    public static void main(String[] args) {
        double[] wavelengths = { 470.0e-9, 530.0e-9, 630.0e-9 };
        double[] inv = new double[3], v0 = new double[3];
        double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
        for (int i = 0; i < 3; i++) {
            inv[i] = 1.0 / wavelengths[i];
            v0[i] = H * C0 / (E * wavelengths[i]);
            sx += inv[i]; sy += v0[i];
            sxx += inv[i] * inv[i]; sxy += inv[i] * v0[i];
            System.out.printf("led lambda=%.0f nm V0=%.4f V%n",
                    wavelengths[i] * 1.0e9, v0[i]);
        }
        double slope = (3.0 * sxy - sx * sy) / (3.0 * sxx - sx * sx);
        System.out.printf("led fit h=%.6e%n", slope * E / C0);

        double freq = 2.45e9, lambda = C0 / freq;
        System.out.printf("microwave lambda=%.3f cm hot-spot=%.3f cm%n",
                lambda * 100.0, lambda * 50.0);
        double sound = 343.0, f = 440.0, sl = sound / f;
        System.out.printf("resonance lambda=%.4f m L1=%.4f L2=%.4f dL=%.4f%n",
                sl, sl / 4.0, 3.0 * sl / 4.0, sl / 2.0);
        System.out.printf("young dL=%.4f mm%n", 9.81 / (1.0e-6 * 200.0e9) * 1000.0);
        double distance = 384400.0e3;
        System.out.printf("lunar round-trip=%.3f s 1ns=%.3f m%n",
                2.0 * distance / C0, C0 * 1.0e-9 / 2.0);
    }
}"##;

const CP_MAIN_RUST: &str = r##"// ⟦LED普朗克常量、微波光速、共振管声速、杨氏模量、月球激光测距。|LED Planck constant, microwave speed of light, resonance-tube sound speed, Young's modulus and lunar laser ranging.⟧
use mps_formula::constants::{C, H_PLANCK};

const E: f64 = 1.602_176_634e-19;

fn main() {
    let wavelengths = [470.0e-9_f64, 530.0e-9, 630.0e-9];
    let mut sx = 0.0_f64;
    let mut sy = 0.0_f64;
    let mut sxx = 0.0_f64;
    let mut sxy = 0.0_f64;
    for wavelength in wavelengths {
        let x = 1.0 / wavelength;
        let y = H_PLANCK * C / (E * wavelength);
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
        println!("led lambda={:.0} nm V0={y:.4} V", wavelength * 1e9);
    }
    let slope = (3.0 * sxy - sx * sy) / (3.0 * sxx - sx * sx);
    println!("led fit h={:.6e}", slope * E / C);

    let frequency = 2.45e9_f64;
    let lambda = C / frequency;
    println!(
        "microwave lambda={:.3} cm hot-spot={:.3} cm",
        lambda * 100.0,
        lambda * 50.0
    );
    let sound = 343.0_f64;
    let resonance = 440.0_f64;
    let sl = sound / resonance;
    println!(
        "resonance lambda={sl:.4} m L1={:.4} L2={:.4} dL={:.4}",
        sl / 4.0,
        3.0 * sl / 4.0,
        sl / 2.0
    );
    println!(
        "young dL={:.4} mm",
        9.81 / (1.0e-6 * 200.0e9) * 1000.0
    );
    let distance = 384_400.0e3_f64;
    println!(
        "lunar round-trip={:.3} s 1ns={:.3} m",
        2.0 * distance / C,
        C * 1.0e-9 / 2.0
    );
}"##;

/// Cross-forum physics measurement chapter.
pub fn CrossForumPhysicsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-cross-forum-physics", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("cp-tag") } }
                    h1 { class: "page-title", { t!("cp-title") } }
                    p { class: "page-desc", { t!("cp-desc") } }
                }
                div { class: "page-index", "T·91" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cp-s1-title") } }
                p { class: "p-lead", { t!("cp-s1-p1") } }
                p { class: "p-muted", { t!("cp-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cp-s2-title") } }
                p { class: "p-lead", { t!("cp-s2-p1") } }
                p { class: "p-muted", { t!("cp-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cp-s3-title") } }
                p { class: "p-lead", { t!("cp-s3-p1") } }
                p { class: "p-muted", { t!("cp-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cp-s4-title") } }
                p { class: "p-lead", { t!("cp-s4-p1") } }
                p { class: "p-muted", { t!("cp-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cp-s5-title") } }
                p { class: "p-lead", { t!("cp-s5-p1") } }
                p { class: "p-muted", { t!("cp-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cp-s6-title") } }
                p { class: "p-lead", { t!("cp-s6-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(CP_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(CP_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(CP_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("cp-s6-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cp-s7-title") } }
                p { class: "p-lead", { t!("cp-s7-p1") } }
            }
        }
    }
}
