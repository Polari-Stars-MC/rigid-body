use dioxus::prelude::*;
use dioxus_i18n::t;

const CM_MAIN_C: &str = r##"/* ⟦霍尔效应、高温超导、X射线衍射、扫描探针。|Hall effect, high-Tc superconductivity, XRD and scanning probes.⟧ */
#include <math.h>
#include <stdio.h>

#define E 1.602176634e-19
#define KB 1.380649e-23
#define ME 9.1093837015e-31
#define H_BAR 1.054571817e-34
#define PI 3.141592653589793
#define C0 299792458.0

int main(void) {
    double carrier = 1.0e22, current = 1.0e-3, b = 0.5, thickness = 0.1e-3;
    double vh = current * b / (carrier * E * thickness);
    printf("hall VH=%.6f V RH=%.4e m3/C sign=- for electrons\n", vh, 1.0 / (carrier * E));

    double tc = 92.0;
    printf("superconductor Tc=%.0f K BCS gap=%.3f meV\n", tc, 1.764 * KB * tc / E * 1000.0);
    double temperatures[4] = { 300.0, 100.0, 92.0, 80.0 };
    for (int i = 0; i < 4; i++) {
        double t = temperatures[i];
        double fraction = t >= 94.0 ? 1.0 : (t <= 88.0 ? 0.0 : (t - 88.0) / 6.0);
        printf("superconductor R/Rn at %.0f K = %.3f\n", t, fraction);
    }

    double wavelength = 1.5406e-10, a = 5.64e-10;
    int indices[4][3] = { { 1, 1, 1 }, { 2, 0, 0 }, { 2, 2, 0 }, { 3, 1, 1 } };
    for (int i = 0; i < 4; i++) {
        int h = indices[i][0], k = indices[i][1], l = indices[i][2];
        double d = a / sqrt((double)(h * h + k * k + l * l));
        double theta = asin(wavelength / (2.0 * d));
        printf("xrd (%d%d%d) d=%.4f A 2theta=%.3f deg\n", h, k, l, d * 1.0e10,
               2.0 * theta * 180.0 / PI);
    }

    double work = 4.5 * E;
    double kappa = sqrt(2.0 * ME * work) / H_BAR;
    double ratio = exp(-2.0 * kappa * 0.1e-9);
    printf("spm kappa=%.4e 1/m decay=%.4f nm ratio=%.4f AFM F=%.2e N\n",
           kappa, 1.0e9 / (2.0 * kappa), ratio, 0.1 * 0.1e-9);
    return 0;
}"##;

const CM_MAIN_JNI: &str = r##"public final class CondensedMatter {
    static final double E = 1.602176634e-19;
    static final double KB = 1.380649e-23;
    static final double ME = 9.1093837015e-31;
    static final double H_BAR = 1.054571817e-34;

    public static void main(String[] args) {
        double carrier = 1.0e22, current = 1.0e-3, b = 0.5, thickness = 0.1e-3;
        double vh = current * b / (carrier * E * thickness);
        System.out.printf("hall VH=%.6f V RH=%.4e m3/C sign=- for electrons%n",
                vh, 1.0 / (carrier * E));

        double tc = 92.0;
        System.out.printf("superconductor Tc=%.0f K BCS gap=%.3f meV%n",
                tc, 1.764 * KB * tc / E * 1000.0);
        double[] temperatures = { 300.0, 100.0, 92.0, 80.0 };
        for (double t : temperatures) {
            double fraction = t >= 94.0 ? 1.0 : (t <= 88.0 ? 0.0 : (t - 88.0) / 6.0);
            System.out.printf("superconductor R/Rn at %.0f K = %.3f%n", t, fraction);
        }

        double wavelength = 1.5406e-10, a = 5.64e-10;
        int[][] indices = { { 1, 1, 1 }, { 2, 0, 0 }, { 2, 2, 0 }, { 3, 1, 1 } };
        for (int[] hkl : indices) {
            int h = hkl[0], k = hkl[1], l = hkl[2];
            double d = a / Math.sqrt(h * h + k * k + l * l);
            double theta = Math.asin(wavelength / (2.0 * d));
            System.out.printf("xrd (%d%d%d) d=%.4f A 2theta=%.3f deg%n",
                    h, k, l, d * 1.0e10, 2.0 * Math.toDegrees(theta));
        }

        double work = 4.5 * E;
        double kappa = Math.sqrt(2.0 * ME * work) / H_BAR;
        System.out.printf("spm kappa=%.4e 1/m decay=%.4f nm ratio=%.4f AFM F=%.2e N%n",
                kappa, 1.0e9 / (2.0 * kappa), Math.exp(-2.0 * kappa * 0.1e-9), 0.1 * 0.1e-9);
    }
}"##;

const CM_MAIN_RUST: &str = r##"// ⟦霍尔效应、高温超导、X射线衍射、扫描探针。|Hall effect, high-Tc superconductivity, XRD and scanning probes.⟧
use mps_formula::constants::{H_BAR, M_ELECTRON};

const E: f64 = 1.602_176_634e-19;
const KB: f64 = 1.380_649e-23;

fn main() {
    let carrier = 1.0e22_f64;
    let current = 1.0e-3_f64;
    let b = 0.5_f64;
    let thickness = 0.1e-3_f64;
    let vh = current * b / (carrier * E * thickness);
    println!(
        "hall VH={vh:.6} V RH={:.4e} m3/C sign=- for electrons",
        1.0 / (carrier * E)
    );

    let tc = 92.0_f64;
    println!(
        "superconductor Tc={tc:.0} K BCS gap={:.3} meV",
        1.764 * KB * tc / E * 1000.0
    );
    for t in [300.0_f64, 100.0, 92.0, 80.0] {
        let fraction = if t >= 94.0 {
            1.0
        } else if t <= 88.0 {
            0.0
        } else {
            (t - 88.0) / 6.0
        };
        println!("superconductor R/Rn at {t:.0} K = {fraction:.3}");
    }

    let wavelength = 1.5406e-10_f64;
    let a = 5.64e-10_f64;
    for (h, k, l) in [(1, 1, 1), (2, 0, 0), (2, 2, 0), (3, 1, 1)] {
        let d = a / ((h * h + k * k + l * l) as f64).sqrt();
        let theta = (wavelength / (2.0 * d)).asin();
        println!(
            "xrd ({h}{k}{l}) d={:.4} A 2theta={:.3} deg",
            d * 1.0e10,
            2.0 * theta.to_degrees()
        );
    }

    let work = 4.5 * E;
    let kappa = (2.0 * M_ELECTRON * work).sqrt() / H_BAR;
    println!(
        "spm kappa={kappa:.4e} 1/m decay={:.4} nm ratio={:.4} AFM F={:.2e} N",
        1.0e9 / (2.0 * kappa),
        (-2.0 * kappa * 0.1e-9).exp(),
        0.1 * 0.1e-9
    );
}"##;

/// Condensed matter and materials chapter.
pub fn CondensedMatterTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-condensed-matter", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("cm-tag") } }
                    h1 { class: "page-title", { t!("cm-title") } }
                    p { class: "page-desc", { t!("cm-desc") } }
                }
                div { class: "page-index", "T·75" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cm-s1-title") } }
                p { class: "p-lead", { t!("cm-s1-p1") } }
                p { class: "p-muted", { t!("cm-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cm-s2-title") } }
                p { class: "p-lead", { t!("cm-s2-p1") } }
                p { class: "p-muted", { t!("cm-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cm-s3-title") } }
                p { class: "p-lead", { t!("cm-s3-p1") } }
                p { class: "p-muted", { t!("cm-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cm-s4-title") } }
                p { class: "p-lead", { t!("cm-s4-p1") } }
                p { class: "p-muted", { t!("cm-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cm-s5-title") } }
                p { class: "p-lead", { t!("cm-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(CM_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(CM_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(CM_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("cm-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cm-s6-title") } }
                p { class: "p-lead", { t!("cm-s6-p1") } }
            }
        }
    }
}
