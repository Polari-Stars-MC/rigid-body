use dioxus::prelude::*;
use dioxus_i18n::t;

const MOD_MAIN_C: &str = r##"/* ⟦塞曼、弗兰克-赫兹、密立根油滴、光电效应。|Zeeman, Franck-Hertz, Millikan and photoelectric effect.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define C0 299792458.0
#define E 1.602176634e-19
#define ME 9.1093837015e-31
#define KB 1.380649e-23
#define MU_B 9.2740100783e-24
#define G 9.81
#define PI 3.141592653589793

int main(void) {
    double b = 1.0;
    double dnu = MU_B * b / H;
    double lambda = 589.3e-9;
    printf("zeeman B=1.0 T dnu=%.6e Hz dlambda=%.6e m\n", dnu, lambda * lambda * dnu / C0);

    double excitation = 4.9;
    printf("franck-hertz E1=4.9 eV f=%.6e Hz lambda=%.3f nm dips=4.9/9.8/14.7 V\n",
           excitation * E / H, H * C0 / (excitation * E) * 1.0e9);

    double radius = 0.5e-6, density = 900.0, plate = 5.0e-3;
    double mass = 4.0 / 3.0 * PI * radius * radius * radius * density;
    for (int n = 1; n <= 5; n++) {
        double voltage = mass * G * plate / (n * E);
        printf("millikan n=%d U=%.3f V q/e=%.6f\n", n, voltage,
               mass * G * plate / voltage / E);
    }

    double work = 2.14 * E;
    double wavelengths[4] = { 400.0e-9, 450.0e-9, 500.0e-9, 550.0e-9 };
    double frequencies[4], stops[4];
    for (int i = 0; i < 4; i++) {
        double f = C0 / wavelengths[i];
        double kinetic = H * f - work;
        if (kinetic < 0.0) kinetic = 0.0;
        frequencies[i] = f;
        stops[i] = kinetic / E;
        printf("photoelectric lambda=%.0f nm f=%.6e Hz Kmax=%.4f eV\n",
               wavelengths[i] * 1.0e9, f, kinetic / E);
    }
    double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    for (int i = 0; i < 4; i++) {
        sx += frequencies[i]; sy += stops[i];
        sxx += frequencies[i] * frequencies[i];
        sxy += frequencies[i] * stops[i];
    }
    double slope = (4.0 * sxy - sx * sy) / (4.0 * sxx - sx * sx);
    double intercept = (sy - slope * sx) / 4.0;
    printf("photoelectric fit h/e=%.6e recovered h=%.6e intercept=%.4f\n",
           slope, slope * E, intercept);
    return 0;
}"##;

const MOD_MAIN_JNI: &str = r##"public final class ModernPhysics {
    static final double H = 6.62607015e-34;
    static final double C0 = 299792458.0;
    static final double E = 1.602176634e-19;
    static final double MU_B = 9.2740100783e-24;
    static final double G = 9.81;

    public static void main(String[] args) {
        double dnu = MU_B * 1.0 / H;
        double lambda = 589.3e-9;
        System.out.printf("zeeman B=1.0 T dnu=%.6e Hz dlambda=%.6e m%n",
                dnu, lambda * lambda * dnu / C0);

        double excitation = 4.9;
        System.out.printf("franck-hertz E1=4.9 eV f=%.6e Hz lambda=%.3f nm dips=4.9/9.8/14.7 V%n",
                excitation * E / H, H * C0 / (excitation * E) * 1.0e9);

        double radius = 0.5e-6, density = 900.0, plate = 5.0e-3;
        double mass = 4.0 / 3.0 * Math.PI * radius * radius * radius * density;
        for (int n = 1; n <= 5; n++) {
            double voltage = mass * G * plate / (n * E);
            System.out.printf("millikan n=%d U=%.3f V q/e=%.6f%n", n, voltage,
                    mass * G * plate / voltage / E);
        }

        double work = 2.14 * E;
        double[] wavelengths = { 400.0e-9, 450.0e-9, 500.0e-9, 550.0e-9 };
        double[] frequencies = new double[4];
        double[] stops = new double[4];
        for (int i = 0; i < 4; i++) {
            double f = C0 / wavelengths[i];
            double kinetic = Math.max(0.0, H * f - work);
            frequencies[i] = f;
            stops[i] = kinetic / E;
            System.out.printf("photoelectric lambda=%.0f nm f=%.6e Hz Kmax=%.4f eV%n",
                    wavelengths[i] * 1.0e9, f, kinetic / E);
        }
        double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
        for (int i = 0; i < 4; i++) {
            sx += frequencies[i]; sy += stops[i];
            sxx += frequencies[i] * frequencies[i];
            sxy += frequencies[i] * stops[i];
        }
        double slope = (4.0 * sxy - sx * sy) / (4.0 * sxx - sx * sx);
        double intercept = (sy - slope * sx) / 4.0;
        System.out.printf("photoelectric fit h/e=%.6e recovered h=%.6e intercept=%.4f%n",
                slope, slope * E, intercept);
    }
}"##;

const MOD_MAIN_RUST: &str = r##"// ⟦塞曼、弗兰克-赫兹、密立根油滴、光电效应。|Zeeman, Franck-Hertz, Millikan and photoelectric effect.⟧
use mps_formula::constants::{C, H_PLANCK};
use mps_formula::quantum::photoelectric_max_kinetic;

const E: f64 = 1.602_176_634e-19;
const G: f64 = 9.81;

fn main() {
    let mu_b = mps_formula::disciplines::quantum_mechanics::bohr_magneton();
    let b = 1.0_f64;
    let dnu = mu_b * b / H_PLANCK;
    let lambda = 589.3e-9_f64;
    println!(
        "zeeman B=1.0 T dnu={dnu:.6e} Hz dlambda={:.6e} m",
        lambda * lambda * dnu / C
    );

    let excitation = 4.9_f64;
    println!(
        "franck-hertz E1=4.9 eV f={:.6e} Hz lambda={:.3} nm dips=4.9/9.8/14.7 V",
        excitation * E / H_PLANCK,
        H_PLANCK * C / (excitation * E) * 1.0e9
    );

    let radius = 0.5e-6_f64;
    let density = 900.0_f64;
    let plate = 5.0e-3_f64;
    let mass = 4.0 / 3.0 * std::f64::consts::PI * radius * radius * radius * density;
    for n in 1..=5 {
        let voltage = mass * G * plate / (n as f64 * E);
        println!(
            "millikan n={n} U={voltage:.3} V q/e={:.6}",
            mass * G * plate / voltage / E
        );
    }

    let work = 2.14_f64 * E;
    let wavelengths = [400.0e-9_f64, 450.0e-9, 500.0e-9, 550.0e-9];
    let mut frequencies = Vec::new();
    let mut stops = Vec::new();
    for lambda in wavelengths {
        let frequency = C / lambda;
        let kinetic = photoelectric_max_kinetic(frequency, work).expect("finite");
        frequencies.push(frequency);
        stops.push(kinetic / E);
        println!(
            "photoelectric lambda={:.0} nm f={frequency:.6e} Hz Kmax={:.4} eV",
            lambda * 1.0e9,
            kinetic / E
        );
    }
    let n = frequencies.len() as f64;
    let sx: f64 = frequencies.iter().sum();
    let sy: f64 = stops.iter().sum();
    let sxx: f64 = frequencies.iter().map(|f| f * f).sum();
    let sxy: f64 = frequencies
        .iter()
        .zip(stops.iter())
        .map(|(f, v)| f * v)
        .sum();
    let slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    let intercept = (sy - slope * sx) / n;
    println!(
        "photoelectric fit h/e={slope:.6e} recovered h={:.6e} intercept={intercept:.4}",
        slope * E
    );
}"##;

/// Modern physics and quantum phenomena chapter.
pub fn ModernPhysicsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-modern-physics", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("mod-tag") } }
                    h1 { class: "page-title", { t!("mod-title") } }
                    p { class: "page-desc", { t!("mod-desc") } }
                }
                div { class: "page-index", "T·73" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mod-s1-title") } }
                p { class: "p-lead", { t!("mod-s1-p1") } }
                p { class: "p-muted", { t!("mod-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mod-s2-title") } }
                p { class: "p-lead", { t!("mod-s2-p1") } }
                p { class: "p-muted", { t!("mod-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mod-s3-title") } }
                p { class: "p-lead", { t!("mod-s3-p1") } }
                p { class: "p-muted", { t!("mod-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mod-s4-title") } }
                p { class: "p-lead", { t!("mod-s4-p1") } }
                p { class: "p-muted", { t!("mod-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mod-s5-title") } }
                p { class: "p-lead", { t!("mod-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(MOD_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(MOD_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(MOD_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("mod-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mod-s6-title") } }
                p { class: "p-lead", { t!("mod-s6-p1") } }
            }
        }
    }
}
