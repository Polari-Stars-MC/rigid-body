use dioxus::prelude::*;
use dioxus_i18n::t;

const EC_MAIN_C: &str = r##"/* ⟦超高压、低温强磁场、正电子湮没、CT与等离子体。|DAC pressure, low-T/high-field, positron annihilation, CT and plasma.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define HBAR 1.054571817e-34
#define C0 299792458.0
#define E 1.602176634e-19
#define ME 9.1093837015e-31
#define KB 1.380649e-23
#define EPS0 8.8541878128e-12
#define PI 3.141592653589793

int main(void) {
    double force = 10000.0, culet = 0.3e-3;
    double area = PI * culet * culet / 4.0;
    printf("dac pressure=%.2f GPa\n", force / area / 1.0e9);
    double lambda0 = 694.24, acal = 1904.0, bcal = 7.665;
    double pressures[3] = { 10.0, 50.0, 100.0 };
    for (int i = 0; i < 3; i++) {
        double lambda = lambda0 * pow(1.0 + pressures[i] * bcal / acal, 1.0 / bcal);
        printf("ruby P=%.0f GPa lambda=%.3f nm shift=%.3f nm\n",
               pressures[i], lambda, lambda - lambda0);
    }

    double cyclotron = HBAR * E * 10.0 / ME;
    double length = sqrt(HBAR / (E * 10.0));
    printf("low-temp kT=%.4f meV B=10 T cyclotron=%.3f meV f=%.2f GHz lB=%.3f nm\n",
           KB * 4.2 / E * 1000.0, cyclotron / E * 1000.0,
           cyclotron / H / 1.0e9, length * 1.0e9);

    double taub = 150.0e-12, taud = 350.0e-12, kappa = 1.0e9;
    double rate_b = 1.0 / taub, rate_d = 1.0 / taud;
    double tau1 = 1.0 / (rate_b + kappa);
    double intensity = kappa / (rate_b - rate_d + kappa);
    printf("positron tau1=%.1f ps I2=%.4f tau2=%.1f ps\n",
           tau1 * 1.0e12, intensity, taud * 1.0e12);

    printf("ct I/I0=%.4f HU=%.0f\n", exp(-0.04 * 5.0), 1000.0 * (0.04 - 0.02) / 0.02);
    double nei = 1.0e18, te = 10.0 * E;
    double debye = sqrt(EPS0 * te / (nei * E * E));
    double plasma = 1.0 / (2.0 * PI) * sqrt(nei * E * E / (EPS0 * ME));
    printf("plasma lambda_D=%.2f um f_p=%.3f GHz\n", debye * 1.0e6, plasma / 1.0e9);
    return 0;
}"##;

const EC_MAIN_JNI: &str = r##"public final class ExtremeConditions {
    static final double H = 6.62607015e-34;
    static final double HBAR = 1.054571817e-34;
    static final double E = 1.602176634e-19;
    static final double ME = 9.1093837015e-31;
    static final double KB = 1.380649e-23;
    static final double EPS0 = 8.8541878128e-12;

    public static void main(String[] args) {
        double area = Math.PI * 0.3e-3 * 0.3e-3 / 4.0;
        System.out.printf("dac pressure=%.2f GPa%n", 10000.0 / area / 1.0e9);
        double lambda0 = 694.24, acal = 1904.0, bcal = 7.665;
        double[] pressures = { 10.0, 50.0, 100.0 };
        for (double pressure : pressures) {
            double lambda = lambda0 * Math.pow(1.0 + pressure * bcal / acal, 1.0 / bcal);
            System.out.printf("ruby P=%.0f GPa lambda=%.3f nm shift=%.3f nm%n",
                    pressure, lambda, lambda - lambda0);
        }

        double cyclotron = HBAR * E * 10.0 / ME;
        System.out.printf("low-temp kT=%.4f meV B=10 T cyclotron=%.3f meV f=%.2f GHz lB=%.3f nm%n",
                KB * 4.2 / E * 1000.0, cyclotron / E * 1000.0,
                cyclotron / H / 1.0e9, Math.sqrt(HBAR / (E * 10.0)) * 1.0e9);

        double taub = 150.0e-12, taud = 350.0e-12, kappa = 1.0e9;
        double rateB = 1.0 / taub, rateD = 1.0 / taud;
        System.out.printf("positron tau1=%.1f ps I2=%.4f tau2=%.1f ps%n",
                (1.0 / (rateB + kappa)) * 1.0e12,
                kappa / (rateB - rateD + kappa), taud * 1.0e12);

        System.out.printf("ct I/I0=%.4f HU=%.0f%n",
                Math.exp(-0.04 * 5.0), 1000.0 * (0.04 - 0.02) / 0.02);
        double density = 1.0e18;
        double debye = Math.sqrt(EPS0 * 10.0 * E / (density * E * E));
        double plasma = 1.0 / (2.0 * Math.PI)
                * Math.sqrt(density * E * E / (EPS0 * ME));
        System.out.printf("plasma lambda_D=%.2f um f_p=%.3f GHz%n",
                debye * 1.0e6, plasma / 1.0e9);
    }
}"##;

const EC_MAIN_RUST: &str = r##"// ⟦超高压、低温强磁场、正电子湮没、CT与等离子体。|DAC pressure, low-T/high-field, positron annihilation, CT and plasma.⟧
use mps_formula::constants::{H_BAR, H_PLANCK, K_B, M_ELECTRON};
use std::f64::consts::PI;

const E: f64 = 1.602_176_634e-19;
const EPS_0: f64 = 8.854_187_812_8e-12;

fn main() {
    let force = 10_000.0_f64;
    let culet = 0.3e-3_f64;
    let area = PI * culet * culet / 4.0;
    println!("dac pressure={:.2} GPa", force / area / 1.0e9);
    let lambda0 = 694.24_f64;
    let (acal, bcal) = (1904.0_f64, 7.665_f64);
    for pressure in [10.0_f64, 50.0, 100.0] {
        let lambda = lambda0 * (1.0 + pressure * bcal / acal).powf(1.0 / bcal);
        println!(
            "ruby P={pressure:.0} GPa lambda={lambda:.3} nm shift={:.3} nm",
            lambda - lambda0
        );
    }

    let cyclotron = H_BAR * E * 10.0 / M_ELECTRON;
    let length = (H_BAR / (E * 10.0)).sqrt();
    println!(
        "low-temp kT={:.4} meV B=10 T cyclotron={:.3} meV f={:.2} GHz lB={:.3} nm",
        K_B * 4.2 / E * 1000.0,
        cyclotron / E * 1000.0,
        cyclotron / H_PLANCK / 1.0e9,
        length * 1.0e9
    );

    let tau_b = 150.0e-12_f64;
    let tau_d = 350.0e-12_f64;
    let kappa = 1.0e9_f64;
    let rate_b = 1.0 / tau_b;
    let rate_d = 1.0 / tau_d;
    println!(
        "positron tau1={:.1} ps I2={:.4} tau2={:.1} ps",
        (1.0 / (rate_b + kappa)) * 1.0e12,
        kappa / (rate_b - rate_d + kappa),
        tau_d * 1.0e12
    );

    println!(
        "ct I/I0={:.4} HU={:.0}",
        (-0.04 * 5.0_f64).exp(),
        1000.0 * (0.04 - 0.02) / 0.02
    );
    let density = 1.0e18_f64;
    let debye = (EPS_0 * 10.0 * E / (density * E * E)).sqrt();
    let plasma = 1.0 / (2.0 * PI) * (density * E * E / (EPS_0 * M_ELECTRON)).sqrt();
    println!(
        "plasma lambda_D={:.2} um f_p={:.3} GHz",
        debye * 1.0e6,
        plasma / 1.0e9
    );
}"##;

/// Extreme conditions and nuclear technology chapter.
pub fn ExtremeConditionsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-extreme-conditions", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("ec-tag") } }
                    h1 { class: "page-title", { t!("ec-title") } }
                    p { class: "page-desc", { t!("ec-desc") } }
                }
                div { class: "page-index", "T·78" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ec-s1-title") } }
                p { class: "p-lead", { t!("ec-s1-p1") } }
                p { class: "p-muted", { t!("ec-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ec-s2-title") } }
                p { class: "p-lead", { t!("ec-s2-p1") } }
                p { class: "p-muted", { t!("ec-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ec-s3-title") } }
                p { class: "p-lead", { t!("ec-s3-p1") } }
                p { class: "p-muted", { t!("ec-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ec-s4-title") } }
                p { class: "p-lead", { t!("ec-s4-p1") } }
                p { class: "p-muted", { t!("ec-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ec-s5-title") } }
                p { class: "p-lead", { t!("ec-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(EC_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(EC_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(EC_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("ec-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ec-s6-title") } }
                p { class: "p-lead", { t!("ec-s6-p1") } }
            }
        }
    }
}
