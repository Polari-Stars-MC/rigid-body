use dioxus::prelude::*;
use dioxus_i18n::t;

const NP_MAIN_C: &str = r##"/* ⟦穆斯堡尔、康普顿、μ子寿命、切伦科夫。|Mössbauer, Compton, muon lifetime and Cherenkov.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define HBAR 1.054571817e-34
#define C0 299792458.0
#define E 1.602176634e-19
#define ME 9.1093837015e-31
#define U 1.66053906660e-27

int main(void) {
    double energy = 14.4e3 * E;
    double mass = 57.0 * U;
    double recoil = energy * energy / (2.0 * mass * C0 * C0);
    double width = HBAR / 141.0e-9;
    printf("mossbauer recoil=%.4f meV width=%.4f neV velocity=%.4f mm/s\n",
           recoil / E * 1000.0, width / E * 1.0e9, width * C0 / energy * 1000.0);

    double lambda = 0.1e-9;
    double dlambda = H / (ME * C0) * (1.0 - cos(3.141592653589793 / 2.0));
    double scattered = lambda + dlambda;
    double kinetic = H * C0 / lambda - H * C0 / scattered;
    printf("compton dlambda=%.4f pm lambda'=%.4f pm K=%.4f keV\n",
           dlambda * 1.0e12, scattered * 1.0e12, kinetic / E / 1000.0);

    double tau = 2.1969811e-6;
    double beta = 0.999;
    double gamma = 1.0 / sqrt(1.0 - beta * beta);
    double lab = gamma * tau;
    double flight = beta * C0 * lab;
    double survival = exp(-10000.0 / flight);
    printf("muon gamma=%.4f tau_lab=%.3f us flight=%.3f km survival=%.4f no_dilation=%.3e\n",
           gamma, lab * 1.0e6, flight / 1000.0, survival, exp(-10000.0 / (beta * C0 * tau)));

    double n = 1.33;
    double beta_th = 1.0 / n;
    double gamma_th = 1.0 / sqrt(1.0 - beta_th * beta_th);
    printf("cherenkov beta_th=%.5f e_th=%.3f MeV mu_th=%.2f MeV theta=%.2f deg\n",
           beta_th, (gamma_th - 1.0) * 0.511, (gamma_th - 1.0) * 105.658,
           acos(1.0 / (0.99 * n)) * 180.0 / 3.141592653589793);
    return 0;
}"##;

const NP_MAIN_JNI: &str = r##"public final class NuclearParticle {
    static final double H = 6.62607015e-34;
    static final double HBAR = 1.054571817e-34;
    static final double C0 = 299792458.0;
    static final double E = 1.602176634e-19;
    static final double ME = 9.1093837015e-31;

    public static void main(String[] args) {
        double energy = 14.4e3 * E;
        double mass = 57.0 * 1.66053906660e-27;
        double recoil = energy * energy / (2.0 * mass * C0 * C0);
        double width = HBAR / 141.0e-9;
        System.out.printf("mossbauer recoil=%.4f meV width=%.4f neV velocity=%.4f mm/s%n",
                recoil / E * 1000.0, width / E * 1.0e9, width * C0 / energy * 1000.0);

        double lambda = 0.1e-9;
        double dlambda = H / (ME * C0);
        double scattered = lambda + dlambda;
        double kinetic = H * C0 / lambda - H * C0 / scattered;
        System.out.printf("compton dlambda=%.4f pm lambda'=%.4f pm K=%.4f keV%n",
                dlambda * 1.0e12, scattered * 1.0e12, kinetic / E / 1000.0);

        double tau = 2.1969811e-6, beta = 0.999;
        double gamma = 1.0 / Math.sqrt(1.0 - beta * beta);
        double lab = gamma * tau;
        double flight = beta * C0 * lab;
        System.out.printf("muon gamma=%.4f tau_lab=%.3f us flight=%.3f km survival=%.4f no_dilation=%.3e%n",
                gamma, lab * 1.0e6, flight / 1000.0, Math.exp(-10000.0 / flight),
                Math.exp(-10000.0 / (beta * C0 * tau)));

        double n = 1.33, betaTh = 1.0 / n;
        double gammaTh = 1.0 / Math.sqrt(1.0 - betaTh * betaTh);
        System.out.printf("cherenkov beta_th=%.5f e_th=%.3f MeV mu_th=%.2f MeV theta=%.2f deg%n",
                betaTh, (gammaTh - 1.0) * 0.511, (gammaTh - 1.0) * 105.658,
                Math.toDegrees(Math.acos(1.0 / (0.99 * n))));
    }
}"##;

const NP_MAIN_RUST: &str = r##"// ⟦穆斯堡尔、康普顿、μ子寿命、切伦科夫。|Mössbauer, Compton, muon lifetime and Cherenkov.⟧
use mps_formula::constants::{C, H_BAR, H_PLANCK, M_ELECTRON};

const E: f64 = 1.602_176_634e-19;
const U: f64 = 1.660_539_066_60e-27;

fn main() {
    let energy = 14.4e3 * E;
    let mass = 57.0 * U;
    let recoil = energy * energy / (2.0 * mass * C * C);
    let width = H_BAR / 141.0e-9;
    println!(
        "mossbauer recoil={:.4} meV width={:.4} neV velocity={:.4} mm/s",
        recoil / E * 1000.0,
        width / E * 1.0e9,
        width * C / energy * 1000.0
    );

    let lambda = 0.1e-9_f64;
    let dlambda = H_PLANCK / (M_ELECTRON * C);
    let scattered = lambda + dlambda;
    let kinetic = H_PLANCK * C / lambda - H_PLANCK * C / scattered;
    println!(
        "compton dlambda={:.4} pm lambda'={:.4} pm K={:.4} keV",
        dlambda * 1.0e12,
        scattered * 1.0e12,
        kinetic / E / 1000.0
    );

    let tau = 2.196_981_1e-6_f64;
    let beta = 0.999_f64;
    let gamma = 1.0 / (1.0 - beta * beta).sqrt();
    let lab = gamma * tau;
    let flight = beta * C * lab;
    println!(
        "muon gamma={gamma:.4} tau_lab={:.3} us flight={:.3} km survival={:.4} no_dilation={:.3e}",
        lab * 1.0e6,
        flight / 1000.0,
        (-10_000.0 / flight).exp(),
        (-10_000.0 / (beta * C * tau)).exp()
    );

    let n = 1.33_f64;
    let beta_th = 1.0 / n;
    let gamma_th = 1.0 / (1.0 - beta_th * beta_th).sqrt();
    println!(
        "cherenkov beta_th={beta_th:.5} e_th={:.3} MeV mu_th={:.2} MeV theta={:.2} deg",
        (gamma_th - 1.0) * 0.511,
        (gamma_th - 1.0) * 105.658,
        (1.0 / (0.99 * n)).acos().to_degrees()
    );
}"##;

/// Nuclear and particle physics chapter.
pub fn NuclearParticleTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-nuclear-particle", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("np-tag") } }
                    h1 { class: "page-title", { t!("np-title") } }
                    p { class: "page-desc", { t!("np-desc") } }
                }
                div { class: "page-index", "T·76" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("np-s1-title") } }
                p { class: "p-lead", { t!("np-s1-p1") } }
                p { class: "p-muted", { t!("np-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("np-s2-title") } }
                p { class: "p-lead", { t!("np-s2-p1") } }
                p { class: "p-muted", { t!("np-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("np-s3-title") } }
                p { class: "p-lead", { t!("np-s3-p1") } }
                p { class: "p-muted", { t!("np-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("np-s4-title") } }
                p { class: "p-lead", { t!("np-s4-p1") } }
                p { class: "p-muted", { t!("np-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("np-s5-title") } }
                p { class: "p-lead", { t!("np-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(NP_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(NP_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(NP_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("np-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("np-s6-title") } }
                p { class: "p-lead", { t!("np-s6-p1") } }
            }
        }
    }
}
