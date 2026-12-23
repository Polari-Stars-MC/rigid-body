use dioxus::prelude::*;
use dioxus_i18n::t;

const FF_MAIN_C: &str = r##"/* ⟦暗物质探测、中微子振荡、原子干涉仪。|Dark-matter detection, neutrino oscillation and atom interferometry.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define HBAR 1.054571817e-34
#define C0 299792458.0
#define U 1.66053906660e-27

int main(void) {
    double wimp = 100.0, xenon = 131.0 * 0.9315;
    double beta = 220.0e3 / C0;
    double recoil = 2.0 * wimp * wimp * xenon / ((wimp + xenon) * (wimp + xenon))
                  * beta * beta;
    printf("dark-matter mchi=100 GeV Xe max recoil=%.2f keV\n", recoil * 1.0e6);

    double dm2 = 2.5e-3, baseline = 1300.0, energy = 3.0;
    double phase = 1.267 * dm2 * baseline / energy;
    double probability = 0.085 * sin(phase) * sin(phase);
    printf("neutrino L=1300 km E=3 GeV phase=%.4f P(mu->e)=%.4f\n", phase, probability);

    double mass = 87.0 * U;
    double wavelength = 780.0e-9;
    double k = 2.0 * 3.141592653589793 / wavelength;
    double recoil_atom = HBAR * k / mass;
    printf("atom-interferometer Rb87 recoil=%.3f mm/s free_fall=%.3f m phase_kgT2=%.3e rad\n",
           recoil_atom * 1000.0, 0.5 * 9.81, k * 9.81);
    return 0;
}"##;

const FF_MAIN_JNI: &str = r##"public final class FrontierFacilities {
    static final double H = 6.62607015e-34;
    static final double HBAR = 1.054571817e-34;
    static final double C0 = 299792458.0;

    public static void main(String[] args) {
        double wimp = 100.0, xenon = 131.0 * 0.9315;
        double beta = 220.0e3 / C0;
        double recoil = 2.0 * wimp * wimp * xenon / Math.pow(wimp + xenon, 2.0)
                * beta * beta;
        System.out.printf("dark-matter mchi=100 GeV Xe max recoil=%.2f keV%n", recoil * 1.0e6);

        double dm2 = 2.5e-3, baseline = 1300.0, energy = 3.0;
        double phase = 1.267 * dm2 * baseline / energy;
        System.out.printf("neutrino L=1300 km E=3 GeV phase=%.4f P(mu->e)=%.4f%n",
                phase, 0.085 * Math.pow(Math.sin(phase), 2.0));

        double mass = 87.0 * 1.66053906660e-27;
        double wavelength = 780.0e-9;
        double k = 2.0 * Math.PI / wavelength;
        System.out.printf("atom-interferometer Rb87 recoil=%.3f mm/s free_fall=%.3f m phase_kgT2=%.3e rad%n",
                HBAR * k / mass * 1000.0, 0.5 * 9.81, k * 9.81);
    }
}"##;

const FF_MAIN_RUST: &str = r##"// ⟦暗物质探测、中微子振荡、原子干涉仪。|Dark-matter detection, neutrino oscillation and atom interferometry.⟧
use mps_formula::constants::{C, H_BAR};

const U: f64 = 1.660_539_066_60e-27;
const G: f64 = 9.81;

fn main() {
    let wimp = 100.0_f64;
    let xenon = 131.0 * 0.9315;
    let beta = 220.0e3 / C;
    let recoil = 2.0 * wimp * wimp * xenon / (wimp + xenon).powi(2) * beta * beta;
    println!(
        "dark-matter mchi=100 GeV Xe max recoil={:.2} keV",
        recoil * 1.0e6
    );

    let dm2 = 2.5e-3_f64;
    let baseline = 1300.0_f64;
    let energy = 3.0_f64;
    let phase = 1.267 * dm2 * baseline / energy;
    println!(
        "neutrino L=1300 km E=3 GeV phase={phase:.4} P(mu->e)={:.4}",
        0.085 * phase.sin().powi(2)
    );

    let mass = 87.0 * U;
    let wavelength = 780.0e-9_f64;
    let k = 2.0 * std::f64::consts::PI / wavelength;
    println!(
        "atom-interferometer Rb87 recoil={:.3} mm/s free_fall={:.3} m phase_kgT2={:.3e} rad",
        H_BAR * k / mass * 1000.0,
        0.5 * G,
        k * G
    );
}"##;

/// Research-frontier facilities chapter.
pub fn FrontierFacilitiesTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-frontier-facilities", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("ff-tag") } }
                    h1 { class: "page-title", { t!("ff-title") } }
                    p { class: "page-desc", { t!("ff-desc") } }
                }
                div { class: "page-index", "T·81" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ff-s1-title") } }
                p { class: "p-lead", { t!("ff-s1-p1") } }
                p { class: "p-muted", { t!("ff-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ff-s2-title") } }
                p { class: "p-lead", { t!("ff-s2-p1") } }
                p { class: "p-muted", { t!("ff-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ff-s3-title") } }
                p { class: "p-lead", { t!("ff-s3-p1") } }
                p { class: "p-muted", { t!("ff-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ff-s4-title") } }
                p { class: "p-lead", { t!("ff-s4-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FF_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FF_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FF_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("ff-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ff-s5-title") } }
                p { class: "p-lead", { t!("ff-s5-p1") } }
            }
        }
    }
}
