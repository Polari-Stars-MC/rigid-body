use dioxus::prelude::*;
use dioxus_i18n::t;

const MR_MAIN_C: &str = r##"/* ⟦核磁共振、电子自旋共振、光泵、拉曼光谱。|NMR, ESR, optical pumping and Raman spectroscopy.⟧ */
#include <math.h>
#include <stdio.h>

#define H 6.62607015e-34
#define C0 299792458.0
#define E 1.602176634e-19
#define KB 1.380649e-23
#define MU_B 9.2740100783e-24
#define GAMMA 42.577478518e6
#define PI 3.141592653589793

int main(void) {
    double fields[4] = { 1.5, 3.0, 7.0, 11.7 };
    for (int i = 0; i < 4; i++)
        printf("nmr B=%.1f T f=%.4f MHz\n", fields[i], GAMMA * fields[i] / 1.0e6);
    double b1 = 1.0e-3;
    printf("nmr pulse t90=%.3f us T2 line=%.3f Hz MRI=%.1f Hz\n",
           1.0e6 / (4.0 * GAMMA * b1), 1.0 / (PI * 0.1), GAMMA * 0.04 * 0.005);

    double g = 2.0023;
    double frequency = 9.5e9;
    printf("esr g=2.0023 f=9.50e9 Hz B=%.5f T\n", H * frequency / (g * MU_B));

    printf("optical pumping P=%.4f\n", 1.0e6 / (1.0e6 + 1.0e4));

    double laser = 532.0e-9;
    double nu0 = 1.0e7 / (laser * 1.0e9);
    double shifts[3] = { 520.0, 1580.0, 2700.0 };
    for (int i = 0; i < 3; i++) {
        double stokes = nu0 - shifts[i], anti = nu0 + shifts[i];
        double ratio = pow(anti / stokes, 4.0)
                     * exp(-H * C0 * shifts[i] * 100.0 / (KB * 300.0));
        printf("raman shift=%.0f cm-1 stokes=%.2f nm anti=%.2f nm ratio=%.3e\n",
               shifts[i], 1.0e7 / stokes, 1.0e7 / anti, ratio);
    }
    return 0;
}"##;

const MR_MAIN_JNI: &str = r##"public final class MagneticResonance {
    static final double H = 6.62607015e-34;
    static final double C0 = 299792458.0;
    static final double MU_B = 9.2740100783e-24;
    static final double GAMMA = 42.577478518e6;

    public static void main(String[] args) {
        double[] fields = { 1.5, 3.0, 7.0, 11.7 };
        for (double b : fields)
            System.out.printf("nmr B=%.1f T f=%.4f MHz%n", b, GAMMA * b / 1.0e6);
        double b1 = 1.0e-3;
        System.out.printf("nmr pulse t90=%.3f us T2 line=%.3f Hz MRI=%.1f Hz%n",
                1.0e6 / (4.0 * GAMMA * b1), 1.0 / (Math.PI * 0.1), GAMMA * 0.04 * 0.005);

        double g = 2.0023, frequency = 9.5e9;
        System.out.printf("esr g=2.0023 f=9.50e9 Hz B=%.5f T%n", H * frequency / (g * MU_B));

        System.out.printf("optical pumping P=%.4f%n", 1.0e6 / (1.0e6 + 1.0e4));

        double laser = 532.0e-9;
        double nu0 = 1.0e7 / (laser * 1.0e9);
        double[] shifts = { 520.0, 1580.0, 2700.0 };
        for (double shift : shifts) {
            double stokes = nu0 - shift, anti = nu0 + shift;
            double ratio = Math.pow(anti / stokes, 4.0)
                    * Math.exp(-H * C0 * shift * 100.0 / (1.380649e-23 * 300.0));
            System.out.printf("raman shift=%.0f cm-1 stokes=%.2f nm anti=%.2f nm ratio=%.3e%n",
                    shift, 1.0e7 / stokes, 1.0e7 / anti, ratio);
        }
    }
}"##;

const MR_MAIN_RUST: &str = r##"// ⟦核磁共振、电子自旋共振、光泵、拉曼光谱。|NMR, ESR, optical pumping and Raman spectroscopy.⟧
fn main() {
    let gamma = 42.577_478_518e6_f64;
    for b in [1.5_f64, 3.0, 7.0, 11.7] {
        println!("nmr B={b:.1} T f={:.4} MHz", gamma * b / 1.0e6);
    }
    let b1 = 1.0e-3_f64;
    println!(
        "nmr pulse t90={:.3} us T2 line={:.3} Hz MRI={:.1} Hz",
        1.0e6 / (4.0 * gamma * b1),
        1.0 / (std::f64::consts::PI * 0.1),
        gamma * 0.04 * 0.005
    );

    let g = 2.0023_f64;
    let frequency = 9.5e9_f64;
    let mu_b = mps_formula::disciplines::quantum_mechanics::bohr_magneton();
    println!(
        "esr g=2.0023 f=9.50e9 Hz B={:.5} T",
        mps_formula::constants::H_PLANCK * frequency / (g * mu_b)
    );

    println!("optical pumping P={:.4}", 1.0e6 / (1.0e6 + 1.0e4));

    let laser = 532.0e-9_f64;
    let nu0 = 1.0e7 / (laser * 1.0e9);
    for shift in [520.0_f64, 1580.0, 2700.0] {
        let stokes = nu0 - shift;
        let anti = nu0 + shift;
        let ratio = (anti / stokes).powi(4)
            * (-mps_formula::constants::H_PLANCK
                * mps_formula::constants::C
                * shift
                * 100.0
                / (mps_formula::constants::K_B * 300.0))
                .exp();
        println!(
            "raman shift={shift:.0} cm-1 stokes={:.2} nm anti={:.2} nm ratio={ratio:.3e}",
            1.0e7 / stokes,
            1.0e7 / anti
        );
    }
}"##;

/// Magnetic resonance and spectroscopy chapter.
pub fn MagneticResonanceTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-magnetic-resonance", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("mr-tag") } }
                    h1 { class: "page-title", { t!("mr-title") } }
                    p { class: "page-desc", { t!("mr-desc") } }
                }
                div { class: "page-index", "T·74" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mr-s1-title") } }
                p { class: "p-lead", { t!("mr-s1-p1") } }
                p { class: "p-muted", { t!("mr-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mr-s2-title") } }
                p { class: "p-lead", { t!("mr-s2-p1") } }
                p { class: "p-muted", { t!("mr-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mr-s3-title") } }
                p { class: "p-lead", { t!("mr-s3-p1") } }
                p { class: "p-muted", { t!("mr-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mr-s4-title") } }
                p { class: "p-lead", { t!("mr-s4-p1") } }
                p { class: "p-muted", { t!("mr-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mr-s5-title") } }
                p { class: "p-lead", { t!("mr-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(MR_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(MR_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(MR_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("mr-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("mr-s6-title") } }
                p { class: "p-lead", { t!("mr-s6-p1") } }
            }
        }
    }
}
