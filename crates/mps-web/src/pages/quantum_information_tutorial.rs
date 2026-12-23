use dioxus::prelude::*;
use dioxus_i18n::t;

const QI_MAIN_C: &str = r##"/* ⟦纠缠光子、量子计算/密码、NV色心、Paul离子阱。|Entangled photons, quantum computing/QKD, NV centers and Paul traps.⟧ */
#include <math.h>
#include <stdio.h>

#define E 1.602176634e-19
#define U 1.66053906660e-27
#define PI 3.141592653589793

int main(void) {
    double visibilities[3] = { 1.0, 0.95, 0.9 };
    for (int i = 0; i < 3; i++)
        printf("chsh V=%.2f S=%.4f\n", visibilities[i], 2.0 * sqrt(2.0) * visibilities[i]);

    double q = 0.03;
    double h2 = -(q * log2(q) + (1.0 - q) * log2(1.0 - q));
    printf("bb84 Q=0.03 H2=%.4f key_rate=%.4f\n", h2, 1.0 - 2.0 * h2);

    double gamma = 28.025e6;
    double fields[3] = { 1.0e-6, 10.0e-6, 1.0e-3 };
    for (int i = 0; i < 3; i++)
        printf("nv B=%.2e T splitting=%.3f Hz\n", fields[i], 2.0 * gamma * fields[i]);

    double mass = 40.0 * U;
    double r0 = 0.5e-3, v0 = 100.0, omega = 2.0 * PI * 20.0e6;
    double qp = 2.0 * E * v0 / (mass * r0 * r0 * omega * omega);
    printf("paul 40Ca+ q=%.4f secular=%.3f MHz\n",
           qp, qp / sqrt(2.0) * omega / (2.0 * PI) / 1.0e6);
    return 0;
}"##;

const QI_MAIN_JNI: &str = r##"public final class QuantumInformation {
    static final double E = 1.602176634e-19;
    static final double U = 1.66053906660e-27;

    public static void main(String[] args) {
        double[] visibilities = { 1.0, 0.95, 0.9 };
        for (double v : visibilities)
            System.out.printf("chsh V=%.2f S=%.4f%n", v, 2.0 * Math.sqrt(2.0) * v);

        double q = 0.03;
        double h2 = -(q * Math.log(q) / Math.log(2.0)
                + (1.0 - q) * Math.log(1.0 - q) / Math.log(2.0));
        System.out.printf("bb84 Q=0.03 H2=%.4f key_rate=%.4f%n", h2, 1.0 - 2.0 * h2);

        double gamma = 28.025e6;
        double[] fields = { 1.0e-6, 10.0e-6, 1.0e-3 };
        for (double b : fields)
            System.out.printf("nv B=%.2e T splitting=%.3f Hz%n", b, 2.0 * gamma * b);

        double mass = 40.0 * U;
        double r0 = 0.5e-3, v0 = 100.0, omega = 2.0 * Math.PI * 20.0e6;
        double qp = 2.0 * E * v0 / (mass * r0 * r0 * omega * omega);
        System.out.printf("paul 40Ca+ q=%.4f secular=%.3f MHz%n",
                qp, qp / Math.sqrt(2.0) * omega / (2.0 * Math.PI) / 1.0e6);
    }
}"##;

const QI_MAIN_RUST: &str = r##"// ⟦纠缠光子、量子计算/密码、NV色心、Paul离子阱。|Entangled photons, quantum computing/QKD, NV centers and Paul traps.⟧
const E: f64 = 1.602_176_634e-19;
const U: f64 = 1.660_539_066_60e-27;

fn main() {
    for visibility in [1.0_f64, 0.95, 0.9] {
        println!(
            "chsh V={visibility:.2} S={:.4}",
            2.0 * 2.0_f64.sqrt() * visibility
        );
    }

    let q = 0.03_f64;
    let h2 = -(q * q.log2() + (1.0 - q) * (1.0 - q).log2());
    println!("bb84 Q=0.03 H2={h2:.4} key_rate={:.4}", 1.0 - 2.0 * h2);

    let gamma = 28.025e6_f64;
    for field in [1.0e-6_f64, 10.0e-6, 1.0e-3] {
        println!("nv B={field:.2e} T splitting={:.3} Hz", 2.0 * gamma * field);
    }

    let mass = 40.0 * U;
    let r0 = 0.5e-3_f64;
    let voltage = 100.0_f64;
    let omega = 2.0 * std::f64::consts::PI * 20.0e6_f64;
    let qp = 2.0 * E * voltage / (mass * r0 * r0 * omega * omega);
    println!(
        "paul 40Ca+ q={qp:.4} secular={:.3} MHz",
        qp / 2.0_f64.sqrt() * omega / (2.0 * std::f64::consts::PI) / 1.0e6
    );
}"##;

/// Quantum information and precision measurement chapter.
pub fn QuantumInformationTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-quantum-information", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("qi-tag") } }
                    h1 { class: "page-title", { t!("qi-title") } }
                    p { class: "page-desc", { t!("qi-desc") } }
                }
                div { class: "page-index", "T·79" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qi-s1-title") } }
                p { class: "p-lead", { t!("qi-s1-p1") } }
                p { class: "p-muted", { t!("qi-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qi-s2-title") } }
                p { class: "p-lead", { t!("qi-s2-p1") } }
                p { class: "p-muted", { t!("qi-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qi-s3-title") } }
                p { class: "p-lead", { t!("qi-s3-p1") } }
                p { class: "p-muted", { t!("qi-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qi-s4-title") } }
                p { class: "p-lead", { t!("qi-s4-p1") } }
                p { class: "p-muted", { t!("qi-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qi-s5-title") } }
                p { class: "p-lead", { t!("qi-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(QI_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(QI_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(QI_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("qi-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("qi-s6-title") } }
                p { class: "p-lead", { t!("qi-s6-p1") } }
            }
        }
    }
}
