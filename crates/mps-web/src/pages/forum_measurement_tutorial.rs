use dioxus::prelude::*;
use dioxus_i18n::t;

const FM_MAIN_C: &str = r##"/* ⟦论坛来源的测量实践：多重比较、加权平均、图像叠加、有效质量。|Forum-sourced measurement practice: look-elsewhere, weighted mean, image stacking and effective mass.⟧ */
#include <math.h>
#include <stdio.h>

#define E 1.602176634e-19
#define ME 9.1093837015e-31
#define PI 3.141592653589793

int main(void) {
    double local[3] = { 0.01, 0.01, 2.87e-7 };
    double trials[3] = { 100.0, 1000.0, 100.0 };
    for (int i = 0; i < 3; i++)
        printf("look-elsewhere p=%.2e N=%.0f global=%.4e\n", local[i], trials[i],
               1.0 - pow(1.0 - local[i], trials[i]));

    double xs[3] = { 10.00, 10.10, 9.95 };
    double sig[3] = { 0.05, 0.10, 0.03 };
    double sw = 0.0, swx = 0.0;
    for (int i = 0; i < 3; i++) {
        double w = 1.0 / (sig[i] * sig[i]);
        sw += w;
        swx += w * xs[i];
    }
    printf("weighted mean=%.6f +- %.6f\n", swx / sw, 1.0 / sqrt(sw));

    double long_noise = sqrt(1000.0 + 100.0 + 25.0);
    double stack_noise = sqrt(1000.0 + 100.0 + 2500.0);
    printf("image stacking long SNR=%.2f stack100 SNR=%.2f\n",
           1000.0 / long_noise, 1000.0 / stack_noise);

    double effective = E * 0.1 / (2.0 * PI * 41.8e9);
    printf("effective mass m*/me=%.5f\n", effective / ME);
    return 0;
}"##;

const FM_MAIN_JNI: &str = r##"public final class ForumMeasurement {
    static final double E = 1.602176634e-19;
    static final double ME = 9.1093837015e-31;

    public static void main(String[] args) {
        double[] local = { 0.01, 0.01, 2.87e-7 };
        double[] trials = { 100.0, 1000.0, 100.0 };
        for (int i = 0; i < 3; i++)
            System.out.printf("look-elsewhere p=%.2e N=%.0f global=%.4e%n",
                    local[i], trials[i], 1.0 - Math.pow(1.0 - local[i], trials[i]));

        double[] xs = { 10.00, 10.10, 9.95 };
        double[] sig = { 0.05, 0.10, 0.03 };
        double sw = 0.0, swx = 0.0;
        for (int i = 0; i < 3; i++) {
            double w = 1.0 / (sig[i] * sig[i]);
            sw += w;
            swx += w * xs[i];
        }
        System.out.printf("weighted mean=%.6f +- %.6f%n", swx / sw, 1.0 / Math.sqrt(sw));

        double longNoise = Math.sqrt(1000.0 + 100.0 + 25.0);
        double stackNoise = Math.sqrt(1000.0 + 100.0 + 2500.0);
        System.out.printf("image stacking long SNR=%.2f stack100 SNR=%.2f%n",
                1000.0 / longNoise, 1000.0 / stackNoise);

        double effective = E * 0.1 / (2.0 * Math.PI * 41.8e9);
        System.out.printf("effective mass m*/me=%.5f%n", effective / ME);
    }
}"##;

const FM_MAIN_RUST: &str = r##"// ⟦论坛来源的测量实践：多重比较、加权平均、图像叠加、有效质量。|Forum-sourced measurement practice: look-elsewhere, weighted mean, image stacking and effective mass.⟧
const E: f64 = 1.602_176_634e-19;
const ME: f64 = 9.109_383_701_5e-31;

fn main() {
    for (local, trials) in [(0.01_f64, 100.0_f64), (0.01, 1000.0), (2.87e-7, 100.0)] {
        println!(
            "look-elsewhere p={local:.2e} N={trials:.0} global={:.4e}",
            1.0 - (1.0 - local).powf(trials)
        );
    }

    let values = [10.00_f64, 10.10, 9.95];
    let errors = [0.05_f64, 0.10, 0.03];
    let weights: Vec<f64> = errors.iter().map(|s| 1.0 / (s * s)).collect();
    let mean = values.iter().zip(weights.iter()).map(|(x, w)| x * w).sum::<f64>()
        / weights.iter().sum::<f64>();
    let uncertainty = 1.0 / weights.iter().sum::<f64>().sqrt();
    println!("weighted mean={mean:.6} +- {uncertainty:.6}");

    let long_noise = (1000.0_f64 + 100.0 + 25.0).sqrt();
    let stack_noise = (1000.0_f64 + 100.0 + 2500.0).sqrt();
    println!(
        "image stacking long SNR={:.2} stack100 SNR={:.2}",
        1000.0 / long_noise,
        1000.0 / stack_noise
    );

    let effective = E * 0.1 / (2.0 * std::f64::consts::PI * 41.8e9);
    println!("effective mass m*/me={:.5}", effective / ME);
}"##;

/// Forum-sourced measurement-practice chapter.
pub fn ForumMeasurementTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-forum-measurement", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("fm-tag") } }
                    h1 { class: "page-title", { t!("fm-title") } }
                    p { class: "page-desc", { t!("fm-desc") } }
                }
                div { class: "page-index", "T·89" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("fm-s1-title") } }
                p { class: "p-lead", { t!("fm-s1-p1") } }
                p { class: "p-muted", { t!("fm-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("fm-s2-title") } }
                p { class: "p-lead", { t!("fm-s2-p1") } }
                p { class: "p-muted", { t!("fm-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("fm-s3-title") } }
                p { class: "p-lead", { t!("fm-s3-p1") } }
                p { class: "p-muted", { t!("fm-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("fm-s4-title") } }
                p { class: "p-lead", { t!("fm-s4-p1") } }
                p { class: "p-muted", { t!("fm-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("fm-s5-title") } }
                p { class: "p-lead", { t!("fm-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FM_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FM_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FM_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("fm-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("fm-s6-title") } }
                p { class: "p-lead", { t!("fm-s6-p1") } }
            }
        }
    }
}
