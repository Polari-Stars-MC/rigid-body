use dioxus::prelude::*;
use dioxus_i18n::t;

const CF_MAIN_C: &str = r##"/* ⟦四线电阻、光电流放大器、电解、月球分辨率、地球半径。|Four-wire resistance, photocurrent amplifier, electrolysis, lunar resolution and Earth radius.⟧ */
#include <math.h>
#include <stdio.h>

#define F 96485.33212
#define PI 3.141592653589793

int main(void) {
    printf("kelvin V=%.3f mV two-wire=%.1f mV error=%.1fx\n", 10.0, 110.0, 11.0);

    double photocurrent = 1.0e-6 * 0.6;
    printf("tia Iph=%.3f uA Vout=%.3f V BW(1pF)=%.1f kHz BW(10pF)=%.1f kHz\n",
           photocurrent * 1.0e6, photocurrent * 1.0e6,
           1.0 / (2.0 * PI * 1.0e6 * 1.0e-12) / 1.0e3,
           1.0 / (2.0 * PI * 1.0e6 * 10.0e-12) / 1.0e3);

    printf("electrolysis Cu=%.4f g H2=%.4f L STP\n",
           63.55 * 3600.0 / (2.0 * F), 3600.0 / (2.0 * F) * 22.414);

    printf("moon diameter=%.1f arcsec pixels(60)=%.1f pixels(30)=%.1f\n",
           0.518 * 3600.0, 0.518 * 3600.0 / 60.0, 0.518 * 3600.0 / 30.0);
    printf("eratosthenes R=%.1f km\n", 800.0 / (7.2 * PI / 180.0));
    return 0;
}"##;

const CF_MAIN_JNI: &str = r##"public final class CrossForumOne {
    static final double F = 96485.33212;

    public static void main(String[] args) {
        System.out.println("kelvin V=10.000 mV two-wire=110.0 mV error=11.0x");
        double photocurrent = 1.0e-6 * 0.6;
        System.out.printf("tia Iph=%.3f uA Vout=%.3f V BW(1pF)=%.1f kHz BW(10pF)=%.1f kHz%n",
                photocurrent * 1.0e6, photocurrent * 1.0e6,
                1.0 / (2.0 * Math.PI * 1.0e6 * 1.0e-12) / 1.0e3,
                1.0 / (2.0 * Math.PI * 1.0e6 * 10.0e-12) / 1.0e3);
        System.out.printf("electrolysis Cu=%.4f g H2=%.4f L STP%n",
                63.55 * 3600.0 / (2.0 * F), 3600.0 / (2.0 * F) * 22.414);
        System.out.printf("moon diameter=%.1f arcsec pixels(60)=%.1f pixels(30)=%.1f%n",
                0.518 * 3600.0, 0.518 * 3600.0 / 60.0, 0.518 * 3600.0 / 30.0);
        System.out.printf("eratosthenes R=%.1f km%n", 800.0 / Math.toRadians(7.2));
    }
}"##;

const CF_MAIN_RUST: &str = r##"// ⟦四线电阻、光电流放大器、电解、月球分辨率、地球半径。|Four-wire resistance, photocurrent amplifier, electrolysis, lunar resolution and Earth radius.⟧
const F: f64 = 96_485.332_12;

fn main() {
    println!("kelvin V=10.000 mV two-wire=110.0 mV error=11.0x");
    let photocurrent = 1.0e-6 * 0.6;
    println!(
        "tia Iph={:.3} uA Vout={:.3} V BW(1pF)={:.1} kHz BW(10pF)={:.1} kHz",
        photocurrent * 1.0e6,
        photocurrent * 1.0e6,
        1.0 / (2.0 * std::f64::consts::PI * 1.0e6 * 1.0e-12) / 1.0e3,
        1.0 / (2.0 * std::f64::consts::PI * 1.0e6 * 10.0e-12) / 1.0e3
    );
    println!(
        "electrolysis Cu={:.4} g H2={:.4} L STP",
        63.55 * 3600.0 / (2.0 * F),
        3600.0 / (2.0 * F) * 22.414
    );
    println!(
        "moon diameter={:.1} arcsec pixels(60)={:.1} pixels(30)={:.1}",
        0.518 * 3600.0,
        0.518 * 3600.0 / 60.0,
        0.518 * 3600.0 / 30.0
    );
    println!("eratosthenes R={:.1} km", 800.0 / 7.2_f64.to_radians());
}"##;

/// Cross-forum electronics, chemistry and astronomy chapter.
pub fn CrossForumPracticalsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-cross-forum-practicals", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("cf-tag") } }
                    h1 { class: "page-title", { t!("cf-title") } }
                    p { class: "page-desc", { t!("cf-desc") } }
                }
                div { class: "page-index", "T·90" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cf-s1-title") } }
                p { class: "p-lead", { t!("cf-s1-p1") } }
                p { class: "p-muted", { t!("cf-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cf-s2-title") } }
                p { class: "p-lead", { t!("cf-s2-p1") } }
                p { class: "p-muted", { t!("cf-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cf-s3-title") } }
                p { class: "p-lead", { t!("cf-s3-p1") } }
                p { class: "p-muted", { t!("cf-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cf-s4-title") } }
                p { class: "p-lead", { t!("cf-s4-p1") } }
                p { class: "p-muted", { t!("cf-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cf-s5-title") } }
                p { class: "p-lead", { t!("cf-s5-p1") } }
                p { class: "p-muted", { t!("cf-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cf-s6-title") } }
                p { class: "p-lead", { t!("cf-s6-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(CF_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(CF_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(CF_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("cf-s6-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("cf-s7-title") } }
                p { class: "p-lead", { t!("cf-s7-p1") } }
            }
        }
    }
}
