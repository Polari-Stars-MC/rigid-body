use dioxus::prelude::*;
use dioxus_i18n::t;

const FT_MAIN_C: &str = r##"/* ⟦论坛来源的桌面实验：光速、光栅、硬币声、耦合摆、乒乓水杯、咖啡冷却。|Forum-sourced tabletop experiments: speed of light, grating, coin sound, coupled pendulums, ping-pong/water and coffee cooling.⟧ */
#include <math.h>
#include <stdio.h>

#define C0 299792458.0
#define G 9.81
#define PI 3.141592653589793

int main(void) {
    double t = 2.0 * 10.0 / C0, deflection = 2.0 * 1000.0 * t;
    printf("speed-of-light t=%.2f ns deflection=%.4e rad shift=%.3f mm\n",
           t * 1.0e9, deflection, deflection * 1000.0);

    double d = 1.0 / (600.0 * 1000.0), lambda = 650.0e-9;
    for (int order = 1; order <= 2; order++)
        printf("grating m=%d theta=%.2f deg\n", order,
               asin(order * lambda / d) * 180.0 / PI);

    double impact = sqrt(2.0 * G * 1.0);
    double contact = PI * sqrt(5.67e-3 / 1.0e6);
    printf("coin v=%.3f m/s contact=%.3e s f=%.1f Hz\n", impact, contact, 1.0 / (2.0 * contact));

    double w1 = sqrt(G / 1.0), w2 = sqrt(G / 1.0 + 2.0 * 0.5 / 0.2);
    printf("coupled f1=%.4f Hz f2=%.4f Hz beat=%.3f s\n",
           w1 / (2.0 * PI), w2 / (2.0 * PI), 1.0 / ((w2 - w1) / (2.0 * PI)));

    double ball = 2.7e-3, water = 0.1, speed = sqrt(2.0 * G * 0.5);
    double rebound = (ball - water) / (ball + water) * (-speed)
                   + 2.0 * water / (ball + water) * speed;
    printf("ping-pong v=%.3f m/s rebound=%.3f m/s height=%.3f m\n",
           speed, rebound, rebound * rebound / (2.0 * G));

    double mc = 0.25, ms = 0.03, cpc = 4180.0, cps = 500.0;
    double no_spoon = 20.0 + 70.0 * exp(-2.0 * 300.0 / (mc * cpc));
    double mixed = (mc * cpc * 90.0 + ms * cps * 20.0) / (mc * cpc + ms * cps);
    double with_spoon = 20.0 + (mixed - 20.0) * exp(-2.0 * 300.0 / (mc * cpc + ms * cps));
    printf("coffee no-spoon=%.3f C mixed=%.3f C with-spoon=%.3f C\n",
           no_spoon, mixed, with_spoon);
    return 0;
}"##;

const FT_MAIN_JNI: &str = r##"public final class ForumTabletop {
    static final double C0 = 299792458.0;
    static final double G = 9.81;

    public static void main(String[] args) {
        double t = 2.0 * 10.0 / C0, deflection = 2.0 * 1000.0 * t;
        System.out.printf("speed-of-light t=%.2f ns deflection=%.4e rad shift=%.3f mm%n",
                t * 1.0e9, deflection, deflection * 1000.0);

        double d = 1.0 / (600.0 * 1000.0), lambda = 650.0e-9;
        for (int order = 1; order <= 2; order++)
            System.out.printf("grating m=%d theta=%.2f deg%n", order,
                    Math.toDegrees(Math.asin(order * lambda / d)));

        double impact = Math.sqrt(2.0 * G), contact = Math.PI * Math.sqrt(5.67e-3 / 1.0e6);
        System.out.printf("coin v=%.3f m/s contact=%.3e s f=%.1f Hz%n",
                impact, contact, 1.0 / (2.0 * contact));

        double w1 = Math.sqrt(G), w2 = Math.sqrt(G + 2.0 * 0.5 / 0.2);
        System.out.printf("coupled f1=%.4f Hz f2=%.4f Hz beat=%.3f s%n",
                w1 / (2.0 * Math.PI), w2 / (2.0 * Math.PI),
                1.0 / ((w2 - w1) / (2.0 * Math.PI)));

        double ball = 2.7e-3, water = 0.1, speed = Math.sqrt(G);
        double rebound = (ball - water) / (ball + water) * (-speed)
                + 2.0 * water / (ball + water) * speed;
        System.out.printf("ping-pong v=%.3f m/s rebound=%.3f m/s height=%.3f m%n",
                speed, rebound, rebound * rebound / (2.0 * G));

        double mc = 0.25, ms = 0.03, cpc = 4180.0, cps = 500.0;
        double noSpoon = 20.0 + 70.0 * Math.exp(-2.0 * 300.0 / (mc * cpc));
        double mixed = (mc * cpc * 90.0 + ms * cps * 20.0) / (mc * cpc + ms * cps);
        double withSpoon = 20.0 + (mixed - 20.0)
                * Math.exp(-2.0 * 300.0 / (mc * cpc + ms * cps));
        System.out.printf("coffee no-spoon=%.3f C mixed=%.3f C with-spoon=%.3f C%n",
                noSpoon, mixed, withSpoon);
    }
}"##;

const FT_MAIN_RUST: &str = r##"// ⟦论坛来源的桌面实验：光速、光栅、硬币声、耦合摆、乒乓水杯、咖啡冷却。|Forum-sourced tabletop experiments: speed of light, grating, coin sound, coupled pendulums, ping-pong/water and coffee cooling.⟧
use mps_formula::constants::C;
use std::f64::consts::PI;

const G: f64 = 9.81;

fn main() {
    let t = 2.0 * 10.0 / C;
    let deflection = 2.0 * 1000.0 * t;
    println!(
        "speed-of-light t={:.2} ns deflection={:.4e} rad shift={:.3} mm",
        t * 1e9,
        deflection,
        deflection * 1000.0
    );

    let d = 1.0 / (600.0 * 1000.0);
    let lambda = 650.0e-9_f64;
    for order in 1..=2 {
        println!(
            "grating m={order} theta={:.2} deg",
            (order as f64 * lambda / d).asin().to_degrees()
        );
    }

    let impact = (2.0 * G).sqrt();
    let contact = PI * (5.67e-3_f64 / 1.0e6).sqrt();
    println!(
        "coin v={impact:.3} m/s contact={:.3e} s f={:.1} Hz",
        contact,
        1.0 / (2.0 * contact)
    );

    let w1 = (G / 1.0_f64).sqrt();
    let w2 = (G / 1.0 + 2.0 * 0.5 / 0.2).sqrt();
    println!(
        "coupled f1={:.4} Hz f2={:.4} Hz beat={:.3} s",
        w1 / (2.0 * PI),
        w2 / (2.0 * PI),
        1.0 / ((w2 - w1) / (2.0 * PI))
    );

    let ball = 2.7e-3_f64;
    let water = 0.1_f64;
    let speed = (2.0 * G * 0.5).sqrt();
    let rebound = (ball - water) / (ball + water) * (-speed)
        + 2.0 * water / (ball + water) * speed;
    println!(
        "ping-pong v={speed:.3} m/s rebound={rebound:.3} m/s height={:.3} m",
        rebound * rebound / (2.0 * G)
    );

    let coffee_mass = 0.25_f64;
    let spoon_mass = 0.03_f64;
    let coffee_cp = 4180.0_f64;
    let spoon_cp = 500.0_f64;
    let no_spoon = 20.0 + 70.0 * (-2.0 * 300.0 / (coffee_mass * coffee_cp)).exp();
    let mixed = (coffee_mass * coffee_cp * 90.0 + spoon_mass * spoon_cp * 20.0)
        / (coffee_mass * coffee_cp + spoon_mass * spoon_cp);
    let with_spoon = 20.0
        + (mixed - 20.0)
            * (-2.0 * 300.0 / (coffee_mass * coffee_cp + spoon_mass * spoon_cp)).exp();
    println!(
        "coffee no-spoon={no_spoon:.3} C mixed={mixed:.3} C with-spoon={with_spoon:.3} C"
    );
}"##;

/// Forum-sourced tabletop experiments chapter.
pub fn ForumTabletopTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-forum-tabletop", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("ft-tag") } }
                    h1 { class: "page-title", { t!("ft-title") } }
                    p { class: "page-desc", { t!("ft-desc") } }
                }
                div { class: "page-index", "T·88" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ft-s1-title") } }
                p { class: "p-lead", { t!("ft-s1-p1") } }
                p { class: "p-muted", { t!("ft-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ft-s2-title") } }
                p { class: "p-lead", { t!("ft-s2-p1") } }
                p { class: "p-muted", { t!("ft-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ft-s3-title") } }
                p { class: "p-lead", { t!("ft-s3-p1") } }
                p { class: "p-muted", { t!("ft-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ft-s4-title") } }
                p { class: "p-lead", { t!("ft-s4-p1") } }
                p { class: "p-muted", { t!("ft-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ft-s5-title") } }
                p { class: "p-lead", { t!("ft-s5-p1") } }
                p { class: "p-muted", { t!("ft-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ft-s6-title") } }
                p { class: "p-lead", { t!("ft-s6-p1") } }
                p { class: "p-muted", { t!("ft-s6-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ft-s7-title") } }
                p { class: "p-lead", { t!("ft-s7-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FT_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FT_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FT_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("ft-s7-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ft-s8-title") } }
                p { class: "p-lead", { t!("ft-s8-p1") } }
            }
        }
    }
}
