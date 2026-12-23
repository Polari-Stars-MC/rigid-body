use dioxus::prelude::*;
use dioxus_i18n::t;

const AP_MAIN_C: &str = r##"/* ⟦无线电能传输、燃料电池、风电、激光雷达、AMR、磁悬浮、人眼、热机、高速摄影。|Wireless power, fuel cell, wind, LiDAR, AMR, maglev, eye, heat engine and high-speed imaging.⟧ */
#include <math.h>
#include <stdio.h>

#define C0 299792458.0
#define F 96485.33212
#define MU0 1.25663706212e-6
#define PI 3.141592653589793

int main(void) {
    double f = 100.0e3, L = 100.0e-6;
    double cap = 1.0 / ((2.0 * PI * f) * (2.0 * PI * f) * L);
    double R = 0.628, Q = 2.0 * PI * f * L / R, k = 0.1, kq = k * Q;
    printf("wpt C=%.3f nF Q=%.2f kQ=%.3f eta=%.4f\n", cap * 1.0e9, Q, kq,
           kq * kq / pow(1.0 + sqrt(1.0 + kq * kq), 2.0));

    double dg = -237.13e3, dh = -285.83e3;
    double cell = -dg / (2.0 * F);
    printf("fuel-cell E=%.4f V efficiency=%.4f P(1A)=%.4f W\n", cell, fabs(dg / dh), cell);

    double rho = 1.225, diameter = 80.0, area = PI * diameter * diameter / 4.0, speed = 12.0;
    double wind = 0.5 * rho * area * speed * speed * speed;
    printf("wind area=%.1f m2 P_wind=%.3f MW P=%.3f MW Betz=%.4f\n",
           area, wind / 1.0e6, 0.45 * wind / 1.0e6, 16.0 / 27.0);

    printf("lidar pulse %.3f m FMCW %.4f m\n", C0 * 20.0e-9 / 2.0, C0 / (2.0 * 1.0e9));

    double angles[3] = { 0.0, 45.0, 90.0 };
    for (int i = 0; i < 3; i++) {
        double theta = angles[i] * PI / 180.0;
        printf("amr theta=%.0f R=%.2f ohm\n", angles[i], 1000.0 * (1.0 + 0.025 * cos(theta) * cos(theta)));
    }

    double b = 0.5, pole = 0.01, gap = 5.0e-3;
    printf("maglev F=%.2f N NI=%.1f A-turn\n", b * b * pole / (2.0 * MU0), b * gap / MU0);

    double power = 60.0, n = 1.336, axial = 0.024;
    printf("eye f_air=%.2f mm f_vitreous=%.2f mm far=%.3f m correction=%.2f D\n",
           1000.0 / power, 1000.0 * n / power, 1.0 / (power - n / axial), -(power - n / axial));

    double hot[3] = { 373.0, 353.0, 473.0 };
    for (int i = 0; i < 3; i++)
        printf("engine Th=%.0f K eta=%.4f\n", hot[i], 1.0 - 300.0 / hot[i]);

    double shutter[2] = { 1.0 / 4000.0, 1.0 / 40000.0 };
    double fps[2] = { 1000.0, 10000.0 };
    for (int i = 0; i < 2; i++)
        printf("high-speed fps=%.0f blur=%.3f mm frame=%.3f mm\n",
               fps[i], 10.0 * shutter[i] * 1000.0, 10.0 / fps[i] * 1000.0);
    return 0;
}"##;

const AP_MAIN_JNI: &str = r##"public final class GeneralApplied {
    static final double C0 = 299792458.0;
    static final double F = 96485.33212;
    static final double MU0 = 1.25663706212e-6;

    public static void main(String[] args) {
        double f = 100.0e3, L = 100.0e-6;
        double cap = 1.0 / Math.pow(2.0 * Math.PI * f, 2.0) / L;
        double R = 0.628, Q = 2.0 * Math.PI * f * L / R, k = 0.1, kq = k * Q;
        System.out.printf("wpt C=%.3f nF Q=%.2f kQ=%.3f eta=%.4f%n", cap * 1.0e9, Q, kq,
                kq * kq / Math.pow(1.0 + Math.sqrt(1.0 + kq * kq), 2.0));

        double dg = -237.13e3, dh = -285.83e3, cell = -dg / (2.0 * F);
        System.out.printf("fuel-cell E=%.4f V efficiency=%.4f P(1A)=%.4f W%n",
                cell, Math.abs(dg / dh), cell);

        double rho = 1.225, diameter = 80.0, area = Math.PI * diameter * diameter / 4.0;
        double wind = 0.5 * rho * area * Math.pow(12.0, 3.0);
        System.out.printf("wind area=%.1f m2 P_wind=%.3f MW P=%.3f MW Betz=%.4f%n",
                area, wind / 1.0e6, 0.45 * wind / 1.0e6, 16.0 / 27.0);
        System.out.printf("lidar pulse %.3f m FMCW %.4f m%n",
                C0 * 20.0e-9 / 2.0, C0 / (2.0 * 1.0e9));

        for (double angle : new double[] { 0.0, 45.0, 90.0 }) {
            double theta = Math.toRadians(angle);
            System.out.printf("amr theta=%.0f R=%.2f ohm%n", angle,
                    1000.0 * (1.0 + 0.025 * Math.pow(Math.cos(theta), 2.0)));
        }
        System.out.printf("maglev F=%.2f N NI=%.1f A-turn%n",
                0.5 * 0.5 * 0.01 / (2.0 * MU0), 0.5 * 5.0e-3 / MU0);

        double power = 60.0, n = 1.336, axial = 0.024;
        System.out.printf("eye f_air=%.2f mm f_vitreous=%.2f mm far=%.3f m correction=%.2f D%n",
                1000.0 / power, 1000.0 * n / power, 1.0 / (power - n / axial),
                -(power - n / axial));
        for (double hot : new double[] { 373.0, 353.0, 473.0 })
            System.out.printf("engine Th=%.0f K eta=%.4f%n", hot, 1.0 - 300.0 / hot);

        double[] shutter = { 1.0 / 4000.0, 1.0 / 40000.0 };
        double[] fps = { 1000.0, 10000.0 };
        for (int i = 0; i < 2; i++)
            System.out.printf("high-speed fps=%.0f blur=%.3f mm frame=%.3f mm%n",
                    fps[i], 10.0 * shutter[i] * 1000.0, 10.0 / fps[i] * 1000.0);
    }
}"##;

const AP_MAIN_RUST: &str = r##"// ⟦无线电能传输、燃料电池、风电、激光雷达、AMR、磁悬浮、人眼、热机、高速摄影。|Wireless power, fuel cell, wind, LiDAR, AMR, maglev, eye, heat engine and high-speed imaging.⟧
use std::f64::consts::PI;

const C: f64 = 299_792_458.0;
const F: f64 = 96_485.332_12;
const MU_0: f64 = 1.256_637_062_12e-6;

fn main() {
    let f = 100.0e3_f64;
    let inductance = 100.0e-6_f64;
    let cap = 1.0 / ((2.0 * PI * f).powi(2) * inductance);
    let resistance = 0.628_f64;
    let quality = 2.0 * PI * f * inductance / resistance;
    let kq = 0.1 * quality;
    println!(
        "wpt C={:.3} nF Q={quality:.2} kQ={kq:.3} eta={:.4}",
        cap * 1.0e9,
        kq * kq / (1.0 + (1.0 + kq * kq).sqrt()).powi(2)
    );

    let dg = -237.13e3_f64;
    let dh = -285.83e3_f64;
    let cell = -dg / (2.0 * F);
    println!(
        "fuel-cell E={cell:.4} V efficiency={:.4} P(1A)={cell:.4} W",
        (dg / dh).abs()
    );

    let rho = 1.225_f64;
    let diameter = 80.0_f64;
    let area = PI * diameter * diameter / 4.0;
    let wind = 0.5 * rho * area * 12.0_f64.powi(3);
    println!(
        "wind area={area:.1} m2 P_wind={:.3} MW P={:.3} MW Betz={:.4}",
        wind / 1.0e6,
        0.45 * wind / 1.0e6,
        16.0 / 27.0
    );
    println!(
        "lidar pulse {:.3} m FMCW {:.4} m",
        C * 20.0e-9 / 2.0,
        C / (2.0 * 1.0e9)
    );

    for angle in [0.0_f64, 45.0, 90.0] {
        let resistance = 1000.0 * (1.0 + 0.025 * angle.to_radians().cos().powi(2));
        println!("amr theta={angle:.0} R={resistance:.2} ohm");
    }
    println!(
        "maglev F={:.2} N NI={:.1} A-turn",
        0.5 * 0.5 * 0.01 / (2.0 * MU_0),
        0.5 * 5.0e-3 / MU_0
    );

    let power = 60.0_f64;
    let refractive = 1.336_f64;
    let axial = 0.024_f64;
    println!(
        "eye f_air={:.2} mm f_vitreous={:.2} mm far={:.3} m correction={:.2} D",
        1000.0 / power,
        1000.0 * refractive / power,
        1.0 / (power - refractive / axial),
        -(power - refractive / axial)
    );
    for hot in [373.0_f64, 353.0, 473.0] {
        println!("engine Th={hot:.0} K eta={:.4}", 1.0 - 300.0 / hot);
    }

    for (fps, shutter) in [(1000.0_f64, 1.0 / 4000.0), (10_000.0, 1.0 / 40_000.0)] {
        println!(
            "high-speed fps={fps:.0} blur={:.3} mm frame={:.3} mm",
            10.0 * shutter * 1000.0,
            10.0 / fps * 1000.0
        );
    }
}"##;

/// General and applied physics chapter.
pub fn GeneralAppliedPhysicsTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-general-applied-physics", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("ap-tag") } }
                    h1 { class: "page-title", { t!("ap-title") } }
                    p { class: "page-desc", { t!("ap-desc") } }
                }
                div { class: "page-index", "T·82" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s1-title") } }
                p { class: "p-lead", { t!("ap-s1-p1") } }
                p { class: "p-muted", { t!("ap-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s2-title") } }
                p { class: "p-lead", { t!("ap-s2-p1") } }
                p { class: "p-muted", { t!("ap-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s3-title") } }
                p { class: "p-lead", { t!("ap-s3-p1") } }
                p { class: "p-muted", { t!("ap-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s4-title") } }
                p { class: "p-lead", { t!("ap-s4-p1") } }
                p { class: "p-muted", { t!("ap-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s5-title") } }
                p { class: "p-lead", { t!("ap-s5-p1") } }
                p { class: "p-muted", { t!("ap-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s6-title") } }
                p { class: "p-lead", { t!("ap-s6-p1") } }
                p { class: "p-muted", { t!("ap-s6-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s7-title") } }
                p { class: "p-lead", { t!("ap-s7-p1") } }
                p { class: "p-muted", { t!("ap-s7-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s8-title") } }
                p { class: "p-lead", { t!("ap-s8-p1") } }
                p { class: "p-muted", { t!("ap-s8-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s9-title") } }
                p { class: "p-lead", { t!("ap-s9-p1") } }
                p { class: "p-muted", { t!("ap-s9-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s10-title") } }
                p { class: "p-lead", { t!("ap-s10-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(AP_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(AP_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(AP_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("ap-s10-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("ap-s11-title") } }
                p { class: "p-lead", { t!("ap-s11-p1") } }
            }
        }
    }
}
