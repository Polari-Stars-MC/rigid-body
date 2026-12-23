use dioxus::prelude::*;
use dioxus_i18n::t;

const FLAB_MAIN_C: &str = r##"/* ⟦皮托、雷诺、沿程/局部损失与射流动量。|Pitot, Reynolds, major/minor losses and jet momentum.⟧ */
#include <math.h>
#include <stdio.h>

#include "rigid_body.h"

int main(void) {
    /* ⟦皮托：总压 0 时，静压为 -½ρv²；动压取相反数。|Pitot: with total pressure 0 the static pressure is -1/2 rho v^2; the dynamic pressure is its negation.⟧ */
    double rho_air = 1.225, v_air = 30.0;
    double q_air = -fluid_bernoulli_pressure(0.0, rho_air, v_air, 0.0, 0.0);
    printf("pitot air q=%.2f Pa\n", q_air);

    /* ⟦文丘里：4:1 收缩。|Venturi: a 4:1 contraction.⟧ */
    double rho = 1000.0, v1 = 2.0, ratio = 4.0;
    double v2 = v1 * ratio;
    double p1 = fluid_bernoulli_pressure(0.0, rho, v1, 0.0, 0.0);
    double p2 = fluid_bernoulli_pressure(0.0, rho, v2, 0.0, 0.0);
    printf("venturi v2=%.1f dp=%.0f Pa\n", v2, p1 - p2);

    /* ⟦Colebrook 30 次迭代；与 Rust 的 darcy_friction_factor 相同。|30 Colebrook iterations; the same loop as Rust's darcy_friction_factor.⟧ */
    double mu = 1.0e-3, diameter = 0.05, speed = 1.0;
    double re = rho * speed * diameter / mu;
    double f = 0.02;
    for (int i = 0; i < 30; i++) {
        double rhs = -2.0 * log10(1.0e-4 / 3.7 + 2.51 / (re * sqrt(f)));
        double next = 1.0 / (rhs * rhs);
        if (fabs(next - f) < 1.0e-10) { f = next; break; }
        f = next;
    }
    double head_f = f * (10.0 / diameter) * speed * speed / (2.0 * 9.81);
    double head_m = 5.4 * speed * speed / (2.0 * 9.81);
    printf("pipe Re=%.0f f=%.5f h_f=%.4f m h_m=%.4f m dp=%.0f Pa\n",
           re, f, head_f, head_m, rho * 9.81 * (head_f + head_m));
    double critical = 2300.0 * mu / (rho * diameter);
    printf("regime=%d critical=%.4f m/s\n",
           re < 2000.0 ? 0 : (re < 4000.0 ? 1 : 2), critical);

    /* ⟦射流：平板的 90° 转向与 180° 回流的反力。|Jet: the 90 degree plate and the 180 degree return vane.⟧ */
    double d = 0.01, area = 3.141592653589793 * d * d / 4.0, vj = 10.0;
    double flow = rho * area * vj;
    printf("jet m_dot=%.4f flat=%.3f half_turn=%.3f\n",
           flow, flow * vj, 2.0 * flow * vj);
    return 0;
}"##;

const FLAB_MAIN_JNI: &str = r##"public final class FluidLaboratory {
    // ⟦这些公式没有 JNI 入口，宿主重复同一组闭式。|These formulas have no JNI entry, so the host repeats the closed forms.⟧
    static double darcyFriction(double re, double roughness) {
        double f = 0.02;
        for (int i = 0; i < 30; i++) {
            double rhs = -2.0 * Math.log10(roughness / 3.7 + 2.51 / (re * Math.sqrt(f)));
            double next = 1.0 / (rhs * rhs);
            if (Math.abs(next - f) < 1.0e-10) return next;
            f = next;
        }
        return f;
    }

    public static void main(String[] args) {
        double rhoAir = 1.225, vAir = 30.0;
        System.out.printf("pitot air q=%.2f Pa%n", 0.5 * rhoAir * vAir * vAir);

        double rho = 1000.0, v1 = 2.0, ratio = 4.0;
        double v2 = v1 * ratio;
        System.out.printf("venturi v2=%.1f dp=%.0f Pa%n", v2, 0.5 * rho * (v2 * v2 - v1 * v1));

        double mu = 1.0e-3, diameter = 0.05, speed = 1.0;
        double re = rho * speed * diameter / mu;
        double f = darcyFriction(re, 1.0e-4);
        double headF = f * (10.0 / diameter) * speed * speed / (2.0 * 9.81);
        double headM = 5.4 * speed * speed / (2.0 * 9.81);
        System.out.printf("pipe Re=%.0f f=%.5f h_f=%.4f m h_m=%.4f m dp=%.0f Pa%n",
                re, f, headF, headM, rho * 9.81 * (headF + headM));
        double critical = 2300.0 * mu / (rho * diameter);
        int regime = re < 2000.0 ? 0 : (re < 4000.0 ? 1 : 2);
        System.out.printf("regime=%d critical=%.4f m/s%n", regime, critical);

        double d = 0.01, area = Math.PI * d * d / 4.0, vj = 10.0;
        double flow = rho * area * vj;
        System.out.printf("jet m_dot=%.4f flat=%.3f half_turn=%.3f%n",
                flow, flow * vj, 2.0 * flow * vj);
    }
}"##;

const FLAB_MAIN_RUST: &str = r##"// ⟦皮托、雷诺、沿程/局部损失与射流动量。|Pitot, Reynolds, major/minor losses and jet momentum.⟧
use mps_formula::fluid::{bernoulli_pressure_checked, darcy_friction_factor, flow_regime};
use mps_formula::scientists::osborne_reynolds::formulas::{
    critical_velocity, reynolds_number_pipe,
};

fn main() {
    // ⟦皮托：总压为 0 时静压是 -½ρv²。|Pitot: with total pressure 0 the static pressure is -1/2 rho v^2.⟧
    let q_air = -bernoulli_pressure_checked(0.0, 1.225, 30.0, 0.0, 0.0).expect("finite");
    println!("pitot air q={q_air:.2} Pa");

    // ⟦文丘里：4:1 收缩。|Venturi: a 4:1 contraction.⟧
    let rho = 1000.0_f64;
    let (v1, ratio) = (2.0_f64, 4.0_f64);
    let v2 = v1 * ratio;
    let p1 = bernoulli_pressure_checked(0.0, rho, v1, 0.0, 0.0).expect("finite");
    let p2 = bernoulli_pressure_checked(0.0, rho, v2, 0.0, 0.0).expect("finite");
    println!("venturi v2={v2:.1} dp={:.0} Pa", p1 - p2);

    // ⟦雷诺数与 Colebrook 摩擦因子。|Reynolds number and the Colebrook friction factor.⟧
    let (mu, diameter, speed) = (1.0e-3_f64, 0.05_f64, 1.0_f64);
    let re = reynolds_number_pipe(rho, speed, diameter, mu).expect("positive inputs");
    let f = darcy_friction_factor(re, 1.0e-4).expect("positive inputs");
    let head_f = f * (10.0 / diameter) * speed * speed / (2.0 * 9.81);
    let head_m = 5.4 * speed * speed / (2.0 * 9.81);
    println!(
        "pipe Re={re:.0} f={f:.5} h_f={head_f:.4} m h_m={head_m:.4} m dp={:.0} Pa",
        rho * 9.81 * (head_f + head_m)
    );
    let critical =
        critical_velocity(2300.0, mu, rho, diameter).expect("positive inputs");
    println!(
        "regime={} critical={critical:.4} m/s",
        flow_regime(re)
    );

    // ⟦射流反力：90° 平板与 180° 回流。|Jet reaction: 90 degree plate and 180 degree vane.⟧
    let d = 0.01_f64;
    let area = std::f64::consts::PI * d * d / 4.0;
    let jet_speed = 10.0_f64;
    let flow = rho * area * jet_speed;
    println!(
        "jet m_dot={flow:.4} flat={:.3} half_turn={:.3}",
        flow * jet_speed,
        2.0 * flow * jet_speed
    );
}"##;

/// Fluid mechanics laboratory chapter.
pub fn FluidLaboratoryTutorial() -> Element {
    rsx! {
        section { id: "sec-tutorial-fluid-laboratory", class: "doc-section",
            div { class: "page-head",
                div {
                    div { class: "page-tag", { t!("flab-tag") } }
                    h1 { class: "page-title", { t!("flab-title") } }
                    p { class: "page-desc", { t!("flab-desc") } }
                }
                div { class: "page-index", "T·68" }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("flab-s1-title") } }
                p { class: "p-lead", { t!("flab-s1-p1") } }
                p { class: "p-muted", { t!("flab-s1-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("flab-s2-title") } }
                p { class: "p-lead", { t!("flab-s2-p1") } }
                p { class: "p-muted", { t!("flab-s2-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("flab-s3-title") } }
                p { class: "p-lead", { t!("flab-s3-p1") } }
                p { class: "p-muted", { t!("flab-s3-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("flab-s4-title") } }
                p { class: "p-lead", { t!("flab-s4-p1") } }
                p { class: "p-muted", { t!("flab-s4-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("flab-s5-title") } }
                p { class: "p-lead", { t!("flab-s5-p1") } }
                div { class: "code-lang-group",
                    pre { "data-lang": "c", code { { crate::code_loc::loc(FLAB_MAIN_C) } } }
                    pre { "data-lang": "jni", code { { crate::code_loc::loc(FLAB_MAIN_JNI) } } }
                    pre { "data-lang": "rust", code { { crate::code_loc::loc(FLAB_MAIN_RUST) } } }
                }
                p { class: "p-muted", { t!("flab-s5-p2") } }
            }

            div { class: "section-card",
                h2 { class: "section-heading", { t!("flab-s6-title") } }
                p { class: "p-lead", { t!("flab-s6-p1") } }
            }
        }
    }
}
