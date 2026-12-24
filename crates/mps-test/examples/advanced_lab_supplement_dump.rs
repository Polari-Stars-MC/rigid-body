//! Advanced-lab supplement reference calculations following the MIT Junior
//! Lab and TeachSpin experiment lists.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example advanced_lab_supplement_dump --features core`

use mps_formula::constants::{C, H_PLANCK, K_B};
use std::f64::consts::PI;

const E_CHARGE: f64 = 1.602_176_634e-19;
const U_ATOMIC: f64 = 1.660_539_066_60e-27;

fn main() {
    single_photon_magneto_optics();
    noise_and_control();
    condensed_ultrasound_laser();
}

fn single_photon_magneto_optics() {
    let lambda = 632.8e-9_f64;
    let slit = 0.1e-3_f64;
    let distance = 1.0_f64;
    println!(
        "two-slit lambda=632.8 nm d=0.1 mm L=1 m fringe={:.3} mm photons@1pW={:.3e}/s",
        lambda * distance / slit * 1000.0,
        1.0e-12 / (H_PLANCK * C / lambda)
    );

    let verdet = 4.4_f64;
    let field = 0.5_f64;
    let length = 0.1_f64;
    let rotation = verdet * field * length;
    println!(
        "faraday V=4.4 rad/T/m B=0.5 T L=0.1 m theta={rotation:.3} rad ({:.2} deg)",
        rotation.to_degrees()
    );

    let moment = 1.0e-3_f64;
    let torque = moment * 0.5;
    let inertia = 1.0e-5_f64;
    let torsion = 1.0e-3_f64;
    println!(
        "magnetic torque m=1e-3 A m2 B=0.5 T tau={torque:.3e} N m torsion T={:.3} s",
        2.0 * PI * (inertia / torsion).sqrt()
    );

    let fp_length = 0.01_f64;
    let reflectivity = 0.95_f64;
    let fsr = C / (2.0 * fp_length);
    let fsr_wavelength = lambda * lambda / (2.0 * fp_length);
    let finesse = PI * reflectivity.sqrt() / (1.0 - reflectivity);
    println!(
        "fabry-perot L=10 mm R=0.95 FSR={:.3} GHz ({:.4} nm) finesse={finesse:.2} resolution={:.1} MHz",
        fsr / 1.0e9,
        fsr_wavelength * 1.0e9,
        fsr / finesse / 1.0e6
    );
}

fn noise_and_control() {
    let resistance = 1.0e6_f64;
    let temperature = 300.0_f64;
    let bandwidth = 10_000.0_f64;
    let johnson = (4.0 * K_B * temperature * resistance * bandwidth).sqrt();
    println!(
        "johnson R=1 Mohm T=300 K BW=10 kHz Vrms={:.3} uV",
        johnson * 1.0e6
    );

    for current in [1.0e-9_f64, 1.0e-6] {
        let inner = 2.0 * E_CHARGE * current * bandwidth;
        println!(
            "shot I={current:.0e} A BW=10 kHz Irms={:.3} pA",
            inner.sqrt() * 1.0e12
        );
    }

    let time_constant = 1.0_f64;
    let enbw = 1.0 / (4.0 * time_constant);
    println!(
        "lock-in tau=1 s ENBW={enbw:.3} Hz reduction vs 100 kHz={:.1}",
        (100_000.0 / enbw).sqrt()
    );

    let t2 = 1.0e-3_f64;
    for tau in [0.5e-3_f64, 0.1e-3] {
        println!(
            "spin-echo T2=1 ms tau={:.1} ms echo={:.4}",
            tau * 1e3,
            (-2.0 * tau / t2).exp()
        );
    }
}

fn condensed_ultrasound_laser() {
    println!(
        "quantum Hall R_K=h/e2={:.3} ohm",
        H_PLANCK / (E_CHARGE * E_CHARGE)
    );

    let flux = H_PLANCK / (2.0 * E_CHARGE);
    println!(
        "josephson Phi0={flux:.6e} Wb V(1GHz)={:.4} uV",
        flux * 1.0e9 * 1.0e6
    );

    let sound = 1480.0_f64;
    let path = 0.1_f64;
    println!(
        "ultrasonic water c=1480 m/s path=0.1 m pulse-echo={:.1} us 1MHz lambda={:.2} mm",
        2.0 * path / sound * 1.0e6,
        sound / 1.0e6 * 1e3
    );

    let lambda = 780.241e-9_f64;
    let frequency = C / lambda;
    let mass = 87.0 * U_ATOMIC;
    let doppler = frequency / C * (8.0 * K_B * 300.0 * 2.0_f64.ln() / mass).sqrt();
    println!(
        "rb D2 lambda=780.241 nm nu={:.4} THz Doppler FWHM={:.1} MHz",
        frequency / 1.0e12,
        doppler / 1.0e6
    );
}
