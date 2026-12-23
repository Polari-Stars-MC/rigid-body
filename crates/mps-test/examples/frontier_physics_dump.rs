//! Extreme conditions, quantum information, modern optics and large-facility
//! reference calculations.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example frontier_physics_dump --features core`

use mps_formula::constants::{C, H_BAR, H_PLANCK, K_B, M_ELECTRON};
use std::f64::consts::PI;

const E_CHARGE: f64 = 1.602_176_634e-19;
const EPS_0: f64 = 8.854_187_812_8e-12;
const U_ATOMIC: f64 = 1.660_539_066_60e-27;
const G: f64 = 9.81;

fn main() {
    extreme_conditions();
    quantum_information();
    modern_optics();
    frontier_facilities();
}

fn extreme_conditions() {
    let force = 10_000.0_f64;
    let culet = 0.3e-3_f64;
    let area = PI * (culet / 2.0).powi(2);
    println!(
        "dac force={force:.0} N culet={:.1} mm pressure={:.2} GPa",
        culet * 1000.0,
        force / area / 1.0e9
    );
    let lambda0 = 694.24_f64;
    let (a_cal, b_cal) = (1904.0_f64, 7.665_f64);
    for pressure in [10.0_f64, 50.0, 100.0] {
        let lambda = lambda0 * (1.0 + pressure * b_cal / a_cal).powf(1.0 / b_cal);
        println!(
            "ruby P={pressure:.0} GPa lambda={lambda:.3} nm shift={:.3} nm",
            lambda - lambda0
        );
    }

    let temperature = 4.2_f64;
    let field = 10.0_f64;
    let cyclotron = H_BAR * E_CHARGE * field / M_ELECTRON;
    let length = (H_BAR / (E_CHARGE * field)).sqrt();
    println!(
        "low-temp kT={:.4} meV B=10 T cyclotron={:.3} meV f={:.2} GHz lB={:.3} nm",
        K_B * temperature / E_CHARGE * 1000.0,
        cyclotron / E_CHARGE * 1000.0,
        cyclotron / H_PLANCK / 1.0e9,
        length * 1.0e9
    );

    let tau_b = 150.0e-12_f64;
    let tau_d = 350.0e-12_f64;
    let kappa = 1.0e9_f64;
    let rate_b = 1.0 / tau_b;
    let rate_d = 1.0 / tau_d;
    let tau1 = 1.0 / (rate_b + kappa);
    let intensity = kappa / (rate_b - rate_d + kappa);
    println!(
        "positron tau1={:.1} ps I2={intensity:.4} tau2={:.1} ps",
        tau1 * 1.0e12,
        tau_d * 1.0e12
    );

    let mu = 0.04_f64;
    let mu_water = 0.02_f64;
    let thickness = 5.0_f64;
    println!(
        "ct I/I0={:.4} HU={:.0}",
        (-mu * thickness).exp(),
        1000.0 * (mu - mu_water) / mu_water
    );
    let density = 1.0e18_f64;
    let electron_temp = 10.0 * E_CHARGE;
    let debye = (EPS_0 * electron_temp / (density * E_CHARGE * E_CHARGE)).sqrt();
    let plasma = 1.0 / (2.0 * PI) * (density * E_CHARGE * E_CHARGE / (EPS_0 * M_ELECTRON)).sqrt();
    println!(
        "plasma ne=1e18 Te=10 eV lambda_D={:.2} um f_p={:.3} GHz",
        debye * 1.0e6,
        plasma / 1.0e9
    );
}

fn quantum_information() {
    for visibility in [1.0_f64, 0.95, 0.9] {
        println!(
            "chsh V={visibility:.2} S={:.4}",
            2.0 * 2.0_f64.sqrt() * visibility
        );
    }
    let error = 0.03_f64;
    let entropy = -(error * error.log2() + (1.0 - error) * (1.0 - error).log2());
    println!(
        "bb84 Q=0.03 H2={entropy:.4} key_rate={:.4}",
        1.0 - 2.0 * entropy
    );

    let gamma = 28.025e6_f64;
    for field in [1.0e-6_f64, 10.0e-6, 1.0e-3] {
        println!(
            "nv B={:.2e} T splitting={:.3} Hz",
            field,
            2.0 * gamma * field
        );
    }

    let mass = 40.0 * U_ATOMIC;
    let r0 = 0.5e-3_f64;
    let voltage = 100.0_f64;
    let omega = 2.0 * PI * 20.0e6_f64;
    let q = 2.0 * E_CHARGE * voltage / (mass * r0 * r0 * omega * omega);
    let secular = q / 2.0_f64.sqrt() * omega / (2.0 * PI);
    println!(
        "paul 40Ca+ r0=0.5 mm V0=100 V Omega=20 MHz q={q:.4} secular={:.3} MHz",
        secular / 1.0e6
    );
}

fn modern_optics() {
    println!("shg 1064 nm -> 532 nm; sfg 1064+532 -> 354.7 nm");
    let power = 0.1_f64;
    let lambda = 532.0e-9_f64;
    let angular = 2.0 * PI * C / lambda;
    println!(
        "vortex l=1 P=0.1 W torque={:.3e} N m photon_rate={:.3e} s^-1",
        power / angular,
        power / (H_PLANCK * C / lambda)
    );
    for power in [0.1_f64, 1.0] {
        println!(
            "radiation P={power:.1} W absorb={:.3e} N reflect={:.3e} N",
            power / C,
            2.0 * power / C
        );
    }
    let frequency = 1.0e12_f64;
    println!(
        "thz f=1 THz lambda={:.3} mm photon={:.3} meV T_equiv={:.2} K",
        C / frequency * 1000.0,
        H_PLANCK * frequency / E_CHARGE * 1000.0,
        H_PLANCK * frequency / K_B
    );
}

fn frontier_facilities() {
    let wimp = 100.0_f64;
    let xenon = 131.0 * 0.9315_f64;
    let beta = 220.0e3 / C;
    let recoil_gev = 2.0 * wimp * wimp * xenon / (wimp + xenon).powi(2) * beta * beta;
    println!(
        "dark-matter mchi=100 GeV Xe max recoil={:.2} keV",
        recoil_gev * 1.0e6
    );

    let dm2 = 2.5e-3_f64;
    let baseline = 1300.0_f64;
    let energy = 3.0_f64;
    let phase = 1.267 * dm2 * baseline / energy;
    let probability = 0.085 * phase.sin().powi(2);
    println!("neutrino L=1300 km E=3 GeV phase={phase:.4} P(mu->e)={probability:.4}");

    let mass = 87.0 * U_ATOMIC;
    let wavelength = 780.0e-9_f64;
    let k = 2.0 * PI / wavelength;
    let recoil = H_BAR * k / mass;
    let free_fall = 0.5 * G * 1.0;
    println!(
        "atom-interferometer Rb87 recoil={:.3} mm/s free_fall={free_fall:.3} m phase_kgT2={:.3e} rad",
        recoil * 1000.0,
        k * G
    );
}
