//! Cross-forum practical calculations: electronics, chemistry, astronomy and
//! physics measurements.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example cross_forum_dump --features core`

use mps_formula::constants::{C, H_PLANCK};
use std::f64::consts::PI;

const E_CHARGE: f64 = 1.602_176_634e-19;
const F_CONST: f64 = 96_485.332_12;

fn main() {
    electronics_chemistry_astronomy();
    physics_measurements();
}

fn electronics_chemistry_astronomy() {
    let resistance = 0.01_f64;
    let current = 1.0_f64;
    let two_wire = (resistance + 0.1) * current;
    println!(
        "kelvin R=10 mOhm I=1 A V={:.3} mV two-wire={:.1} mV error={:.1}x",
        resistance * current * 1000.0,
        two_wire * 1000.0,
        two_wire / (resistance * current)
    );

    let optical_power = 1.0e-6_f64;
    let responsivity = 0.6_f64;
    let photocurrent = optical_power * responsivity;
    let feedback = 1.0e6_f64;
    let output = photocurrent * feedback;
    println!(
        "tia Iph={:.3} uA Vout={:.3} V BW(1pF)={:.1} kHz BW(10pF)={:.1} kHz",
        photocurrent * 1e6,
        output,
        1.0 / (2.0 * PI * feedback * 1.0e-12) / 1e3,
        1.0 / (2.0 * PI * feedback * 10.0e-12) / 1e3
    );

    let current = 1.0_f64;
    let seconds = 3600.0_f64;
    let copper = 63.55 * current * seconds / (2.0 * F_CONST);
    let hydrogen = current * seconds / (2.0 * F_CONST) * 22.414;
    println!("electrolysis Cu={copper:.4} g H2={hydrogen:.4} L STP");

    let moon_arcsec = 0.518 * 3600.0;
    println!(
        "moon diameter={moon_arcsec:.1} arcsec pixels(60\")={:.1} pixels(30\")={:.1}",
        moon_arcsec / 60.0,
        moon_arcsec / 30.0
    );
    println!(
        "eratosthenes d=800 km angle=7.2 deg R={:.1} km",
        800.0 / 7.2_f64.to_radians()
    );
}

fn physics_measurements() {
    let wavelengths = [470.0e-9_f64, 530.0e-9, 630.0e-9];
    let mut inverse = Vec::new();
    let mut voltages = Vec::new();
    for wavelength in wavelengths {
        let threshold = H_PLANCK * C / (E_CHARGE * wavelength);
        inverse.push(1.0 / wavelength);
        voltages.push(threshold);
        println!("led lambda={:.0} nm V0={threshold:.4} V", wavelength * 1e9);
    }
    let n = wavelengths.len() as f64;
    let sx: f64 = inverse.iter().sum();
    let sy: f64 = voltages.iter().sum();
    let sxx: f64 = inverse.iter().map(|x| x * x).sum();
    let sxy: f64 = inverse
        .iter()
        .zip(voltages.iter())
        .map(|(x, y)| x * y)
        .sum();
    let slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    println!(
        "led fit slope={slope:.6e} recovered h={:.6e}",
        slope * E_CHARGE / C
    );

    let frequency = 2.45e9_f64;
    let wavelength = C / frequency;
    println!(
        "microwave f=2.45 GHz lambda={:.3} cm hot-spot={:.3} cm",
        wavelength * 100.0,
        wavelength * 50.0
    );

    let sound = 343.0_f64;
    let resonance = 440.0_f64;
    let lambda = sound / resonance;
    println!(
        "resonance tube f=440 Hz lambda={:.4} m L1={:.4} L2={:.4} dL={:.4}",
        lambda,
        lambda / 4.0,
        3.0 * lambda / 4.0,
        lambda / 2.0
    );

    let extension = 9.81 * 1.0 / (1.0e-6 * 200.0e9);
    println!(
        "young steel L=1 m A=1 mm2 E=200 GPa dL={:.4} mm",
        extension * 1000.0
    );

    let moon_distance = 384_400.0e3_f64;
    println!(
        "lunar laser round-trip={:.3} s 1ns range={:.3} m",
        2.0 * moon_distance / C,
        C * 1.0e-9 / 2.0
    );
}
