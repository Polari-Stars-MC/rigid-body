//! Modern-physics, spectroscopy, condensed-matter, nuclear and optics
//! reference calculations for the final tutorial group.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example modern_physics_dump --features core`

use mps_formula::constants::{C, H_BAR, H_PLANCK, K_B, M_ELECTRON};
use mps_formula::quantum::{
    compton_scattered_wavelength, compton_wavelength_shift, photoelectric_max_kinetic,
};
use std::f64::consts::PI;

const E_CHARGE: f64 = 1.602_176_634e-19;
const U_ATOMIC: f64 = 1.660_539_066_60e-27;
const G: f64 = 9.81;

fn main() {
    modern_physics();
    magnetic_resonance();
    condensed_matter();
    nuclear_particle();
    optics_frontier();
}

fn modern_physics() {
    let mu_b = mps_formula::disciplines::quantum_mechanics::bohr_magneton();
    let b = 1.0_f64;
    let dnu = mu_b * b / H_PLANCK;
    let lambda = 589.3e-9_f64;
    let dlambda = lambda * lambda * dnu / C;
    println!("zeeman B=1.0 T dnu={dnu:.6e} Hz dlambda={:.6e} m", dlambda);

    let excitation = 4.9_f64;
    println!(
        "franck-hertz E1={excitation:.1} eV f={:.6e} Hz lambda={:.3} nm dips=4.9/9.8/14.7 V",
        excitation * E_CHARGE / H_PLANCK,
        H_PLANCK * C / (excitation * E_CHARGE) * 1.0e9
    );

    let radius = 0.5e-6_f64;
    let density = 900.0_f64;
    let plate = 5.0e-3_f64;
    let mass = 4.0 / 3.0 * PI * radius * radius * radius * density;
    for n in 1..=5 {
        let voltage = mass * G * plate / (n as f64 * E_CHARGE);
        let recovered = mass * G * plate / voltage;
        println!(
            "millikan n={n} U={voltage:.3} V q/e={:.6}",
            recovered / E_CHARGE
        );
    }

    let work = 2.14_f64 * E_CHARGE;
    let wavelengths = [400.0e-9_f64, 450.0e-9, 500.0e-9, 550.0e-9];
    let mut frequencies = Vec::new();
    let mut stops = Vec::new();
    for lambda in wavelengths {
        let frequency = C / lambda;
        let kinetic = photoelectric_max_kinetic(frequency, work).expect("finite");
        frequencies.push(frequency);
        stops.push(kinetic / E_CHARGE);
        println!(
            "photoelectric lambda={:.0} nm f={frequency:.6e} Hz Kmax={:.4} eV",
            lambda * 1.0e9,
            kinetic / E_CHARGE
        );
    }
    let n = frequencies.len() as f64;
    let sx: f64 = frequencies.iter().sum();
    let sy: f64 = stops.iter().sum();
    let sxx: f64 = frequencies.iter().map(|f| f * f).sum();
    let sxy: f64 = frequencies
        .iter()
        .zip(stops.iter())
        .map(|(f, v)| f * v)
        .sum();
    let slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    let intercept = (sy - slope * sx) / n;
    println!(
        "photoelectric fit h/e={slope:.6e} recovered h={:.6e} intercept={intercept:.4}",
        slope * E_CHARGE
    );
}

fn magnetic_resonance() {
    let gamma_proton = 42.577_478_518e6_f64;
    for b in [1.5_f64, 3.0, 7.0, 11.7] {
        println!("nmr B={b:.1} T f={:.4} MHz", gamma_proton * b / 1.0e6);
    }
    let b1 = 1.0e-3_f64;
    let t90 = 1.0 / (4.0 * gamma_proton * b1);
    let t2 = 0.1_f64;
    let gradient = 40.0e-3_f64;
    let slice = 5.0e-3_f64;
    println!(
        "nmr pulse t90={:.3} us T2 line Hz={:.3} MRI 5mm/40mT/m={:.1} Hz",
        t90 * 1.0e6,
        1.0 / (PI * t2),
        gamma_proton * gradient * slice
    );

    let g = 2.0023_f64;
    let frequency = 9.5e9_f64;
    let resonance =
        H_PLANCK * frequency / (g * mps_formula::disciplines::quantum_mechanics::bohr_magneton());
    println!("esr g={g} f={frequency:.2e} Hz B={resonance:.5} T");

    let pump = 1.0e6_f64;
    let relax = 1.0e4_f64;
    println!("optical pumping P={:.4}", pump / (pump + relax));

    let laser = 532.0e-9_f64;
    let nu0 = 1.0e7 / (laser * 1.0e9);
    for shift in [520.0_f64, 1580.0, 2700.0] {
        let stokes = nu0 - shift;
        let anti = nu0 + shift;
        let lambda_s = 1.0e7 / stokes;
        let lambda_a = 1.0e7 / anti;
        let ratio = (anti / stokes).powi(4) * (-H_PLANCK * C * shift * 100.0 / (K_B * 300.0)).exp();
        println!(
            "raman shift={shift:.0} cm-1 stokes={lambda_s:.2} nm anti={lambda_a:.2} nm ratio={ratio:.3e}"
        );
    }
}

fn condensed_matter() {
    let carrier = 1.0e22_f64;
    let current = 1.0e-3_f64;
    let b = 0.5_f64;
    let thickness = 0.1e-3_f64;
    let vh = current * b / (carrier * E_CHARGE * thickness);
    let rh = 1.0 / (carrier * E_CHARGE);
    println!("hall VH={vh:.6} V RH={rh:.4e} m3/C sign=- for electrons");

    let tc = 92.0_f64;
    let gap = 1.764 * K_B * tc / E_CHARGE * 1000.0;
    println!("superconductor Tc={tc:.0} K BCS gap={gap:.3} meV");
    for temperature in [300.0_f64, 100.0, 92.0, 80.0] {
        let fraction = if temperature >= 94.0 {
            1.0
        } else if temperature <= 88.0 {
            0.0
        } else {
            (temperature - 88.0) / 6.0
        };
        println!("superconductor R/Rn at {temperature:.0} K = {fraction:.3}");
    }

    let wavelength = 1.5406e-10_f64;
    let a = 5.64e-10_f64;
    for (h, k, l) in [(1, 1, 1), (2, 0, 0), (2, 2, 0), (3, 1, 1)] {
        let d = a / ((h * h + k * k + l * l) as f64).sqrt();
        let theta = (wavelength / (2.0 * d)).asin();
        println!(
            "xrd ({h}{k}{l}) d={:.4} A 2theta={:.3} deg",
            d * 1.0e10,
            2.0 * theta.to_degrees()
        );
    }

    let work_function = 4.5_f64;
    let kappa = (2.0 * M_ELECTRON * work_function * E_CHARGE).sqrt() / H_BAR;
    let ratio = (-2.0 * kappa * 0.1e-9).exp();
    let afm = 0.1_f64 * 0.1e-9;
    println!(
        "spm kappa={kappa:.4e} 1/m decay={:.4} nm ratio(0.1nm)={ratio:.4} AFM F={afm:.2e} N",
        1.0e9 / (2.0 * kappa)
    );
}

fn nuclear_particle() {
    let energy = 14.4e3 * E_CHARGE;
    let mass = 57.0 * U_ATOMIC;
    let recoil = energy * energy / (2.0 * mass * C * C);
    let lifetime = 141.0e-9_f64;
    let width = H_BAR / lifetime;
    let velocity = width * C / energy;
    println!(
        "mossbauer recoil={:.4} meV width={:.4} neV velocity={:.4} mm/s",
        recoil / E_CHARGE * 1000.0,
        width / E_CHARGE * 1.0e9,
        velocity * 1000.0
    );

    let lambda = 0.1e-9_f64;
    let theta = PI / 2.0;
    let shift = compton_wavelength_shift(theta).expect("finite");
    let scattered = compton_scattered_wavelength(lambda, theta).expect("finite");
    let kinetic = H_PLANCK * C / lambda - H_PLANCK * C / scattered;
    println!(
        "compton dlambda={:.4} pm lambda'={:.4} pm K={:.4} keV",
        shift * 1.0e12,
        scattered * 1.0e12,
        kinetic / E_CHARGE / 1000.0
    );

    let tau = 2.196_981_1e-6_f64;
    let beta = 0.999_f64;
    let gamma = 1.0 / (1.0 - beta * beta).sqrt();
    let lab = gamma * tau;
    let flight = beta * C * lab;
    let altitude = 10_000.0_f64;
    let survival = (-altitude / flight).exp();
    let without = (-altitude / (beta * C * tau)).exp();
    println!(
        "muon gamma={gamma:.4} tau_lab={:.3} us flight={:.3} km survival={survival:.4} no_dilation={without:.3e}",
        lab * 1.0e6,
        flight / 1000.0
    );

    let n = 1.33_f64;
    let beta_threshold = 1.0 / n;
    let gamma_threshold = 1.0 / (1.0 - beta_threshold * beta_threshold).sqrt();
    let electron_threshold = (gamma_threshold - 1.0) * 0.511;
    let muon_threshold = (gamma_threshold - 1.0) * 105.658;
    let angle = (1.0 / (0.99 * n)).acos().to_degrees();
    println!(
        "cherenkov beta_th={beta_threshold:.5} e_th={electron_threshold:.3} MeV mu_th={muon_threshold:.2} MeV theta(0.99)={angle:.2} deg"
    );
}

fn optics_frontier() {
    let lambda = 532.0e-9_f64;
    let angle = 30.0_f64.to_radians();
    let fringe = lambda / (2.0 * (angle / 2.0).sin());
    println!("holography fringe={:.4} um", fringe * 1.0e6);

    let power = 0.1_f64;
    let radius = 0.5e-6_f64;
    let waist = 1.0e-6_f64;
    let medium = 1.33_f64;
    let particle = 1.5_f64;
    let contrast =
        (particle * particle - medium * medium) / (particle * particle + 2.0 * medium * medium);
    let stiffness = 32.0 * contrast * power * radius.powi(3) / (medium * C * waist.powi(4));
    println!("tweezers contrast={contrast:.4} stiffness={stiffness:.4e} N/m");

    let metal = -11.8_f64;
    let prism = 1.5_f64;
    for dielectric in [1.33_f64, 1.0] {
        let eps = dielectric * dielectric;
        let ksp = (metal * eps / (metal + eps)).sqrt();
        let resonance = (ksp / prism).asin().to_degrees();
        println!("spr n={dielectric:.2} ksp={ksp:.4} angle={resonance:.3} deg");
    }
}
