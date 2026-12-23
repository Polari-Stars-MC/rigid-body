//! General/applied physics, quantum-foundation and large-facility reference
//! calculations.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example applied_frontier_dump --features core`

use mps_formula::constants::{C, H_BAR, H_PLANCK, K_B, M_ELECTRON};
use std::f64::consts::PI;

const E_CHARGE: f64 = 1.602_176_634e-19;
const U_ATOMIC: f64 = 1.660_539_066_60e-27;
const F_CONST: f64 = 96_485.332_12;
const MU_0: f64 = 1.256_637_062_12e-6;

fn main() {
    general_applied();
    quantum_foundations();
    large_facilities();
}

fn general_applied() {
    let frequency = 100_000.0_f64;
    let inductance = 100.0e-6_f64;
    let capacitance = 1.0 / ((2.0 * PI * frequency).powi(2) * inductance);
    let resistance = 0.628_f64;
    let quality = 2.0 * PI * frequency * inductance / resistance;
    let coupling = 0.1_f64;
    let kq = coupling * quality;
    let efficiency = kq * kq / (1.0 + (1.0 + kq * kq).sqrt()).powi(2);
    println!(
        "wpt f=100 kHz C={:.3} nF Q={:.2} kQ={:.3} eta={:.4}",
        capacitance * 1.0e9,
        quality,
        kq,
        efficiency
    );

    let delta_g = -237.13e3_f64;
    let delta_h = -285.83e3_f64;
    let cell_voltage = -delta_g / (2.0 * F_CONST);
    println!(
        "fuel-cell E={cell_voltage:.4} V efficiency={:.4} P(1A)={cell_voltage:.4} W",
        (-delta_g / delta_h).abs()
    );

    let density = 1.225_f64;
    let diameter = 80.0_f64;
    let area = PI * (diameter / 2.0).powi(2);
    let speed = 12.0_f64;
    let wind_power = 0.5 * density * area * speed.powi(3);
    println!(
        "wind area={area:.1} m2 P_wind={:.3} MW Cp=0.45 P={:.3} MW Betz={:.4}",
        wind_power / 1.0e6,
        0.45 * wind_power / 1.0e6,
        16.0 / 27.0
    );

    println!(
        "lidar pulse 20 ns -> {:.3} m; FMCW 1 GHz -> {:.4} m",
        C * 20.0e-9 / 2.0,
        C / (2.0 * 1.0e9)
    );

    for angle in [0.0_f64, 45.0, 90.0] {
        let resistance = 1000.0 * (1.0 + 0.025 * angle.to_radians().cos().powi(2));
        println!("amr theta={angle:.0} deg R={resistance:.2} ohm");
    }

    let field = 0.5_f64;
    let pole_area = 0.01_f64;
    let gap = 5.0e-3_f64;
    println!(
        "maglev B=0.5 T F={:.2} N NI={:.1} A-turn",
        field * field * pole_area / (2.0 * MU_0),
        field * gap / MU_0
    );

    let power_diopter = 60.0_f64;
    let refractive = 1.336_f64;
    let axial = 0.024_f64;
    let far_point = 1.0 / (power_diopter - refractive / axial);
    println!(
        "eye f_air={:.2} mm f_vitreous={:.2} mm far={:.3} m correction={:.2} D",
        1000.0 / power_diopter,
        1000.0 * refractive / power_diopter,
        far_point,
        -(power_diopter - refractive / axial)
    );

    for (hot, cold) in [(373.0_f64, 300.0), (353.0, 300.0), (473.0, 300.0)] {
        println!(
            "engine Th={hot:.0} K Tc={cold:.0} K eta_Carnot={:.4}",
            1.0 - cold / hot
        );
    }

    for (fps, shutter) in [(1000.0_f64, 1.0 / 4000.0), (10_000.0, 1.0 / 40_000.0)] {
        println!(
            "high-speed fps={fps:.0} blur@10m/s={:.3} mm frame_shift={:.3} mm",
            10.0 * shutter * 1000.0,
            10.0 / fps * 1000.0
        );
    }
}

fn quantum_foundations() {
    let rubidium = 87.0 * U_ATOMIC;
    let wavelength = 780.0e-9_f64;
    let k = 2.0 * PI / wavelength;
    let momentum = H_BAR * k;
    let recoil = momentum * momentum / (2.0 * rubidium);
    println!(
        "recoil-slit Rb87 v={:.3} mm/s Er={:.3e} J f_r={:.3} kHz T_r={:.3e} K",
        momentum / rubidium * 1000.0,
        recoil,
        recoil / H_PLANCK / 1000.0,
        recoil / K_B
    );

    let electron = H_PLANCK / (2.0 * M_ELECTRON * 100.0 * E_CHARGE).sqrt();
    let c60 = 720.0 * U_ATOMIC;
    let sodium = 2000.0 * 23.0 * U_ATOMIC;
    println!(
        "matter-wave e(100eV)={:.4} nm C60(200m/s)={:.4} pm Na2000(100m/s)={:.3} fm",
        electron * 1.0e9,
        H_PLANCK / (c60 * 200.0) * 1.0e12,
        H_PLANCK / (sodium * 100.0) * 1.0e15
    );

    let positronium = 2.0 * M_ELECTRON;
    let ps_energy = 10.0 * E_CHARGE;
    let ps_wavelength = H_PLANCK / (2.0 * positronium * ps_energy).sqrt();
    println!("positronium 10 eV lambda={:.4} nm", ps_wavelength * 1.0e9);

    for acceleration in [1.0e18_f64, 1.0e20] {
        println!(
            "unruh a={acceleration:.0e} m/s2 T={:.4e} K",
            H_BAR * acceleration / (2.0 * PI * C * K_B)
        );
    }
}

fn large_facilities() {
    let edm = 1.0e-26 * E_CHARGE * 1.0e-2;
    let field = 1.0e6_f64;
    println!(
        "aladdin d=1e-26 e cm delta_f={:.3e} Hz delta_E={:.1e} eV",
        2.0 * edm * field / H_PLANCK,
        edm * field / E_CHARGE
    );

    let mass = 130.0 * U_ATOMIC;
    let b_field = 7.0_f64;
    let cyclotron = E_CHARGE * b_field / (2.0 * PI * mass);
    println!(
        "isolde 130Ag B=7 T f_c={:.4} MHz 1keV->{:.4} Hz",
        cyclotron / 1.0e6,
        cyclotron * (1.0e3 / (130.0 * 931.5e6))
    );

    for energy in [1.0_f64, 1000.0] {
        let velocity = (2.0 * energy * E_CHARGE / (1.675e-27)).sqrt();
        println!(
            "ntof L=185 m E={energy:.0} eV t={:.3} ms v={:.3e} m/s",
            185.0 / velocity * 1000.0,
            velocity
        );
    }
}
