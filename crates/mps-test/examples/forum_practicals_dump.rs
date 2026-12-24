//! Forum-sourced tabletop experiments and measurement-practice calculations.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example forum_practicals_dump --features core`

use mps_formula::constants::C;
use std::f64::consts::PI;

const E_CHARGE: f64 = 1.602_176_634e-19;
const M_ELECTRON: f64 = 9.109_383_701_5e-31;
const G: f64 = 9.81;

fn main() {
    tabletop();
    measurement_practice();
}

fn tabletop() {
    let distance = 10.0_f64;
    let omega = 1000.0_f64;
    let round_trip = 2.0 * distance / C;
    let deflection = 2.0 * omega * round_trip;
    println!(
        "speed-of-light L=10 m omega=1000 rad/s t={:.2} ns deflection={:.4e} rad lever=1 m shift={:.3} mm",
        round_trip * 1e9,
        deflection,
        deflection * 1000.0
    );

    let grating = 1.0 / (600.0 * 1000.0);
    let lambda = 650.0e-9_f64;
    for order in 1..=2 {
        let sin_theta = order as f64 * lambda / grating;
        println!(
            "laser-pointer grating 600/mm lambda=650 nm m={order} theta={:.2} deg",
            sin_theta.asin().to_degrees()
        );
    }

    let drop = 1.0_f64;
    let impact = (2.0 * G * drop).sqrt();
    let coin = 5.67e-3_f64;
    let stiffness = 1.0e6_f64;
    let contact = PI * (coin / stiffness).sqrt();
    println!(
        "coin h=1 m v={impact:.3} m/s contact={:.3e} s f~{:.1} Hz (mass is not determined by sound alone)",
        contact,
        1.0 / (2.0 * contact)
    );

    let length = 1.0_f64;
    let mass = 0.2_f64;
    let spring = 0.5_f64;
    let omega_sym = (G / length).sqrt();
    let omega_anti = (G / length + 2.0 * spring / mass).sqrt();
    println!(
        "coupled pendulums f1={:.4} Hz f2={:.4} Hz beat={:.3} s",
        omega_sym / (2.0 * PI),
        omega_anti / (2.0 * PI),
        1.0 / ((omega_anti - omega_sym) / (2.0 * PI))
    );

    let ball = 2.7e-3_f64;
    let water = 0.1_f64;
    let fall = 0.5_f64;
    let speed = (2.0 * G * fall).sqrt();
    let rebound =
        ((ball - water) / (ball + water)) * (-speed) + (2.0 * water / (ball + water)) * speed;
    println!(
        "ping-pong fall={fall} m v={speed:.3} m/s water-up rebound={rebound:.3} m/s height={:.3} m",
        rebound * rebound / (2.0 * G)
    );

    let coffee_mass = 0.25_f64;
    let spoon_mass = 0.03_f64;
    let coffee_cp = 4180.0_f64;
    let spoon_cp = 500.0_f64;
    let start = 90.0_f64;
    let ambient = 20.0_f64;
    let spoon_start = 20.0_f64;
    let conductance = 2.0_f64;
    let no_spoon =
        ambient + (start - ambient) * (-conductance * 300.0 / (coffee_mass * coffee_cp)).exp();
    let mixed = (coffee_mass * coffee_cp * start + spoon_mass * spoon_cp * spoon_start)
        / (coffee_mass * coffee_cp + spoon_mass * spoon_cp);
    let with_spoon = ambient
        + (mixed - ambient)
            * (-conductance * 300.0 / (coffee_mass * coffee_cp + spoon_mass * spoon_cp)).exp();
    println!(
        "coffee 300 s no-spoon={no_spoon:.3} C mixed={mixed:.3} C with-spoon={with_spoon:.3} C"
    );
}

fn measurement_practice() {
    for (local, trials) in [(0.01_f64, 100.0_f64), (0.01, 1000.0), (2.87e-7, 100.0)] {
        println!(
            "look-elsewhere p={local:.2e} N={trials:.0} global={:.4e}",
            1.0 - (1.0 - local).powf(trials)
        );
    }

    let values = [10.00_f64, 10.10, 9.95];
    let errors = [0.05_f64, 0.10, 0.03];
    let weights: Vec<f64> = errors.iter().map(|s| 1.0 / (s * s)).collect();
    let mean = values
        .iter()
        .zip(weights.iter())
        .map(|(x, w)| x * w)
        .sum::<f64>()
        / weights.iter().sum::<f64>();
    let uncertainty = 1.0 / weights.iter().sum::<f64>().sqrt();
    println!("weighted mean={mean:.6} +- {uncertainty:.6}");

    let long_signal = 1000.0_f64;
    let long_noise = (1000.0_f64 + 100.0 + 25.0).sqrt();
    let stack_signal = 1000.0_f64;
    let stack_noise = (1000.0_f64 + 100.0 + 2500.0).sqrt();
    println!(
        "image stacking long SNR={:.2} stack100 SNR={:.2}",
        long_signal / long_noise,
        stack_signal / stack_noise
    );

    let frequency = 41.8e9_f64;
    let field = 0.1_f64;
    let effective = E_CHARGE * field / (2.0 * PI * frequency);
    println!(
        "effective mass f=41.8 GHz B=0.1 T m*/me={:.5}",
        effective / M_ELECTRON
    );
}
