//! A binary neutron star spiralling together, dumped to CSV for offline rendering,
//! with the pulsar spin-down diagnostics the formula layer computes.
//!
//! Two 1.4 solar-mass neutron stars start on the circular 100 Hz gravitational-wave
//! separation (a = 155.571 km) and follow the same Newtonian + quadrupole-damping
//! inspiral as `black_hole_merger_dump` on the same velocity-Verlet path, cut off
//! at the ISCO (a = 24.808 km, just outside the 24 km contact separation of two
//! 12 km radii). The Doppler column is
//! the pulse-frequency ratio an observer on the +x axis sees from the first star.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example neutron_star_binary_dump`
//! and then `python crates/mps-test/scripts/render_neutron.py`.
//!
//! Output: `target/merge/neutron_star_binary_frames.csv`
//! Header: `t_s,a_km,f_gw_hz,strain,x1_km,y1_km,x2_km,y2_km,v_rel_kms,doppler1`

use std::f64::consts::PI;
use std::fs::File;
use std::io::{BufWriter, Write};

use mps_cosmos::Vector;
use mps_cosmos::bodies::satellite_builder;
use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
use mps_formula::constants::{C, G, M_SUN, PARSEC};
use mps_formula::high_energy_astro::{
    pulsar_characteristic_age, pulsar_spin_down_luminosity, pulsar_surface_b_field,
};
use mps_formula::relativity::{
    chirp_mass, gravitational_redshift, gw_inspiral_time_to_coalescence,
    relativistic_doppler_longitudinal,
};

const F_GW_START: f64 = 100.0;
const DISTANCE_MPC: f64 = 10.0;
const DT: f64 = 2.0e-5;
const DUMP_EVERY: u64 = 250;
const NEUTRON_STAR_RADIUS: f64 = 12_000.0;
const MOMENT_OF_INERTIA: f64 = 1.0e38;

fn print_pulsar(label: &str, period_ms: f64, period_derivative: f64) {
    let age = pulsar_characteristic_age(period_ms, period_derivative).unwrap_or(f64::NAN);
    let luminosity = pulsar_spin_down_luminosity(MOMENT_OF_INERTIA, period_ms, period_derivative)
        .unwrap_or(f64::NAN);
    let field = pulsar_surface_b_field(
        MOMENT_OF_INERTIA,
        NEUTRON_STAR_RADIUS,
        period_ms,
        period_derivative,
    )
    .unwrap_or(f64::NAN);
    println!(
        "{label}: P {period_ms} ms, Pdot {period_derivative:.2e} s/s -> age {age:.3e} yr, \
         Lspindown {luminosity:.3e} W, Bsurface {field:.3e} T"
    );
}

fn main() -> std::io::Result<()> {
    std::fs::create_dir_all("target/merge")?;
    let out_path = std::env::var("NS_CSV")
        .unwrap_or_else(|_| "target/merge/neutron_star_binary_frames.csv".to_string());
    let mut out = BufWriter::new(File::create(&out_path)?);

    let period1_ms = 33.0;
    let period_derivative1 = 4.2e-13;
    let period2_ms = 2.0;
    let period_derivative2 = 1.0e-19;
    println!("pulsar spin-down diagnostics (canonical I = 1e38 kg m^2, R = 12 km):");
    print_pulsar("young pulsar (Crab-like)", period1_ms, period_derivative1);
    print_pulsar(
        "recycled millisecond pulsar",
        period2_ms,
        period_derivative2,
    );

    let m1 = 1.4 * M_SUN;
    let m2 = 1.4 * M_SUN;
    let m_tot = m1 + m2;
    let m_chirp = chirp_mass(m1, m2).expect("positive masses");
    let pi_f = PI * F_GW_START;
    let a0 = (G * m_tot / (pi_f * pi_f)).cbrt();
    let v_rel0 = (G * m_tot / a0).sqrt();
    let r1 = a0 * m2 / m_tot;
    let r2 = a0 * m1 / m_tot;
    let v1 = v_rel0 * m2 / m_tot;
    let v2 = v_rel0 * m1 / m_tot;
    let a_isco = 6.0 * G * m_tot / (C * C);
    let a_stop = a_isco.max(2.0 * NEUTRON_STAR_RADIUS);
    let distance = DISTANCE_MPC * 1.0e6 * PARSEC;

    println!(
        "neutron star radius {:.1} km, chirp mass {:.4} Msun, a0 {:.3} km, a_ISCO {:.3} km, \
         stop {:.3} km, surface redshift {:.5}",
        NEUTRON_STAR_RADIUS / 1.0e3,
        m_chirp / M_SUN,
        a0 / 1.0e3,
        a_isco / 1.0e3,
        a_stop / 1.0e3,
        gravitational_redshift(m1, NEUTRON_STAR_RADIUS, G).unwrap_or(f64::NAN)
    );

    let mut world = CosmosWorld::new(CosmosWorldConfig {
        dt: DT,
        solver_iterations: 8,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        orbit_integration: OrbitIntegration::Verlet,
        verlet_substeps: 1,
        ..Default::default()
    });
    let ns1 = world.insert_body_as_gravity_source(
        satellite_builder(
            m1,
            Vector::new(r1, 0.0, 0.0),
            Vector::new(0.0, v1, 0.0),
            NEUTRON_STAR_RADIUS,
        ),
        m1,
    );
    let ns2 = world.insert_body_as_gravity_source(
        satellite_builder(
            m2,
            Vector::new(-r2, 0.0, 0.0),
            Vector::new(0.0, -v2, 0.0),
            NEUTRON_STAR_RADIUS,
        ),
        m2,
    );

    let t_c_start =
        gw_inspiral_time_to_coalescence(m_chirp, F_GW_START).expect("positive chirp mass and f");
    let f_stop = (G * m_tot / (a_stop * a_stop * a_stop)).sqrt() / PI;
    let t_c_stop = gw_inspiral_time_to_coalescence(m_chirp, f_stop).expect("positive inputs");
    println!(
        "formula t_c(100 Hz) {:.6} s, t_c(stop) {:.6} s, inspiral window {:.6} s, \
         stop frequency {:.3} Hz",
        t_c_start,
        t_c_stop,
        t_c_start - t_c_stop,
        f_stop
    );

    let pulse_frequency = 1.0e3 / period1_ms;
    let mut t = 0.0;
    let mut steps = 0u64;
    writeln!(
        out,
        "t_s,a_km,f_gw_hz,strain,x1_km,y1_km,x2_km,y2_km,v_rel_kms,doppler1"
    )?;
    loop {
        let p1 = world.body_translation(ns1).expect("ns1 exists");
        let p2 = world.body_translation(ns2).expect("ns2 exists");
        let u1 = world.body_linvel(ns1).expect("ns1 exists");
        let u2 = world.body_linvel(ns2).expect("ns2 exists");
        let a = (p1 - p2).length();
        let v_rel = (u1 - u2).length();
        let f_gw = (G * m_tot / (a * a * a)).sqrt() / PI;
        let strain = mps_formula::relativity::gw_strain_amplitude(distance, m_chirp, f_gw)
            .unwrap_or(0.0)
            / (C * C).cbrt();
        let approaching = u1.x > 0.0;
        let doppler = relativistic_doppler_longitudinal(pulse_frequency, u1.x.abs(), approaching)
            .unwrap_or(pulse_frequency)
            / pulse_frequency;
        if steps.is_multiple_of(DUMP_EVERY) || a <= a_stop {
            writeln!(
                out,
                "{t:.6},{:.3},{:.3},{:.6e},{:.3},{:.3},{:.3},{:.3},{:.3},{:.8}",
                a / 1.0e3,
                f_gw,
                strain,
                p1.x / 1.0e3,
                p1.y / 1.0e3,
                p2.x / 1.0e3,
                p2.y / 1.0e3,
                v_rel / 1.0e3,
                doppler
            )?;
        }
        if a <= a_stop {
            break;
        }
        let da_dt = -(64.0 / 5.0) * G.powi(3) * m1 * m2 * m_tot / (C.powi(5) * a.powi(3));
        let damping = da_dt.abs() * DT / (2.0 * a);
        let rel_vel = (u1 - u2) * (1.0 - damping);
        assert!(
            world.set_body_linvel(ns1, rel_vel * (m2 / m_tot)),
            "ns1 velocity was rejected"
        );
        assert!(
            world.set_body_linvel(ns2, rel_vel * (-m1 / m_tot)),
            "ns2 velocity was rejected"
        );
        let _ = world.step(DT);
        t += DT;
        steps += 1;
    }
    out.flush()?;
    println!(
        "wrote {out_path}: {steps} steps, {t:.6} s to stop (formula window {:.6} s)",
        t_c_start - t_c_stop
    );
    Ok(())
}
