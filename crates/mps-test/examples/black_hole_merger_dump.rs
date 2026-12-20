//! Two black holes spiralling together under Newtonian gravity plus a leading-order
//! quadrupole radiation-reaction damping, dumped to CSV for offline rendering.
//!
//! The initial orbit is the circular 20 Hz separation of the binary black hole
//! tutorial: 36 + 29 solar masses, a = 1297.656 km. Every step the relative speed
//! is damped by the fraction the Peters-Mathews circular decay removes over that
//! step, so the engine integrates the inspiral and it is cut off at the ISCO.
//! This is an approximation, not a numerical-relativity waveform. The explicit
//! velocity-Verlet path is used: its two-body orbit matches the tutorial's
//! 1297.656 km / 81534.109 km/s, while Yoshida4 holds the other n-body source at
//! its start-of-step pose and drifts for a pair of moving bodies.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example black_hole_merger_dump`
//! and then `python crates/mps-test/scripts/render_blackhole.py`.
//!
//! Output: `target/merge/black_hole_merger_frames.csv`
//! Header: `t_s,a_km,f_gw_hz,strain,x1_km,y1_km,x2_km,y2_km,v_rel_kms`
//! `strain` is the detector-convention amplitude at 410 Mpc:
//! `gw_strain_amplitude(...) / (c^2)^(1/3)`, as in the tutorial.

use std::f64::consts::PI;
use std::fs::File;
use std::io::{BufWriter, Write};

use mps_cosmos::Vector;
use mps_cosmos::bodies::satellite_builder;
use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
use mps_formula::constants::{C, G, M_SUN, PARSEC};
use mps_formula::relativity::{
    chirp_mass, gw_frequency_derivative, gw_inspiral_time_to_coalescence, gw_strain_amplitude,
};

const F_GW_START: f64 = 20.0;
const DISTANCE_MPC: f64 = 410.0;
const DT: f64 = 1.0e-3;

fn main() -> std::io::Result<()> {
    std::fs::create_dir_all("target/merge")?;
    let out_path = std::env::var("BH_CSV")
        .unwrap_or_else(|_| "target/merge/black_hole_merger_frames.csv".to_string());
    let mut out = BufWriter::new(File::create(&out_path)?);

    let m1 = 36.0 * M_SUN;
    let m2 = 29.0 * M_SUN;
    let m_tot = m1 + m2;
    let m_chirp = chirp_mass(m1, m2).expect("positive masses");
    let pi_f = PI * F_GW_START;
    let a0 = (G * m_tot / (pi_f * pi_f)).cbrt();
    let v_rel0 = (G * m_tot / a0).sqrt();
    let r1 = a0 * m2 / m_tot;
    let r2 = a0 * m1 / m_tot;
    let v1 = v_rel0 * m2 / m_tot;
    let v2 = v_rel0 * m1 / m_tot;
    let radius1 = 2.0 * G * m1 / (C * C);
    let radius2 = 2.0 * G * m2 / (C * C);
    let a_isco = 6.0 * G * m_tot / (C * C);
    let distance = DISTANCE_MPC * 1.0e6 * PARSEC;

    let mut world = CosmosWorld::new(CosmosWorldConfig {
        dt: DT,
        solver_iterations: 8,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        orbit_integration: OrbitIntegration::Verlet,
        verlet_substeps: 1,
        ..Default::default()
    });
    let bh1 = world.insert_body_as_gravity_source(
        satellite_builder(
            m1,
            Vector::new(r1, 0.0, 0.0),
            Vector::new(0.0, v1, 0.0),
            radius1,
        ),
        m1,
    );
    let bh2 = world.insert_body_as_gravity_source(
        satellite_builder(
            m2,
            Vector::new(-r2, 0.0, 0.0),
            Vector::new(0.0, -v2, 0.0),
            radius2,
        ),
        m2,
    );

    let t_c_start =
        gw_inspiral_time_to_coalescence(m_chirp, F_GW_START).expect("positive chirp mass and f");
    let f_isco = (G * m_tot / (a_isco * a_isco * a_isco)).sqrt() / PI;
    let t_c_isco = gw_inspiral_time_to_coalescence(m_chirp, f_isco).expect("positive inputs");
    println!(
        "chirp mass {:.4} Msun, a0 {:.3} km, a_ISCO {:.3} km, f_ISCO {:.3} Hz",
        m_chirp / M_SUN,
        a0 / 1.0e3,
        a_isco / 1.0e3,
        f_isco
    );
    println!(
        "formula t_c(20 Hz) {:.6} s, t_c(ISCO) {:.6} s, inspiral window {:.6} s",
        t_c_start,
        t_c_isco,
        t_c_start - t_c_isco
    );
    println!(
        "df/dt at 20 Hz {:.4} Hz/s",
        gw_frequency_derivative(F_GW_START, m_chirp).expect("positive f and chirp mass")
    );

    let mut t = 0.0;
    let mut steps = 0u64;
    writeln!(
        out,
        "t_s,a_km,f_gw_hz,strain,x1_km,y1_km,x2_km,y2_km,v_rel_kms"
    )?;
    loop {
        let p1 = world.body_translation(bh1).expect("bh1 exists");
        let p2 = world.body_translation(bh2).expect("bh2 exists");
        let u1 = world.body_linvel(bh1).expect("bh1 exists");
        let u2 = world.body_linvel(bh2).expect("bh2 exists");
        let a = (p1 - p2).length();
        let v_rel = (u1 - u2).length();
        let f_gw = (G * m_tot / (a * a * a)).sqrt() / PI;
        let strain = gw_strain_amplitude(distance, m_chirp, f_gw).unwrap_or(0.0) / (C * C).cbrt();
        writeln!(
            out,
            "{t:.6},{:.3},{:.3},{:.6e},{:.3},{:.3},{:.3},{:.3},{:.3}",
            a / 1.0e3,
            f_gw,
            strain,
            p1.x / 1.0e3,
            p1.y / 1.0e3,
            p2.x / 1.0e3,
            p2.y / 1.0e3,
            v_rel / 1.0e3
        )?;
        if a <= a_isco {
            break;
        }
        // Leading-order quadrupole decay of a circular orbit:
        // da/dt = -(64/5) G^3 m1 m2 M / (c^5 a^3).
        let da_dt = -(64.0 / 5.0) * G.powi(3) * m1 * m2 * m_tot / (C.powi(5) * a.powi(3));
        // A relative speed reduction of |da/dt| dt / (2a) removes the same orbital
        // energy over this step; the orbit then spirals in under the engine's
        // Newtonian force.
        let damping = da_dt.abs() * DT / (2.0 * a);
        let rel_vel = (u1 - u2) * (1.0 - damping);
        assert!(
            world.set_body_linvel(bh1, rel_vel * (m2 / m_tot)),
            "bh1 velocity was rejected"
        );
        assert!(
            world.set_body_linvel(bh2, rel_vel * (-m1 / m_tot)),
            "bh2 velocity was rejected"
        );
        let _ = world.step(DT);
        t += DT;
        steps += 1;
    }
    out.flush()?;
    println!(
        "wrote {out_path}: {steps} steps, {t:.6} s to ISCO (formula window {:.6} s)",
        t_c_start - t_c_isco
    );
    Ok(())
}
