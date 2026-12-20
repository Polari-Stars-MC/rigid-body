//! Three equal solar-mass bodies on the classic Chenciner-Montgomery
//! figure-eight orbit, together with a twin whose first x coordinate is shifted
//! by 1e-6 length units, dumped to CSV for offline rendering.
//!
//! Initial conditions in units G = m = 1: positions (+-0.97000436, -+0.24308753)
//! and (0, 0); velocities (-+0.466203685, -+0.43236573) and (0.93240737,
//! 0.86473146). One mass unit is 1 M_sun and one length unit is 0.01 AU, so the
//! time unit is 5022.57 s (1.395 h), the velocity unit is 297.851 km/s and the
//! period is 8.8256 h. The scale is chosen so the engine's 10 s step ceiling
//! resolves the orbit at dt = 5 s. The explicit Verlet path is used for the same
//! reason as in `black_hole_merger_dump`: Yoshida4 holds the other moving n-body
//! sources at their start-of-step poses.
//!
//! Run from the workspace root:
//! `cargo run --release -p mps-test --example three_body_dump`
//! and then `python crates/mps-test/scripts/render_threebody.py`.
//!
//! Output: `target/merge/three_body_frames.csv`
//! Header: `t_s,x1_km,y1_km,x2_km,y2_km,x3_km,y3_km,p1x_km,p1y_km,p2x_km,p2y_km,p3x_km,p3y_km`

use std::fs::File;
use std::io::{BufWriter, Write};

use mps_cosmos::bodies::satellite_builder;
use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
use mps_cosmos::{RigidBodyHandle, Vector};
use mps_formula::constants::{AU, DAY, G, M_SUN};

const LENGTH_UNIT: f64 = AU * 0.01;
const FIGURE_EIGHT_PERIOD: f64 = 6.325_913_98;
const DT: f64 = 5.0;
const PERIODS: f64 = 3.0;
const DUMP_EVERY: u64 = 100;
const PERTURB_UNITS: f64 = 1.0e-6;
const BODY_RADIUS: f64 = 1.0;

fn velocity_unit(time_unit: f64) -> f64 {
    LENGTH_UNIT / time_unit
}

fn build_world(time_unit: f64, x_shift: f64) -> (CosmosWorld, [RigidBodyHandle; 3]) {
    let v_unit = velocity_unit(time_unit);
    let x = [0.970_004_36 + x_shift, -0.970_004_36, 0.0];
    let y = [-0.243_087_53, 0.243_087_53, 0.0];
    let vx = [0.466_203_685, 0.466_203_685, -0.932_407_37];
    let vy = [0.432_365_73, 0.432_365_73, -0.864_731_46];
    let mut world = CosmosWorld::new(CosmosWorldConfig {
        dt: DT,
        solver_iterations: 8,
        ccd_substeps: 0,
        n_body_softening_sq: 0.0,
        orbit_integration: OrbitIntegration::Verlet,
        verlet_substeps: 1,
        ..Default::default()
    });
    let bodies = [0, 1, 2].map(|i| {
        world.insert_body_as_gravity_source(
            satellite_builder(
                M_SUN,
                Vector::new(x[i] * LENGTH_UNIT, y[i] * LENGTH_UNIT, 0.0),
                Vector::new(vx[i] * v_unit, vy[i] * v_unit, 0.0),
                BODY_RADIUS,
            ),
            M_SUN,
        )
    });
    (world, bodies)
}

/// Normalized energy E = sum(1/2 v_i^2) - sum(1/r_ij) and momentum P = sum(v_i),
/// with G = m = 1, positions in length units and velocities in sqrt(G M_sun / L).
fn energy_momentum(
    world: &CosmosWorld,
    bodies: &[RigidBodyHandle; 3],
    v_unit: f64,
) -> (f64, Vector) {
    let pos = bodies.map(|handle| {
        let p = world.body_translation(handle).expect("body exists");
        Vector::new(p.x / LENGTH_UNIT, p.y / LENGTH_UNIT, 0.0)
    });
    let vel = bodies.map(|handle| {
        let v = world.body_linvel(handle).expect("body exists");
        Vector::new(v.x / v_unit, v.y / v_unit, 0.0)
    });
    let mut energy = 0.0;
    let mut momentum = Vector::ZERO;
    for i in 0..3 {
        energy += 0.5 * vel[i].length_squared();
        momentum += vel[i];
        for j in (i + 1)..3 {
            energy -= 1.0 / (pos[i] - pos[j]).length();
        }
    }
    (energy, momentum)
}

/// Positions in length units, for the end-of-run divergence report.
fn positions_units(world: &CosmosWorld, bodies: &[RigidBodyHandle; 3]) -> [(f64, f64); 3] {
    bodies.map(|handle| {
        let p = world.body_translation(handle).expect("body exists");
        (p.x / LENGTH_UNIT, p.y / LENGTH_UNIT)
    })
}

fn main() -> std::io::Result<()> {
    std::fs::create_dir_all("target/merge")?;
    let out_path = std::env::var("TB_CSV")
        .unwrap_or_else(|_| "target/merge/three_body_frames.csv".to_string());
    let mut out = BufWriter::new(File::create(&out_path)?);

    let time_unit = (LENGTH_UNIT * LENGTH_UNIT * LENGTH_UNIT / (G * M_SUN)).sqrt();
    let v_unit = velocity_unit(time_unit);
    let period = FIGURE_EIGHT_PERIOD * time_unit;
    let total_steps = ((PERIODS * period) / DT).ceil() as u64;

    let (mut nominal, bodies_a) = build_world(time_unit, 0.0);
    let (mut shifted, bodies_b) = build_world(time_unit, PERTURB_UNITS);

    let (e0, p0) = energy_momentum(&nominal, &bodies_a, v_unit);
    let (e0_shift, _) = energy_momentum(&shifted, &bodies_b, v_unit);
    println!(
        "length unit {:.0} m, time unit {:.2} s ({:.3} h), velocity unit {:.3} km/s",
        LENGTH_UNIT,
        time_unit,
        time_unit / 3_600.0,
        v_unit / 1.0e3
    );
    println!(
        "period {:.3} s ({:.3} h, {:.3} days), energy {:.12}",
        period,
        period / 3_600.0,
        period / DAY,
        e0
    );
    println!(
        "initial |P| {:.2e} (normalized), perturbed initial energy differs by {:.3e}",
        p0.length(),
        e0_shift - e0
    );

    writeln!(
        out,
        "t_s,x1_km,y1_km,x2_km,y2_km,x3_km,y3_km,p1x_km,p1y_km,p2x_km,p2y_km,p3x_km,p3y_km"
    )?;
    for step in 0..=total_steps {
        if step.is_multiple_of(DUMP_EVERY) || step == total_steps {
            let a = positions_units(&nominal, &bodies_a);
            let b = positions_units(&shifted, &bodies_b);
            writeln!(
                out,
                "{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
                step as f64 * DT,
                a[0].0 * LENGTH_UNIT / 1.0e3,
                a[0].1 * LENGTH_UNIT / 1.0e3,
                a[1].0 * LENGTH_UNIT / 1.0e3,
                a[1].1 * LENGTH_UNIT / 1.0e3,
                a[2].0 * LENGTH_UNIT / 1.0e3,
                a[2].1 * LENGTH_UNIT / 1.0e3,
                b[0].0 * LENGTH_UNIT / 1.0e3,
                b[0].1 * LENGTH_UNIT / 1.0e3,
                b[1].0 * LENGTH_UNIT / 1.0e3,
                b[1].1 * LENGTH_UNIT / 1.0e3,
                b[2].0 * LENGTH_UNIT / 1.0e3,
                b[2].1 * LENGTH_UNIT / 1.0e3
            )?;
        }
        if step == total_steps {
            break;
        }
        let _ = nominal.step(DT);
        let _ = shifted.step(DT);
    }
    out.flush()?;

    let (e1, p1) = energy_momentum(&nominal, &bodies_a, v_unit);
    let (e1_shift, _) = energy_momentum(&shifted, &bodies_b, v_unit);
    let a = positions_units(&nominal, &bodies_a);
    let b = positions_units(&shifted, &bodies_b);
    let divergence = a
        .iter()
        .zip(b.iter())
        .map(|(p, q)| ((p.0 - q.0).powi(2) + (p.1 - q.1).powi(2)).sqrt())
        .fold(0.0_f64, f64::max);
    println!(
        "after {} steps ({:.3} s = {:.3} periods): nominal dE {:.2e}, shifted dE {:.2e}, |P| {:.2e}",
        total_steps,
        total_steps as f64 * DT,
        total_steps as f64 * DT / period,
        e1 - e0,
        e1_shift - e0_shift,
        p1.length()
    );
    println!(
        "final maximum position difference {:.6e} length units = {:.3} km",
        divergence,
        divergence * LENGTH_UNIT / 1.0e3
    );
    println!(
        "wrote {out_path}: {total_steps} steps, {} rows",
        total_steps / DUMP_EVERY + 2
    );
    Ok(())
}
