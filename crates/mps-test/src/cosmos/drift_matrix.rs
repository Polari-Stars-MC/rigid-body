//! A1: f64 long-run integration drift regression matrix (the data source of docs/evidence/numeric-drift.md).
//!
//! Quantified evidence that "f64 + Kahan is worth having":
//! - pendulum energy conservation (Verlet vs Yoshida4Kahan)
//! - circular-orbit semi-major-axis/eccentricity drift (extracted with kepler elements)
//! - every test prints drift-vs-time data points for the evidence tables to copy.
//!
//! Long runs are marked `#[ignore]`; the evidence reproduction command:
//! `cargo test -p mps-test --lib -- drift_matrix --ignored --nocapture`

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::gravity::{CelestialSource, point_mass_acceleration};
    use mps_cosmos::offset::Offset;
    use mps_cosmos::orbit::elements_of;
    use mps_cosmos::world::{
        CosmosWorld, CosmosWorldConfig, OrbitIntegration, RelativisticCorrection, StepResult,
    };
    use mps_formula::celestial_data::CelestialBody;
    use rapier3d::prelude::Vector;

    /// An adiabatic, spherically symmetric central body (no J2, no atmosphere) -- the reference source of the drift matrix.
    static BENCH_BODY: CelestialBody = CelestialBody {
        name: "bench",
        gm: 3.986_004_418e14, // Earth GM
        equatorial_radius: 6.3781e6,
        flattening: 0.0,
        rotation_rate: 0.0,
        j2: 0.0,
        j3: 0.0,
        j4: 0.0,
        j5: 0.0,
        j6: 0.0,
        max_degree: 0,
        c_coeffs: &[],
        s_coeffs: &[],
        ref_radius: 6.3781e6,
        surface_density: 0.0,
        scale_height: 0.0,
        solar_pressure_constant: 0.0,
    };

    fn config(mode: OrbitIntegration) -> CosmosWorldConfig {
        CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0 / 60.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            central_body: None,
            orbit_integration: mode,
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: RelativisticCorrection::None,
        }
    }

    /// Circular-orbit speed (analytic): v = sqrt(GM / r).
    fn circular_speed(gm: f64, r: f64) -> f64 {
        (gm / r).sqrt()
    }

    /// Pendulum energy: E = 0.5*v^2 - GM/r (per unit mass).
    fn specific_energy(pos: Vector, vel: Vector, gm: f64) -> f64 {
        0.5 * vel.length_squared() - gm / pos.length()
    }

    /// Test 1: pendulum (high-ellipticity orbit, e ~ 0.97) energy drift -- Verlet vs Yoshida4Kahan.
    ///
    /// Initial periapsis r_p = 6.6e6 m (~200 km above the surface), apoapsis r_a = 4.2e8 m
    /// (about the lunar distance). The elliptic orbit sets the periapsis speed with vis-viva.
    #[test]
    #[ignore = "long-running (2×100k steps); run with --ignored for evidence table"]
    fn drift_pendulum_energy_kahan_vs_verlet() {
        let gm = BENCH_BODY.gm;
        let r_p = 6.6e6;
        let r_a = 4.2e8;
        let a = 0.5 * (r_p + r_a);
        // vis-viva: v^2 = GM(2/r - 1/a), departing tangentially at periapsis.
        let v_p = (gm * (2.0 / r_p - 1.0 / a)).sqrt();
        let e0 = specific_energy(Vector::new(r_p, 0.0, 0.0), Vector::new(0.0, v_p, 0.0), gm);

        let steps = 100_000usize;
        let sample_every = 10_000usize;

        let run = |mode: OrbitIntegration| -> Vec<(usize, f64)> {
            let mut world = CosmosWorld::new(config(mode));
            world.add_celestial(CelestialSource::new(&BENCH_BODY, 0));
            let sat = world.insert_body(satellite_builder(
                1000.0,
                Vector::new(r_p, 0.0, 0.0),
                Vector::new(0.0, v_p, 0.0),
                1.0,
            ));
            let mut samples = Vec::new();
            for s in 1..=steps {
                assert!(
                    matches!(world.step(1.0 / 60.0), StepResult::Stepped(_)),
                    "step {s} skipped"
                );
                if s % sample_every == 0 {
                    let st = world.body_state(sat).expect("sat alive");
                    samples.push((s, specific_energy(st.position, st.velocity, gm)));
                }
            }
            samples
        };

        let verlet = run(OrbitIntegration::Verlet);
        let kahan = run(OrbitIntegration::Yoshida4Kahan);

        // relative drift |E(t) - E(0)| / |E(0)|.
        let rel = |samples: &[(usize, f64)]| -> Vec<(usize, f64)> {
            samples
                .iter()
                .map(|&(s, e)| (s, ((e - e0) / e0).abs()))
                .collect()
        };
        let rv = rel(&verlet);
        let rk = rel(&kahan);

        println!("pendulum relative energy drift (|E(t)-E0|/|E0|):");
        println!("steps      verlet        yoshida4+kahan");
        for i in 0..rv.len() {
            println!("{:>8}  {:.3e}  {:.3e}", rv[i].0, rv[i].1, rk[i].1);
        }

        // The Kahan variant must be significantly better than Verlet: at least an order of magnitude less final drift.
        let last_v = rv.last().expect("samples").1;
        let last_k = rk.last().expect("samples").1;
        assert!(
            last_k < last_v * 0.1,
            "yoshida4+kahan drift ({last_k:.3e}) should beat verlet ({last_v:.3e}) by 10x+"
        );
        // Symplectic conservation: the Kahan variant keeps the relative drift over 100k steps below 1e-9.
        assert!(last_k < 1e-9, "kahan drift {last_k:.3e} exceeds 1e-9");
    }

    /// Test 2: circular-orbit semi-major-axis/eccentricity drift (Yoshida4Kahan, extracted with kepler elements).
    #[test]
    #[ignore = "long-running (200k steps); run with --ignored for evidence table"]
    fn drift_circular_orbit_elements_yoshida4_kahan() {
        let gm = BENCH_BODY.gm;
        let r0 = 8.0e6; // ~1.6e6 m above the surface, outside the softening region (epsilon=1 m)
        let v0 = circular_speed(gm, r0);
        let mu = gm;

        let mut world = CosmosWorld::new(config(OrbitIntegration::Yoshida4Kahan));
        world.add_celestial(CelestialSource::new(&BENCH_BODY, 0));
        let sat = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(r0, 0.0, 0.0),
            Vector::new(0.0, v0, 0.0),
            1.0,
        ));

        let steps = 200_000usize;
        let sample_every = 20_000usize;
        println!("circular orbit r0={r0:.0} v0={v0:.3}:");
        println!("steps      a (m)            da/a         e");
        let mut max_da = 0.0f64;
        let mut max_e = 0.0f64;
        for s in 1..=steps {
            assert!(
                matches!(world.step(1.0 / 60.0), StepResult::Stepped(_)),
                "step {s} skipped"
            );
            if s % sample_every == 0 {
                let st = world.body_state(sat).expect("sat alive");
                let Some(el) = elements_of(st, mu) else {
                    panic!("elements extraction failed at step {s}");
                };
                let da = ((el.semi_major_axis - r0) / r0).abs();
                let e = el.eccentricity;
                max_da = max_da.max(da);
                max_e = max_e.max(e);
                println!(
                    "{:>8}  {:>14.3}  {:.3e}  {:.3e}",
                    s, el.semi_major_axis, da, e
                );
            }
        }
        assert!(
            max_da < 1e-9,
            "semi-major-axis drift {max_da:.3e} exceeds 1e-9"
        );
        assert!(
            max_e < 1e-9,
            "eccentricity excitation {max_e:.3e} exceeds 1e-9"
        );
    }

    /// Test 3 (light, not ignored): short-run conservation smoke test -- ensures the infrastructure of the two ignored
    /// tests above (energy extraction, elements extraction) is not broken. 1000-step Verlet circle.
    #[test]
    fn drift_matrix_infrastructure_smoke() {
        let gm = BENCH_BODY.gm;
        let r0 = 8.0e6;
        let v0 = circular_speed(gm, r0);
        let mut world = CosmosWorld::new(config(OrbitIntegration::Verlet));
        world.add_celestial(CelestialSource::new(&BENCH_BODY, 0));
        let sat = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(r0, 0.0, 0.0),
            Vector::new(0.0, v0, 0.0),
            1.0,
        ));
        let e0 = specific_energy(Vector::new(r0, 0.0, 0.0), Vector::new(0.0, v0, 0.0), gm);
        for s in 1..=1000 {
            assert!(
                matches!(world.step(1.0 / 60.0), StepResult::Stepped(_)),
                "step {s}"
            );
        }
        let st = world.body_state(sat).expect("sat alive");
        let e1 = specific_energy(st.position, st.velocity, gm);
        let rel = ((e1 - e0) / e0).abs();
        // 1000-step short Verlet run: within 1e-8 (the long-run assertion over 100k steps lives in the ignored test).
        assert!(rel < 1e-8, "short-run drift {rel:.3e} exceeds 1e-8");
        // Point-mass regression: a one-off analytic comparison.
        let a = point_mass_acceleration(Offset::new(2.0, 0.0, 0.0), gm);
        let expect = gm / 4.0; // GM/r², r=2
        assert!((a.x + expect).abs() < 1e-6 * expect);
    }
}
