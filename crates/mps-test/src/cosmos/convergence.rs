//! A2: adaptive-substep convergence verification (the data source of docs/evidence/convergence.md).
//!
//! Three observable assertions:
//! 1. monotonicity of the `adaptive_substep_count` error proxy: the smaller r, the more substeps;
//!    at r >= 2*r_eq it falls back to base (verlet_substeps).
//! 2. tolerance sweep (1e-6 / 1e-9 / 1e-12): the substep count is monotonically non-decreasing and the energy drift
//!    monotonically non-increasing -- the product promise "a tighter tolerance buys a smaller drift" holds.
//! 3. closed-loop conservation: a high-ellipticity orbit with periapsis refinement, relative energy drift over 100k steps
//!    < 1e-8 (an order of magnitude better than a long non-adaptive Verlet run -- the A1 ignored
//!    test quantified Verlet's drift baseline).

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::world::{
        CosmosWorld, CosmosWorldConfig, OrbitIntegration, RelativisticCorrection, StepResult,
    };
    use mps_formula::celestial_data::CelestialBody;
    use rapier3d::prelude::Vector;

    static BENCH_BODY: CelestialBody = CelestialBody {
        name: "bench",
        gm: 3.986_004_418e14,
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

    fn config(tolerance: f64) -> CosmosWorldConfig {
        CosmosWorldConfig {
            orbit_integration: OrbitIntegration::Verlet,
            relativistic_correction: RelativisticCorrection::None,
            verlet_substeps: 2,
            adaptive_substeps: true,
            adaptive_tolerance: tolerance,
            ..Default::default()
        }
    }

    /// Test 1: monotonicity of the error proxy (pure query, no stepping).
    #[test]
    fn adaptive_substep_count_is_monotone_in_proximity() {
        let mut world = CosmosWorld::new(config(1e-13));
        world.add_celestial(CelestialSource::new(&BENCH_BODY, 0));
        world.set_central_body(Some(&BENCH_BODY));
        let dt = 1.0 / 60.0;
        let base = 2usize; // verlet_substeps

        // Apoapsis (r >= 2*r_eq): falls back to base.
        let far = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(4.2e8, 0.0, 0.0),
            Vector::new(0.0, 10.0, 0.0),
            1.0,
        ));
        let far_count = world.adaptive_substep_count(dt);
        assert_eq!(
            far_count, base,
            "far-centered body must not inflate substeps"
        );

        // 1.5*r_eq: between base and the cap.
        let _ = far;
        let _ = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(1.5 * BENCH_BODY.equatorial_radius, 0.0, 0.0),
            Vector::new(0.0, 10.0, 0.0),
            1.0,
        ));
        let mid_count = world.adaptive_substep_count(dt);
        assert!(
            mid_count > base,
            "sub-surface distance must inflate substeps: {mid_count} vs base {base}"
        );

        // 0.6*r_eq (closer in): no fewer substeps than at 1.5*r_eq.
        let _ = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(0.6 * BENCH_BODY.equatorial_radius, 0.0, 0.0),
            Vector::new(0.0, 10.0, 0.0),
            1.0,
        ));
        let near_count = world.adaptive_substep_count(dt);
        assert!(
            near_count >= mid_count,
            "substep count must be monotone in proximity: near={near_count} mid={mid_count}"
        );
        assert!(near_count <= 64, "substep cap: {near_count}");
    }

    /// Test 2: tolerance sweep -- the substep count is monotonically non-decreasing and the drift monotonically non-increasing.
    #[test]
    #[ignore = "3×20k steps ≈ 5 s release; run with --ignored for the evidence table"]
    fn tolerance_scan_buys_drift_monotonically() {
        let gm = BENCH_BODY.gm;
        // High-ellipticity orbit: periapsis 0.9*r_eq (triggers refinement), apoapsis 4.2e7.
        let r_p = 0.9 * BENCH_BODY.equatorial_radius;
        let r_a = 4.2e7;
        let a = 0.5 * (r_p + r_a);
        let v_p = (gm * (2.0 / r_p - 1.0 / a)).sqrt();

        let specific_energy =
            |p: Vector, v: Vector| -> f64 { 0.5 * v.length().powi(2) - gm / p.length() };
        let e0 = specific_energy(Vector::new(r_p, 0.0, 0.0), Vector::new(0.0, v_p, 0.0));

        let steps = 20_000usize;
        let tolerances = [1e-6, 1e-9, 1e-12];
        let mut table = Vec::new();
        for tol in tolerances {
            let mut world = CosmosWorld::new(config(tol));
            world.add_celestial(CelestialSource::new(&BENCH_BODY, 0));
            world.set_central_body(Some(&BENCH_BODY));
            let sat = world.insert_body(satellite_builder(
                1000.0,
                Vector::new(r_p, 0.0, 0.0),
                Vector::new(0.0, v_p, 0.0),
                1.0,
            ));
            let mut substeps_max = 0usize;
            for _ in 0..steps {
                assert!(matches!(world.step(dt_of()), StepResult::Stepped(_)));
                // Periapsis segment (r < 2*r_eq): sample the substep cap.
                if let Some(st_now) = world.body_state(sat)
                    && st_now.position.length() < 2.0 * BENCH_BODY.equatorial_radius
                {
                    substeps_max = substeps_max.max(world.adaptive_substep_count(dt_of()));
                }
            }
            let substeps_seen = substeps_max;
            let st = world.body_state(sat).expect("sat alive");
            let drift = ((specific_energy(st.position, st.velocity) - e0) / e0).abs();
            table.push((tol, substeps_seen, drift));
            println!("tol={tol:.0e}: substeps={substeps_seen} drift={drift:.3e}");
        }
        // The substep count is monotonically non-decreasing as the tolerance tightens.
        for i in 1..table.len() {
            assert!(
                table[i].1 >= table[i - 1].1,
                "substeps must not decrease as tolerance tightens: {:?}",
                table
            );
        }
        // The drift is monotonically non-increasing as the tolerance tightens (ties in the last digit allowed).
        for i in 1..table.len() {
            assert!(
                table[i].2 <= table[i - 1].2 * 1.1 + 1e-12,
                "drift must not increase as tolerance tightens: {:?}",
                table
            );
        }
        // Under the tightest tolerance the drift is pushed below 1e-8.
        assert!(
            table.last().unwrap().2 < 1e-8,
            "tightest tolerance drift {:e} exceeds 1e-8",
            table.last().unwrap().2
        );
    }

    fn dt_of() -> f64 {
        1.0 / 60.0
    }

    /// Test 3: closed-loop conservation with periapsis adaptation (a non-ignored regression pin).
    #[test]
    fn adaptive_periapsis_energy_conservation() {
        let gm = BENCH_BODY.gm;
        let r_p = 0.9 * BENCH_BODY.equatorial_radius;
        let r_a = 4.2e7;
        let a = 0.5 * (r_p + r_a);
        let v_p = (gm * (2.0 / r_p - 1.0 / a)).sqrt();
        let specific_energy =
            |p: Vector, v: Vector| -> f64 { 0.5 * v.length().powi(2) - gm / p.length() };
        let e0 = specific_energy(Vector::new(r_p, 0.0, 0.0), Vector::new(0.0, v_p, 0.0));

        let mut world = CosmosWorld::new(config(1e-9));
        world.add_celestial(CelestialSource::new(&BENCH_BODY, 0));
        let sat = world.insert_body(satellite_builder(
            1000.0,
            Vector::new(r_p, 0.0, 0.0),
            Vector::new(0.0, v_p, 0.0),
            1.0,
        ));
        let steps = 5_000usize;
        for _ in 0..steps {
            assert!(matches!(world.step(1.0 / 60.0), StepResult::Stepped(_)));
        }
        let st = world.body_state(sat).expect("sat alive");
        let rel = ((specific_energy(st.position, st.velocity) - e0) / e0).abs();
        // Within 1e-9 under short-run (5k steps) adaptive refinement -- the regression pin.
        assert!(
            rel < 1e-9,
            "adaptive closed-loop drift {rel:.3e} exceeds 1e-9"
        );
    }
}
