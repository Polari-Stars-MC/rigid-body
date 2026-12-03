//! C1: long-run orbit benchmarks (the data source of the table in docs/evidence/numeric-drift.md).
//!
//! Three 1M-step-scale long runs (`#[ignore]`, reproduced in release):
//! 1. L4 stability: a test particle at the Sun-Earth triangular libration point over 1M steps (dt=30 s ~ 0.95 year)
//!    keeps its angular separation from the Earth within 60 deg +/- 5 deg -- pinned jointly by n-body symmetry and the
//!    symplectic integrator's long-term energy conservation.
//! 2. Moon-like orbit: a lunar satellite at a = 5x the Moon's radius over 1M steps (dt=30 s ~ 200+ revolutions); the element
//!    drift |da|/a has a hard upper bound.
//! 3. Plummer epsilon sweep: near-field softening epsilon in {1, 1e3, 1e5}; in a penetration scenario the acceleration stays
//!    continuous and bounded (the joint A1/C1 quantification of "softening replaces the 1 m hard cutoff").
//!
//! Reproduction: `cargo test -p mps-test --release --lib -- long_orbit --ignored --nocapture`

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::gravity::CelestialSource;
    use mps_cosmos::offset::Offset;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult};
    use mps_formula::celestial_data::{EARTH, MOON, SUN};
    use rapier3d::prelude::Vector;

    fn config(substeps: u32) -> CosmosWorldConfig {
        CosmosWorldConfig {
            orbit_integration: OrbitIntegration::Yoshida4Kahan,
            verlet_substeps: substeps,
            ..Default::default()
        }
    }

    /// Benchmark 1: L4 stability.
    #[test]
    #[ignore = "1M steps long-running; run with --ignored for evidence"]
    fn l4_triangle_remains_stable_over_1m_steps() {
        let mut world = CosmosWorld::new(config(1));
        world.add_celestial(CelestialSource::new(&SUN, 0));
        world.set_central_body(Some(&SUN));

        // Earth: placed on a circular orbit (r = 1 AU) as an n-body source (realistic mass).
        let au = 1.496e11;
        let v_earth = (SUN.gm / au).sqrt();
        let earth_mass = 5.972e24;
        let earth = world.insert_body(satellite_builder(
            earth_mass,
            Vector::new(au, 0.0, 0.0),
            Vector::new(0.0, v_earth, 0.0),
            EARTH.equatorial_radius,
        ));
        world.add_n_body(earth, earth_mass);

        // The L4 test particle: 60 deg ahead of the Earth, same angular rate.
        let theta = 60f64.to_radians();
        let l4 = Vector::new(au * theta.cos(), au * theta.sin(), 0.0);
        let omega = v_earth / au;
        let v_l4 = Vector::new(-omega * l4.y, omega * l4.x, 0.0);
        let probe = world.insert_body(satellite_builder(1000.0, l4, v_l4, 1.0));

        let dt = 30.0; // world_step cap, 30 s (MAX_STEP_DT)
        let steps = 1_000_000usize;
        let sample_every = 100_000usize;
        for s in 1..=steps {
            assert!(
                matches!(
                    world.step(dt),
                    StepResult::Stepped(_) | StepResult::Substepped { .. }
                ),
                "step {s} skipped"
            );
            if s % sample_every == 0 {
                let pe = world.body_state(earth).expect("earth");
                let pp = world.body_state(probe).expect("probe");
                // Angular separation (the L4 contract: the probe-Earth angle about the Sun stays at 60 deg; take the difference
                // of the two absolute angles and wrap it into (-180, 180] -- in the world frame the rel vector itself rotates
                // with the orbit, and the difference wraps past +/-180).
                let ae = pe.position.y.atan2(pe.position.x).to_degrees();
                let ap = pp.position.y.atan2(pp.position.x).to_degrees();
                let mut ang = (ap - ae) % 360.0;
                if ang > 180.0 {
                    ang -= 360.0;
                } else if ang <= -180.0 {
                    ang += 360.0;
                }
                let dist = (pp.position - pe.position).length();
                println!("step {s:>7}: L4 angle-sep={ang:6.2}  dist={dist:.4e} m");
                assert!(
                    (ang - 60.0).abs() < 5.0,
                    "L4 libration beyond +/-5 deg at step {s}: {ang:.2}"
                );
            }
        }
        let pe = world.body_state(earth).expect("earth");
        let pp = world.body_state(probe).expect("probe");
        let ae = pe.position.y.atan2(pe.position.x).to_degrees();
        let ap = pp.position.y.atan2(pp.position.x).to_degrees();
        println!("final L4 angle-sep: {:.3} deg", ap - ae);
    }

    /// Benchmark 2: element drift over 1M steps of a Moon-like orbit.
    #[test]
    #[ignore = "1M steps long-running; run with --ignored for evidence"]
    fn lunar_orbit_elements_drift_over_1m_steps() {
        let mut world = CosmosWorld::new(config(1));
        world.add_celestial(CelestialSource::new(&MOON, 0));
        world.set_central_body(Some(&MOON));

        // Lunar circular orbit: a = 5x the Moon's radius, a low lunar orbit that avoids the deformation region.
        let a0 = 5.0 * MOON.equatorial_radius;
        let v0 = (MOON.gm / a0).sqrt();
        let sat = world.insert_body(satellite_builder(
            500.0,
            Vector::new(a0, 0.0, 0.0),
            Vector::new(0.0, v0, 0.0),
            1.0,
        ));

        let dt = 30.0;
        let steps = 1_000_000usize; // ~ 2.9 years ~ 200+ revolutions (period ~38 h)
        let sample_every = 100_000usize;
        let mut max_da = 0.0f64;
        for s in 1..=steps {
            assert!(
                matches!(
                    world.step(dt),
                    StepResult::Stepped(_) | StepResult::Substepped { .. }
                ),
                "step {s} skipped"
            );
            if s % sample_every == 0 {
                let st = world.body_state(sat).expect("sat");
                let r = st.position.length();
                let v2 = st.velocity.length_squared();
                let energy = 0.5 * v2 - MOON.gm / r;
                let a = -0.5 * MOON.gm / energy;
                let da = ((a - a0) / a0).abs();
                max_da = max_da.max(da);
                println!("step {s:>7}: a={a:.3e}  da/a={da:.3e}");
            }
        }
        assert!(
            max_da < 1e-8,
            "lunar orbit a-drift {max_da:.3e} exceeds 1e-8 over 1M steps (Yoshida4Kahan)"
        );
    }

    /// Benchmark 3: Plummer epsilon sweep -- the acceleration stays continuous and bounded under penetration.
    #[test]
    #[ignore = "epsilon-response table; run with --ignored for evidence"]
    fn plummer_softening_response_is_continuous_and_bounded() {
        use mps_cosmos::gravity::point_mass_acceleration_with_softening;

        // r/eps in {0.1, 1, 100}: inside the softening core / at the boundary / far field (Plummer far-field convergence is
        // O(1.5*eps^2/r^2): the deviation is ~1.5% at 10eps and ~0.015% at 100eps -- the assertion pins 100eps).
        let epsilons = [1.0, 1e3, 1e5];
        let gm = EARTH.gm;
        println!("eps      r      |a|           ratio(|a|/a_point)");
        for eps in epsilons {
            for frac in [0.1, 1.0, 100.0] {
                let r = eps * frac;
                let a_soft =
                    point_mass_acceleration_with_softening(Offset::new(r, 0.0, 0.0), gm, eps * eps)
                        .length();
                let a_point = gm / (r * r);
                let ratio = a_soft / a_point;
                println!("{eps:.0e}  {r:.3e}  {a_soft:.4e}  {ratio:.4}");
                // Inside the core (r<eps) softening strongly weakens the singularity: |a| is bounded (< the point-mass value).
                assert!(a_soft <= a_point * (1.0 + 1e-12));
                // Far field (r>=100eps) should return to point mass (ratio > 0.999).
                if frac >= 100.0 {
                    assert!(ratio > 0.999, "far field must converge to point mass");
                }
                // Inside the core (r<eps) it should be suppressed: the ratio < the point-mass divergence, bounded.
                if frac < 1.0 {
                    assert!(a_soft.is_finite() && a_soft > 0.0);
                }
            }
        }
    }
}
