#[cfg(test)]
mod tests {
    use mps_formula::ffi::*;
    use mps_formula::integrators::*;

    fn kepler_accel(pos: Vec3) -> Vec3 {
        let r2 = pos.x * pos.x + pos.y * pos.y + pos.z * pos.z;
        let r3 = r2 * r2.sqrt();
        let gm = 3.986004415e14; // Earth GM
        Vec3 {
            x: -gm * pos.x / r3,
            y: -gm * pos.y / r3,
            z: -gm * pos.z / r3,
        }
    }

    #[test]
    fn leapfrog_conserves_energy_better_than_euler() {
        let dt = 60.0; // 1 minute steps
        let steps = 100;

        // Initial LEO orbit
        let mut pos_euler = Vec3 {
            x: 6.778e6,
            y: 0.0,
            z: 0.0,
        };
        let mut vel_euler = Vec3 {
            x: 0.0,
            y: 7.67e3,
            z: 0.0,
        };

        let mut pos_lf = pos_euler;
        let mut vel_lf = vel_euler;

        // Euler (semi-implicit)
        for _ in 0..steps {
            let a = kepler_accel(pos_euler);
            vel_euler.x += a.x * dt;
            vel_euler.y += a.y * dt;
            vel_euler.z += a.z * dt;
            pos_euler.x += vel_euler.x * dt;
            pos_euler.y += vel_euler.y * dt;
            pos_euler.z += vel_euler.z * dt;
        }

        // Leapfrog
        for _ in 0..steps {
            leapfrog_step(&mut pos_lf, &mut vel_lf, dt, kepler_accel);
        }

        let e0 = specific_energy(
            Vec3 {
                x: 6.778e6,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 7.67e3,
                z: 0.0,
            },
            3.986004415e14,
        );
        let e_euler = specific_energy(pos_euler, vel_euler, 3.986004415e14);
        let e_lf = specific_energy(pos_lf, vel_lf, 3.986004415e14);

        let drift_euler = (e_euler - e0).abs() / e0.abs();
        let drift_lf = (e_lf - e0).abs() / e0.abs();

        // Leapfrog should have significantly less energy drift
        assert!(
            drift_lf < drift_euler * 0.5,
            "Leapfrog drift {:.2e} should be < 50% of Euler drift {:.2e}",
            drift_lf,
            drift_euler
        );
    }

    #[test]
    fn yoshida4_conserves_energy_better_than_leapfrog() {
        let dt = 300.0; // 5 minute steps
        let steps = 1000;

        let start = Vec3 {
            x: 6.778e6,
            y: 0.0,
            z: 0.0,
        };
        let v_start = Vec3 {
            x: 0.0,
            y: 7.67e3,
            z: 0.0,
        };

        let mut pos_lf = start;
        let mut vel_lf = v_start;
        let mut pos_y4 = start;
        let mut vel_y4 = v_start;

        let e0 = specific_energy(start, v_start, 3.986004415e14);

        for _ in 0..steps {
            leapfrog_step(&mut pos_lf, &mut vel_lf, dt, kepler_accel);
            yoshida4_step(&mut pos_y4, &mut vel_y4, dt, kepler_accel);
        }

        let e_lf = specific_energy(pos_lf, vel_lf, 3.986004415e14);
        let e_y4 = specific_energy(pos_y4, vel_y4, 3.986004415e14);

        let drift_lf = (e_lf - e0).abs() / e0.abs();
        let drift_y4 = (e_y4 - e0).abs() / e0.abs();

        assert!(
            drift_y4 < drift_lf * 0.1,
            "Yoshida4 drift {:.2e} should be < 10% of Leapfrog drift {:.2e}",
            drift_y4,
            drift_lf
        );
    }

    #[test]
    fn keplerian_elements_circular_orbit() {
        let pos = Vec3 {
            x: 7.0e6,
            y: 0.0,
            z: 0.0,
        };
        let gm = 3.986004415e14;
        let v_circ = (gm / pos.x).sqrt();
        let vel = Vec3 {
            x: 0.0,
            y: v_circ,
            z: 0.0,
        };

        let (a, e, i, _, _, _) = keplerian_elements(pos, vel, gm);

        assert!(
            (a - pos.x).abs() / pos.x < 1e-10,
            "Semi-major axis should equal radius for circular orbit"
        );
        assert!(e < 1e-12, "Eccentricity should be ~0 for circular orbit");
        assert!(
            i.abs() < 1e-12,
            "Inclination should be 0 for equatorial orbit"
        );
    }

    #[test]
    fn post_newtonian_is_small_correction() {
        let pos = Vec3 {
            x: 7.0e6,
            y: 0.0,
            z: 0.0,
        };
        let gm = 3.986004415e14;
        let v_circ = (gm / pos.x).sqrt();
        let vel = Vec3 {
            x: 0.0,
            y: v_circ,
            z: 0.0,
        };

        let a_pn = post_newtonian_full(pos, vel, gm);
        let r2 = pos.x * pos.x;
        let a_newton = gm / r2;

        let pn_mag = (a_pn.x * a_pn.x + a_pn.y * a_pn.y + a_pn.z * a_pn.z).sqrt();
        let ratio = pn_mag / a_newton;

        // Post-Newtonian correction at LEO should be nonzero but very small
        assert!(pn_mag > 0.0, "PN correction should be nonzero");
        assert!(
            ratio < 1e-4,
            "PN ratio {:.2e} should be < 1e-4 at LEO",
            ratio
        );
    }

    #[test]
    fn adaptive_step_size_works() {
        let dt = 1.0;
        let dt_small = adaptive_step_size(dt, 1e-6, 1e-8, 4);
        let dt_large = adaptive_step_size(dt, 1e-10, 1e-8, 4);

        // Large error → smaller step
        assert!(dt_small < dt);
        // Small error → larger step
        assert!(dt_large > dt);
    }

    /// Build a state vector from osculating elements with the textbook
    /// perifocal-to-inertial rotation `Rz(Ω)·Rx(i)·Rz(ω)`.
    ///
    /// The construction is independent of the code under test (it is the
    /// textbook forward map, written out here), so recovering the elements from
    /// it is a real round-trip assertion rather than a tautology.
    fn state_from_elements(
        a: f64,
        e: f64,
        inc: f64,
        raan: f64,
        argp: f64,
        nu: f64,
        gm: f64,
    ) -> (Vec3, Vec3) {
        let p = a * (1.0 - e * e);
        let (snu, cnu) = nu.sin_cos();
        let denom = 1.0 + e * cnu;
        let r_pf = (p * cnu / denom, p * snu / denom, 0.0);
        let sp = (gm / p).sqrt();
        let v_pf = (-sp * snu, sp * (e + cnu), 0.0);

        let (so, co) = raan.sin_cos();
        let (si, ci) = inc.sin_cos();
        let (sw, cw) = argp.sin_cos();

        // R = Rz(Ω) · Rx(i) · Rz(ω), applied to a perifocal vector.
        let rotate = |x: f64, y: f64, z: f64| -> Vec3 {
            // Rz(ω)
            let x1 = cw * x - sw * y;
            let y1 = sw * x + cw * y;
            let z1 = z;
            // Rx(i)
            let x2 = x1;
            let y2 = ci * y1 - si * z1;
            let z2 = si * y1 + ci * z1;
            // Rz(Ω)
            Vec3 {
                x: co * x2 - so * y2,
                y: so * x2 + co * y2,
                z: z2,
            }
        };

        (
            rotate(r_pf.0, r_pf.1, r_pf.2),
            rotate(v_pf.0, v_pf.1, v_pf.2),
        )
    }

    #[test]
    fn keplerian_elements_inclined_orbit_recovers_reference_elements() {
        let gm = 3.986004415e14;
        let (a, e, inc, raan, argp, nu) = (7.0e6, 0.01, 0.9, 1.2, 0.7, 0.4);
        let (pos, vel) = state_from_elements(a, e, inc, raan, argp, nu, gm);

        let (a_got, e_got, inc_got, raan_got, argp_got, nu_got) = keplerian_elements(pos, vel, gm);

        // The regression this test exists for: RAAN used to be computed as
        // `acos(n_vec.x) / n`, where `n_vec.x` is an angular-momentum component
        // in m²/s. `acos` was out of domain for every inclined orbit, so RAAN
        // came back NaN while the C entry point still reported success.
        for (name, value) in [
            ("inclination", inc_got),
            ("RAAN", raan_got),
            ("argument of periapsis", argp_got),
            ("true anomaly", nu_got),
        ] {
            assert!(value.is_finite(), "{name} must be finite, got {value}");
        }
        assert!(
            (0.0..std::f64::consts::TAU).contains(&raan_got),
            "RAAN must lie in [0, 2π), got {raan_got}"
        );

        let tol = 1e-9;
        assert!((a_got - a).abs() / a < tol, "a: got {a_got}, want {a}");
        assert!((e_got - e).abs() < tol, "e: got {e_got}, want {e}");
        assert!((inc_got - inc).abs() < tol, "i: got {inc_got}, want {inc}");
        assert!(
            (raan_got - raan).abs() < tol,
            "RAAN: got {raan_got}, want {raan}"
        );
        assert!(
            (argp_got - argp).abs() < tol,
            "argp: got {argp_got}, want {argp}"
        );
        assert!((nu_got - nu).abs() < tol, "nu: got {nu_got}, want {nu}");
    }

    #[test]
    fn integrator_keplerian_elements_rejects_degenerate_state() {
        use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};

        clear_error();
        let zero = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut out = [0.0_f64; 6];
        let ok = integrator_keplerian_elements(zero, zero, 3.986004415e14, out.as_mut_ptr());

        assert_eq!(ok.0, 0, "a zero state vector must be rejected");
        assert_eq!(
            error_code(),
            ERR_INVALID_ARGUMENT,
            "the rejection must be reported through the error slot"
        );
        assert!(
            out.iter().all(|value| *value == 0.0),
            "a rejected call must not write a partial element set"
        );
    }

    #[test]
    fn post_newtonian_full_reexport_matches_integrator() {
        let pos = Vec3 {
            x: 5.79e10,
            y: 1.0e9,
            z: -2.0e8,
        };
        let vel = Vec3 {
            x: 1.0e3,
            y: 4.7e4,
            z: 2.0e3,
        };
        let gm = 1.32712440018e20;

        let from_mechanics = mps_formula::disciplines::mechanics::post_newtonian_full(pos, vel, gm);
        let from_integrator = post_newtonian_full(pos, vel, gm);

        assert_eq!(from_mechanics.x, from_integrator.x);
        assert_eq!(from_mechanics.y, from_integrator.y);
        assert_eq!(from_mechanics.z, from_integrator.z);
    }

    #[test]
    fn post_newtonian_full_keeps_velocity_term_off_radial() {
        // Mercury-scale orbit: solar GM, r ≈ 5.79e10 m, v ≈ 4.7e4 m/s, with
        // r̂ not parallel to v so the 4 (r̂·v) v term is observable.
        let pos = Vec3 {
            x: 5.79e10,
            y: 0.0,
            z: 0.0,
        };
        let vel = Vec3 {
            x: 1.0e3,
            y: 4.7e4,
            z: 0.0,
        };
        let gm = 1.32712440018e20;

        let accel = post_newtonian_full(pos, vel, gm);
        let r = (pos.x * pos.x + pos.y * pos.y + pos.z * pos.z).sqrt();
        let r_hat = (pos.x / r, pos.y / r, pos.z / r);
        // |a × r̂|: zero when the result is strictly parallel to -r̂, which is
        // what the discarded local copy returned after clamping |bracket|.
        let cross = (accel.y * r_hat.2 - accel.z * r_hat.1)
            .hypot(accel.z * r_hat.0 - accel.x * r_hat.2)
            .hypot(accel.x * r_hat.1 - accel.y * r_hat.0);
        let newton = gm / (r * r);

        assert!(accel.x.abs() > 0.0, "radial component must be present");
        // v²/c² at Mercury is ~2e-8 and the chosen radial velocity is a few
        // percent of the orbital speed, so |a × r̂| / |a_N| lands near 1e-9.
        // 1e-12 stays orders of magnitude above the discarded copy, which was
        // strictly parallel to -r̂ and therefore had a zero cross product.
        assert!(
            cross > newton * 1e-12,
            "tangential component {cross:.3e} must exceed 1e-12 of Newtonian {newton:.3e}"
        );
    }

    #[test]
    fn post_newtonian_1pn_rejects_radius_below_min() {
        use mps_formula::error::{ERR_INVALID_ARGUMENT, clear_error, error_code};

        clear_error();
        let pos = Vec3 {
            x: 1e-9,
            y: 0.0,
            z: 0.0,
        };
        let vel = Vec3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        };
        let accel = post_newtonian_1pn(pos, vel, 1.32712440018e20, 0.0);

        assert_eq!(accel.x, 0.0);
        assert_eq!(accel.y, 0.0);
        assert_eq!(accel.z, 0.0);
        // Previously r < 1.0 returned a zero vector and left the error slot
        // untouched, so a caller could not tell a rejected state from a
        // vanishing correction.
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        clear_error();
    }

    #[test]
    fn integrator_leapfrog_step_reports_acceleration_and_completes_euler_cromer() {
        // A constant acceleration field: the reported "next" acceleration must
        // be the field itself, never the old hard-coded zero.
        let a = Vec3 {
            x: 0.5,
            y: -1.5,
            z: 2.5,
        };
        let dt = 0.01;
        let mut position = Vec3::default();
        let mut velocity = Vec3 {
            x: 1.0,
            y: 2.0,
            z: -3.0,
        };
        let mut accel_next = Vec3 {
            x: 9.0,
            y: 9.0,
            z: 9.0,
        };
        assert_eq!(
            integrator_leapfrog_step(&mut position, &mut velocity, &a, dt, &mut accel_next),
            Bool::TRUE
        );
        assert_eq!(
            (accel_next.x, accel_next.y, accel_next.z),
            (a.x, a.y, a.z),
            "the entry point must report the acceleration it actually used"
        );
        assert!(
            accel_next.x != 0.0 || accel_next.y != 0.0 || accel_next.z != 0.0,
            "a non-zero field must not be reported as zero"
        );

        // Half kick then full drift leaves v0 + a*dt/2 and x0 + (v0 + a*dt/2)*dt.
        let expected_velocity = Vec3 {
            x: 1.0 + 0.5 * a.x * dt,
            y: 2.0 + 0.5 * a.y * dt,
            z: -3.0 + 0.5 * a.z * dt,
        };
        assert!((velocity.x - expected_velocity.x).abs() < 1.0e-15);
        assert!((velocity.y - expected_velocity.y).abs() < 1.0e-15);
        assert!((velocity.z - expected_velocity.z).abs() < 1.0e-15);
        assert!((position.x - expected_velocity.x * dt).abs() < 1.0e-15);
        assert!((position.y - expected_velocity.y * dt).abs() < 1.0e-15);
        assert!((position.z - expected_velocity.z * dt).abs() < 1.0e-15);

        // Completing the second half kick with the reported value is exactly
        // Euler-Cromer: v1 = v0 + a*dt.
        velocity.x += 0.5 * accel_next.x * dt;
        velocity.y += 0.5 * accel_next.y * dt;
        velocity.z += 0.5 * accel_next.z * dt;
        assert!((velocity.x - (1.0 + a.x * dt)).abs() < 1.0e-15);
        assert!((velocity.y - (2.0 + a.y * dt)).abs() < 1.0e-15);
        assert!((velocity.z - (-3.0 + a.z * dt)).abs() < 1.0e-15);
    }

    #[test]
    fn integrator_leapfrog_step_matches_analytic_constant_acceleration() {
        // 1000 Euler-Cromer completions under a constant field integrate
        // x = x0 + v0*t + a*t^2/2 exactly (up to rounding), which is the
        // trajectory the old zero out-parameter could not produce.
        let a = Vec3 {
            x: 0.0,
            y: 0.0,
            z: -3.0,
        };
        let dt = 0.001;
        let steps = 1000;
        let mut position = Vec3::default();
        let mut velocity = Vec3 {
            x: 2.0,
            y: -1.0,
            z: 0.0,
        };
        for _ in 0..steps {
            let mut accel_next = Vec3::default();
            assert_eq!(
                integrator_leapfrog_step(&mut position, &mut velocity, &a, dt, &mut accel_next),
                Bool::TRUE
            );
            velocity.x += 0.5 * accel_next.x * dt;
            velocity.y += 0.5 * accel_next.y * dt;
            velocity.z += 0.5 * accel_next.z * dt;
        }
        let t = steps as f64 * dt;
        assert!((position.x - 2.0 * t).abs() < 1.0e-12);
        assert!((position.y + 1.0 * t).abs() < 1.0e-12);
        assert!((position.z - 0.5 * a.z * t * t).abs() < 1.0e-12);
        assert!((velocity.x - 2.0).abs() < 1.0e-12);
        assert!((velocity.y + 1.0).abs() < 1.0e-12);
        assert!((velocity.z - a.z * t).abs() < 1.0e-12);
    }
}
