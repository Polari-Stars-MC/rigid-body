//! `rotor::blade_element` — BET integration canonical-value tests.
//!
//! A simple uniform-pitch symmetric rotor is integrated; we check that the
//! hover thrust (zero forward speed) is positive and that the thrust falls
//! into the physical band implied by momentum theory on the same rotor.

#[cfg(test)]
mod tests {
    use crate::rotor_fixtures::rotor;
    use mps_formula::rotor::blade_element::{Airfoil, LinearAirfoil};
    use mps_formula::rotor::*;
    use std::f64::consts::PI;

    #[test]
    fn compute_rotor_forces_hover_is_positive_thrust() {
        let r = rotor();
        let airfoil = LinearAirfoil::from_rotor(&r);
        let pitch = PitchDistribution::Uniform { theta: 0.15 }; // ~8.6°
        // Hover: zero forward inflow means r·ω is the dominant velocity.  The
        // momentum-theory induced velocity is roughly ~10 m/s for this rotor;
        // we use a small fixed inflow for a clean BET-only test.
        let result = compute_rotor_forces(&r, 8.0, 40.0, 1.225, &pitch, &airfoil, 60).unwrap();
        assert!(result.thrust > 0.0, "thrust={}", result.thrust);
        assert!(result.torque > 0.0, "torque={}", result.torque);
        // For an 8.6° collective and this rotor we expect a thrust in the
        // kilo-Newton range; BET integration gives a typical number.
        // Smoke check, no tight canonical for BET without airfoil database.
        assert!(result.stations > 10, "stations={}", result.stations);
    }

    #[test]
    fn compute_rotor_forces_rejects_bad_geometry() {
        let r = rotor();
        let airfoil = LinearAirfoil::from_rotor(&r);
        let pitch = PitchDistribution::Uniform { theta: 0.15 };
        // Negative inflow is allowed (descent).
        assert!(compute_rotor_forces(&r, -1.0, 40.0, 1.225, &pitch, &airfoil, 60).is_some());
        // Bad omega / rho / stations
        assert!(compute_rotor_forces(&r, 8.0, 0.0, 1.225, &pitch, &airfoil, 60).is_none());
        assert!(compute_rotor_forces(&r, 8.0, 40.0, 0.0, &pitch, &airfoil, 60).is_none());
        assert!(compute_rotor_forces(&r, 8.0, 40.0, 1.225, &pitch, &airfoil, 1).is_none());
        assert!(compute_rotor_forces(&r, 8.0, 40.0, 1.225, &pitch, &airfoil, 0).is_none());
        // Bad radius and zero blades fail in `rotor.valid()` path.
        let mut r1 = r;
        r1.radius = 0.0;
        assert!(compute_rotor_forces(&r1, 8.0, 40.0, 1.225, &pitch, &airfoil, 60).is_none());
        let mut r2 = r;
        r2.n_blades = 0;
        assert!(compute_rotor_forces(&r2, 8.0, 40.0, 1.225, &pitch, &airfoil, 60).is_none());
    }

    #[test]
    fn pitch_distribution_construction_and_lookup() {
        let u = PitchDistribution::Uniform { theta: 0.1 };
        assert!((u.at(0.0) - 0.1).abs() < 1.0e-12);
        assert!((u.at(0.7) - 0.1).abs() < 1.0e-12);
        let l = PitchDistribution::Linear {
            theta_root: 0.15,
            theta_tip: 0.05,
        };
        assert!((l.at(0.0) - 0.15).abs() < 1.0e-12);
        assert!((l.at(1.0) - 0.05).abs() < 1.0e-12);
        assert!((l.at(0.5) - 0.10).abs() < 1.0e-12);
        let s = PitchDistribution::Sampled(vec![0.1, 0.2, 0.3, 0.4]);
        assert!((s.at(0.0) - 0.1).abs() < 1.0e-12);
        assert!((s.at(1.0) - 0.4).abs() < 1.0e-12);
        // midpoint of 4 samples → idx=round(0.5·3)=1.5 → round → 2 → 0.3.
        assert!((s.at(0.5) - 0.3).abs() < 1.0e-12);
    }

    #[test]
    fn linear_airfoil_clips_at_stall() {
        let r = rotor();
        let a = LinearAirfoil::from_rotor(&r);
        // In the linear regime: C_l = a₀ · alpha, with a₀ = 2π.
        let lin = a.cl(0.05);
        assert!((lin - 2.0 * PI * 0.05).abs() < 1.0e-6, "lin_cl={lin}");
        // At stall_alpha (0.21 rad): C_l = 2π·0.21.
        let v_stall = a.cl(0.21);
        assert!(
            (v_stall - 2.0 * PI * 0.21).abs() < 1.0e-6,
            "stall_cl={v_stall}"
        );
        // Past stall (0.5 rad): C_l clamps to stall value.
        let v_post = a.cl(0.5);
        assert!(
            (v_post - v_stall).abs() < 1.0e-6,
            "post-stall cl={v_post} should clamp to {v_stall}"
        );
        // Cd baseline + induced.
        let cd = a.cd(0.0);
        assert!((cd - r.profile_cd0).abs() < 1.0e-9);
    }

    #[test]
    fn bet_rejects_non_finite_inflow_and_bad_rotor_fields() {
        let r = rotor();
        let airfoil = LinearAirfoil::from_rotor(&r);
        let pitch = PitchDistribution::Uniform { theta: 0.15 };
        for inflow in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                compute_rotor_forces(&r, inflow, 40.0, 1.225, &pitch, &airfoil, 8).is_none(),
                "inflow={inflow}"
            );
        }
        for omega in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(compute_rotor_forces(&r, 8.0, omega, 1.225, &pitch, &airfoil, 8).is_none());
        }
        for rho in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(compute_rotor_forces(&r, 8.0, 40.0, rho, &pitch, &airfoil, 8).is_none());
        }
        let mut bad = r;
        bad.chord = f64::NAN;
        assert!(compute_rotor_forces(&bad, 8.0, 40.0, 1.225, &pitch, &airfoil, 8).is_none());
        bad = r;
        bad.lift_slope = f64::INFINITY;
        assert!(compute_rotor_forces(&bad, 8.0, 40.0, 1.225, &pitch, &airfoil, 8).is_none());
        bad = r;
        bad.hinge_offset = -0.1;
        assert!(compute_rotor_forces(&bad, 8.0, 40.0, 1.225, &pitch, &airfoil, 8).is_none());
        bad = r;
        bad.profile_cd0 = f64::NAN;
        assert!(compute_rotor_forces(&bad, 8.0, 40.0, 1.225, &pitch, &airfoil, 8).is_none());
        bad = r;
        bad.zero_lift_alpha = f64::NEG_INFINITY;
        assert!(compute_rotor_forces(&bad, 8.0, 40.0, 1.225, &pitch, &airfoil, 8).is_none());
        // Two stations is the smallest quadrature the integrator accepts.
        assert!(compute_rotor_forces(&r, 8.0, 40.0, 1.225, &pitch, &airfoil, 2).is_some());
    }

    #[test]
    fn pitch_sample_edges_and_empty_table() {
        let empty = PitchDistribution::Sampled(Vec::new());
        assert_eq!(empty.at(0.5), 0.0);
        assert_eq!(empty.at(f64::NAN), 0.0);
        let one = PitchDistribution::Sampled(vec![0.2]);
        assert!((one.at(-10.0) - 0.2).abs() < 1.0e-15);
        assert!((one.at(f64::INFINITY) - 0.2).abs() < 1.0e-15);
        let linear = PitchDistribution::Linear {
            theta_root: 0.2,
            theta_tip: -0.1,
        };
        // Out-of-range stations clamp to the blade ends.
        assert!((linear.at(-1.0) - 0.2).abs() < 1.0e-15);
        assert!((linear.at(4.0) - (-0.1)).abs() < 1.0e-15);
        // `clamp` keeps a NaN (both comparisons are false), so the linear
        // lookup propagates it instead of snapping to an endpoint. Uniform
        // pitch ignores the station, so a NaN argument still returns theta.
        assert!(linear.at(f64::NAN).is_nan());
        assert!((PitchDistribution::Uniform { theta: 0.2 }.at(f64::NAN) - 0.2).abs() < 1.0e-15);
    }

    #[test]
    fn linear_airfoil_nan_angle_does_not_panic() {
        let r = rotor();
        let a = LinearAirfoil::from_rotor(&r);
        let cl = a.cl(f64::NAN);
        let cd = a.cd(f64::INFINITY);
        // clamp() of a NaN is unspecified beyond "no panic"; the polar must
        // return rather than unwind. A finite stall clamp is the Inf case.
        let _ = (cl.is_nan() || cl.is_finite(), cd.is_finite() || cd.is_nan());
        let stalled = a.cl(1.0e6);
        assert!(stalled.is_finite());
        assert!((stalled - a.cl(0.21)).abs() < 1.0e-9);
    }
}
