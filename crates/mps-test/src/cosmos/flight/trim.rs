//! `flight::trim` — hover trim solver integration tests.

#[cfg(test)]
mod tests {
    use mps_cosmos::flight::{
        ConstantGravity, SeaLevelAtmosphere, Trimmer, hover_target, level_flight_target,
    };
    use mps_formula::rotor::RotorParams;
    use std::f64::consts::PI;

    fn main_rotor() -> RotorParams {
        RotorParams {
            radius: 5.4,
            n_blades: 2,
            chord: 0.20,
            hinge_offset: 0.05,
            lift_slope: 2.0 * PI,
            zero_lift_alpha: 0.0,
            profile_cd0: 0.012,
            cd_k: 0.05,
        }
    }
    fn tail_rotor() -> RotorParams {
        RotorParams {
            radius: 1.0,
            n_blades: 2,
            chord: 0.08,
            hinge_offset: 0.02,
            lift_slope: 2.0 * PI,
            zero_lift_alpha: 0.0,
            profile_cd0: 0.015,
            cd_k: 0.05,
        }
    }
    /// Centre-of-gravity-to-tail-rotor distance: one main-rotor radius aft, so the
    /// tail disc clears the main disc.
    fn tail_boom() -> f64 {
        5.4
    }
    fn atmos() -> SeaLevelAtmosphere {
        SeaLevelAtmosphere
    }
    fn gravity() -> ConstantGravity {
        ConstantGravity { g: 9.81 }
    }

    #[test]
    fn hover_trim_converges() {
        let rotor = main_rotor();
        let tail = tail_rotor();
        // 800 kg UA-class rotorcraft at sea level, hovering.
        let target = hover_target(100.0, 800.0);
        let trim = Trimmer::trim(
            &target,
            &rotor,
            &tail,
            &atmos(),
            &gravity(),
            40.0,
            0.0,
            tail_boom(),
            60,
        )
        .expect("hover trim should converge for an 800 kg craft");
        // The solver's own stop condition, which the hover case now reaches: the
        // anti-torque force follows the boom lever arm, so the only sideways term
        // left is the one the lateral-cyclic unknown cancels. `TOLERANCE_LINEAR`
        // is 1e-4 m/s²; the value is stated here as the promise the solver makes
        // (the old model, dividing the torque by the rotor radius, landed at
        // ~3.4 m/s² and never converged).
        assert!(
            trim.residual_lin.is_finite() && trim.residual_lin < 1.0e-4,
            "hover residual_lin = {} (expected < 1e-4 m/s²)",
            trim.residual_lin
        );
        // Collective should be positive, and the lateral cyclic carries the tail
        // rotor's sideways force - so it must be positive too (the tail pushes
        // along body +y, the thrust has to be tilted the other way).
        assert!(
            trim.controls.collective > 0.0,
            "collective not positive: {:?}",
            trim.controls
        );
        assert!(
            trim.controls.cyclic_lat > 0.0 && trim.controls.cyclic_lat < 0.1,
            "the trimmed lateral cyclic must tilt the thrust against the tail force, got {}",
            trim.controls.cyclic_lat
        );
    }

    #[test]
    fn level_flight_trim_attempt_is_finite_or_graceful_failure() {
        let rotor = main_rotor();
        let tail = tail_rotor();
        // 800 kg, 30 m/s level flight — may or may not converge; check it
        // returns Ok with finite numbers OR an Err, never panics.
        let target = level_flight_target(30.0, 100.0, 800.0);
        let result = Trimmer::trim(
            &target,
            &rotor,
            &tail,
            &atmos(),
            &gravity(),
            40.0,
            0.3,
            tail_boom(),
            60,
        );
        match result {
            Ok(trim) => {
                assert!(trim.controls.collective.is_finite());
                assert!(trim.controls.throttle.is_finite());
                assert!(trim.residual_lin.is_finite());
            }
            Err(_) => { /* allowed — level-flight trim was best-effort */ }
        }
    }

    #[test]
    fn trim_rejects_bad_inputs() {
        let rotor = main_rotor();
        let tail = tail_rotor();
        // Bad mass
        let bad = hover_target(100.0, -1.0);
        assert!(
            Trimmer::trim(
                &bad,
                &rotor,
                &tail,
                &atmos(),
                &gravity(),
                40.0,
                0.0,
                tail_boom(),
                60
            )
            .is_err()
        );
        // Bad rotor
        let mut bad_rotor = rotor;
        bad_rotor.radius = 0.0;
        let t = hover_target(100.0, 800.0);
        assert!(
            Trimmer::trim(
                &t,
                &bad_rotor,
                &tail,
                &atmos(),
                &gravity(),
                40.0,
                0.0,
                tail_boom(),
                60
            )
            .is_err()
        );
        // Bad tail boom: zero, negative and non-finite are all outside the model.
        for boom in [0.0, -5.4, f64::NAN] {
            assert!(
                Trimmer::trim(&t, &rotor, &tail, &atmos(), &gravity(), 40.0, 0.0, boom, 60)
                    .is_err(),
                "tail boom {boom} must be refused"
            );
        }
        // Bad airspeed for level flight
        let zero_speed = level_flight_target(0.0, 100.0, 800.0);
        assert!(
            Trimmer::trim(
                &zero_speed,
                &rotor,
                &tail,
                &atmos(),
                &gravity(),
                40.0,
                0.3,
                tail_boom(),
                60
            )
            .is_err()
        );
    }
}
