// Module-mirror directory for `mps_formula::rotor` — mirrors the layout
// used by `spaceflight/` (`mod.rs` declares the per-domain submodules).
//! `rotor` test mirror — split per-domain like the formula side.

pub mod blade_element;
pub mod momentum;
pub mod performance;
pub mod vortex;

// `mps-formula::trajectory` has no formula-mirror file of its own: the name
// collides with `mps-core::rapier::trajectory`, and `verify_module_mirror`
// therefore skips it (those C entries are exercised under `rapier/`). The
// pure-formula ballistic and glide laws still need NaN / Inf / overflow
// coverage, so they live here rather than as an orphan module.
#[cfg(test)]
mod trajectory_edge {
    use mps_formula::ffi::{
        TrajectoryEnvironment, TrajectoryGlideEnvironment, TrajectoryGlideState, TrajectoryState,
        Vec3,
    };
    use mps_formula::trajectory::{
        compute_forces, compute_glide_report, integrate_glide_step, integrate_step,
    };

    fn v3(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }

    fn ballistic_env() -> TrajectoryEnvironment {
        TrajectoryEnvironment {
            gravity: v3(0.0, -9.81, 0.0),
            flow_velocity: Vec3::default(),
            mass: 2.0,
            reference_area: 0.1,
            density: 1.225,
            drag_coefficient: 0.47,
            lift_coefficient: 0.2,
            lift_direction: v3(0.0, 1.0, 0.0),
        }
    }

    fn ballistic_state() -> TrajectoryState {
        TrajectoryState {
            position: v3(0.0, 10.0, 0.0),
            velocity: v3(20.0, 0.0, 0.0),
        }
    }

    fn glide_env() -> TrajectoryGlideEnvironment {
        TrajectoryGlideEnvironment {
            gravity: 9.80665,
            planet_radius: 6_371_000.0,
            ballistic_coefficient: 2_000.0,
            lift_to_drag: 1.5,
            bank_angle: 0.0,
            reference_density: 1.225,
            scale_height: 7_200.0,
        }
    }

    fn glide_state() -> TrajectoryGlideState {
        TrajectoryGlideState {
            speed: 3_000.0,
            flight_path_angle: -0.05,
            altitude: 40_000.0,
            downrange: 0.0,
        }
    }

    #[test]
    fn vacuum_ballistic_matches_closed_form() {
        let mut env = ballistic_env();
        env.density = 0.0;
        env.lift_coefficient = 0.0;
        let state = ballistic_state();
        let report = compute_forces(&state, &env).expect("vacuum forces");
        assert!((report.gravity_force.y - env.gravity.y * env.mass).abs() < 1.0e-12);
        assert!(report.drag_force.x.abs() < 1.0e-15);
        assert!(report.lift_force.y.abs() < 1.0e-15);
        assert!((report.acceleration.y - env.gravity.y).abs() < 1.0e-12);

        let dt = 0.25;
        let (next, _) = integrate_step(&state, &env, dt).expect("vacuum step");
        let expected_vy = state.velocity.y + env.gravity.y * dt;
        let expected_y = state.position.y + expected_vy * dt;
        assert!((next.velocity.y - expected_vy).abs() < 1.0e-9);
        assert!((next.position.y - expected_y).abs() < 1.0e-9);
        assert!((next.position.x - state.velocity.x * dt).abs() < 1.0e-9);
    }

    #[test]
    fn drag_opposes_relative_flow_and_lift_follows_direction() {
        let mut env = ballistic_env();
        env.flow_velocity = v3(0.0, 0.0, 0.0);
        let report = compute_forces(&ballistic_state(), &env).unwrap();
        // Relative flow is -velocity, so drag points opposite the +x velocity.
        assert!(report.drag_force.x < 0.0);
        let speed = 20.0_f64;
        let q = 0.5 * env.density * speed * speed;
        let expected_drag = q * env.reference_area * env.drag_coefficient;
        assert!((report.drag_force.x.abs() - expected_drag).abs() < 1.0e-9);
        let expected_lift = q * env.reference_area * env.lift_coefficient;
        assert!((report.lift_force.y - expected_lift).abs() < 1.0e-9);
        assert!(report.lift_force.x.abs() < 1.0e-12);
    }

    #[test]
    fn zero_area_or_zero_speed_drops_aero_forces() {
        let mut env = ballistic_env();
        env.reference_area = 0.0;
        let report = compute_forces(&ballistic_state(), &env).unwrap();
        assert!(report.drag_force.x.abs() < 1.0e-15);
        assert!(report.lift_force.y.abs() < 1.0e-15);

        let mut still = ballistic_state();
        still.velocity = Vec3::default();
        let report = compute_forces(&still, &ballistic_env()).unwrap();
        assert!(report.drag_force.x.abs() < 1.0e-15);
        assert!((report.acceleration.y - ballistic_env().gravity.y).abs() < 1.0e-12);
    }

    #[test]
    fn unnormalized_lift_direction_is_normalized() {
        let mut env = ballistic_env();
        env.lift_direction = v3(0.0, 4.0, 0.0);
        let unit = compute_forces(&ballistic_state(), &ballistic_env()).unwrap();
        let scaled = compute_forces(&ballistic_state(), &env).unwrap();
        assert!((scaled.lift_force.y - unit.lift_force.y).abs() < 1.0e-9);
    }

    #[test]
    fn ballistic_rejects_non_finite_and_illegal_scalars() {
        let state = ballistic_state();
        let base = ballistic_env();

        let mut nan_pos = state;
        nan_pos.position.x = f64::NAN;
        assert!(compute_forces(&nan_pos, &base).is_none());
        let mut inf_vel = state;
        inf_vel.velocity.z = f64::INFINITY;
        assert!(compute_forces(&inf_vel, &base).is_none());
        let mut neg_inf = state;
        neg_inf.position.y = f64::NEG_INFINITY;
        assert!(integrate_step(&neg_inf, &base, 0.1).is_none());

        for mass in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut env = base;
            env.mass = mass;
            assert!(compute_forces(&state, &env).is_none(), "mass={mass}");
        }
        for area in [-1.0e-12, f64::NAN, f64::NEG_INFINITY] {
            let mut env = base;
            env.reference_area = area;
            assert!(compute_forces(&state, &env).is_none(), "area={area}");
        }
        for density in [-0.1, f64::NAN] {
            let mut env = base;
            env.density = density;
            assert!(compute_forces(&state, &env).is_none(), "density={density}");
        }
        let mut env = base;
        env.drag_coefficient = f64::INFINITY;
        assert!(compute_forces(&state, &env).is_none());
        env = base;
        env.lift_coefficient = -0.01;
        assert!(compute_forces(&state, &env).is_none());
        env = base;
        env.gravity.y = f64::NAN;
        assert!(compute_forces(&state, &env).is_none());
        env = base;
        env.flow_velocity.x = f64::INFINITY;
        assert!(compute_forces(&state, &env).is_none());
        env = base;
        env.lift_direction.z = f64::NAN;
        assert!(compute_forces(&state, &env).is_none());
    }

    #[test]
    fn ballistic_step_rejects_non_positive_and_oversized_dt() {
        let state = ballistic_state();
        let env = ballistic_env();
        for dt in [
            0.0,
            -1.0e-9,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            10.0 + 1.0e-12,
        ] {
            assert!(integrate_step(&state, &env, dt).is_none(), "dt={dt}");
        }
        // The documented cap is inclusive of 10 s.
        assert!(integrate_step(&state, &env, 10.0).is_some());
    }

    #[test]
    fn huge_but_finite_state_does_not_panic() {
        let mut state = ballistic_state();
        state.position = v3(1.0e300, -1.0e300, 0.0);
        state.velocity = v3(1.0e200, 0.0, 0.0);
        let stepped = integrate_step(&state, &ballistic_env(), 1.0e-3);
        // Overflow to Inf is allowed; a panic or a Some of a NaN position is not
        // what this guard is about — the call must return rather than unwind.
        if let Some((next, report)) = stepped {
            let _ = (
                next.position.x.is_finite(),
                report.acceleration.y.is_finite(),
            );
        }
    }

    #[test]
    fn glide_vacuum_derivatives_match_point_mass() {
        let mut env = glide_env();
        env.reference_density = 0.0;
        let state = glide_state();
        let report = compute_glide_report(&state, &env).unwrap();
        assert!(report.density.abs() < 1.0e-18);
        assert!(report.drag_acceleration.abs() < 1.0e-18);
        assert!(report.lift_acceleration.abs() < 1.0e-18);
        let radius = env.planet_radius + state.altitude;
        let g = env.gravity * env.planet_radius * env.planet_radius / (radius * radius);
        let expected_speed_dot = -g * state.flight_path_angle.sin();
        assert!((report.speed_dot - expected_speed_dot).abs() < 1.0e-9);
        assert!((report.altitude_dot - state.speed * state.flight_path_angle.sin()).abs() < 1.0e-6);
    }

    #[test]
    fn glide_density_follows_scale_height() {
        let env = glide_env();
        let state = glide_state();
        let report = compute_glide_report(&state, &env).unwrap();
        let expected = env.reference_density * (-state.altitude / env.scale_height).exp();
        assert!((report.density - expected).abs() / expected < 1.0e-12);
        assert!(report.drag_acceleration > 0.0);
        assert!(
            (report.lift_acceleration - report.drag_acceleration * env.lift_to_drag).abs() < 1.0e-9
        );
        // Descending: altitude rate is negative, downrange rate is positive.
        assert!(report.altitude_dot < 0.0);
        assert!(report.downrange_dot > 0.0);
    }

    #[test]
    fn negative_altitude_uses_surface_density() {
        let mut state = glide_state();
        state.altitude = -500.0;
        let report = compute_glide_report(&state, &glide_env()).unwrap();
        assert!((report.density - glide_env().reference_density).abs() < 1.0e-12);
    }

    #[test]
    fn glide_rejects_non_finite_and_illegal_inputs() {
        let state = glide_state();
        let env = glide_env();
        for speed in [-1.0, f64::NAN, f64::INFINITY] {
            let mut bad = state;
            bad.speed = speed;
            assert!(compute_glide_report(&bad, &env).is_none(), "speed={speed}");
        }
        let mut bad = state;
        bad.flight_path_angle = f64::NAN;
        assert!(compute_glide_report(&bad, &env).is_none());
        bad = state;
        bad.altitude = f64::INFINITY;
        assert!(integrate_glide_step(&bad, &env, 0.1).is_none());
        bad = state;
        bad.downrange = f64::NEG_INFINITY;
        assert!(compute_glide_report(&bad, &env).is_none());

        for gravity in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut e = env;
            e.gravity = gravity;
            assert!(compute_glide_report(&state, &e).is_none(), "g={gravity}");
        }
        for radius in [0.0, -1.0, f64::NAN] {
            let mut e = env;
            e.planet_radius = radius;
            assert!(compute_glide_report(&state, &e).is_none(), "R={radius}");
        }
        let mut e = env;
        e.ballistic_coefficient = 0.0;
        assert!(compute_glide_report(&state, &e).is_none());
        e = env;
        e.lift_to_drag = -0.1;
        assert!(compute_glide_report(&state, &e).is_none());
        e = env;
        e.bank_angle = f64::NAN;
        assert!(compute_glide_report(&state, &e).is_none());
        e = env;
        e.reference_density = f64::NEG_INFINITY;
        assert!(compute_glide_report(&state, &e).is_none());
        e = env;
        e.scale_height = 0.0;
        assert!(compute_glide_report(&state, &e).is_none());
    }

    #[test]
    fn glide_step_rejects_bad_dt_and_accepts_the_cap() {
        let state = glide_state();
        let env = glide_env();
        for dt in [0.0, -0.5, f64::NAN, f64::INFINITY, 10.0 + 1.0e-9] {
            assert!(integrate_glide_step(&state, &env, dt).is_none(), "dt={dt}");
        }
        let (next, _) = integrate_glide_step(&state, &env, 10.0).unwrap();
        assert!(next.speed.is_finite() && next.speed >= 0.0);
        assert!(next.downrange.is_finite());
        assert!(next.altitude.is_finite());
    }

    #[test]
    fn glide_speed_is_clamped_at_zero() {
        let mut state = glide_state();
        state.speed = 0.0;
        state.flight_path_angle = -std::f64::consts::FRAC_PI_2;
        let (next, _) = integrate_glide_step(&state, &glide_env(), 1.0).unwrap();
        assert!(next.speed >= 0.0);
        assert!(next.speed.is_finite());
    }

    #[test]
    fn buried_altitude_below_planet_center_is_rejected() {
        let mut state = glide_state();
        state.altitude = -glide_env().planet_radius - 1.0;
        assert!(compute_glide_report(&state, &glide_env()).is_none());
    }
}
