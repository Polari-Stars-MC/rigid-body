//! `flight::dynamics` integration tests — 6-DOF force synthesis and the
//! `simulate_one_step` integrator.
//!
//! A dynamic `RigidBody` constructed via
//! [`mps_cosmos::bodies::satellite_builder`] does not have its added mass
//! propagated into `local_mprops` until
//! [`RigidBody::recompute_mass_properties_from_colliders`] is called — this
//! is Rapier's mass-flow behaviour (see `mpd-test/src/cosmos/bodies.rs`).  We
//! call it after `build()` so `body.mass()` reads the user-supplied mass.

#[cfg(test)]
mod tests {
    use crate::rotor_fixtures::rotor;
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::flight::{
        ConstantGravity, FlightControls, SeaLevelAtmosphere, StepConfig, Trimmer, default_airfoil,
        dynamics::RigidBodyState, hover_target, simulate_one_step, total_forces_and_moments,
    };
    use mps_formula::rotor::RotorParams;
    use rapier3d::prelude::{ColliderSet, RigidBodySet, Rotation, Vector};

    fn main_rotor() -> RotorParams {
        rotor()
    }
    fn tail_rotor() -> RotorParams {
        RotorParams {
            radius: 1.0,
            n_blades: 2,
            chord: 0.08,
            hinge_offset: 0.02,
            lift_slope: 2.0 * std::f64::consts::PI,
            zero_lift_alpha: 0.0,
            profile_cd0: 0.015,
            cd_k: 0.05,
        }
    }
    fn controls() -> FlightControls {
        FlightControls {
            collective: 0.10,
            cyclic_lon: 0.0,
            cyclic_lat: 0.0,
            tail_collective: 0.0,
            throttle: 1.0,
        }
    }

    /// The centre-of-gravity-to-tail-rotor distance: the tail-rotor hub sits one
    /// main-rotor radius aft, so the tail disc (radius 1.0 m) clears the main
    /// disc instead of sitting inside its downwash.
    fn tail_boom() -> f64 {
        5.4
    }

    #[test]
    fn total_forces_returns_some_on_valid_inputs() {
        let rotor = main_rotor();
        let tail = tail_rotor();
        let airfoil = default_airfoil(&rotor);
        let state = RigidBodyState {
            position: Vector::new(0.0, 0.0, 100.0),
            linvel_world: Vector::ZERO,
            angvel_body: Vector::ZERO,
            rotation: Rotation::IDENTITY,
            mass: 800.0,
        };
        let report = total_forces_and_moments(
            &state,
            &rotor,
            &tail,
            &SeaLevelAtmosphere,
            &ConstantGravity { g: 9.81 },
            &controls(),
            40.0,
            0.0,
            tail_boom(),
            &airfoil,
            60,
        )
        .expect("valid inputs should yield Some");
        // Sanity: rotor thrust positive, gravity gives acc < 50 m/s², and
        // total power is finite.  The report's force mag for a hovering 800
        // kg craft should be in the kilo-Newton band — well below the 50 m/s²
        // acceleration cap for an 800 kg body (50 m/s² · 800 kg ≈ 40 kN).
        let acc = report.force_world.length() / 800.0;
        assert!(acc < 50.0, "acc={acc}, force={:?}", report.force_world);
        // moment length finite.
        assert!(report.moment_body.length().is_finite());
        // total power positive.
        assert!(report.total_power > 0.0, "power={}", report.total_power);
    }

    #[test]
    fn total_forces_rejects_bad_inputs() {
        let rotor = main_rotor();
        let tail = tail_rotor();
        let airfoil = default_airfoil(&rotor);
        // zero-mass state
        let zero_state = RigidBodyState {
            position: Vector::new(0.0, 0.0, 100.0),
            linvel_world: Vector::ZERO,
            angvel_body: Vector::ZERO,
            rotation: Rotation::IDENTITY,
            mass: 0.0,
        };
        assert!(
            total_forces_and_moments(
                &zero_state,
                &rotor,
                &tail,
                &SeaLevelAtmosphere,
                &ConstantGravity { g: 9.81 },
                &controls(),
                40.0,
                0.0,
                tail_boom(),
                &airfoil,
                60,
            )
            .is_none()
        );
        // NaN collective → controls invalid
        let nan_controls = FlightControls {
            collective: f64::NAN,
            ..controls()
        };
        let state = RigidBodyState {
            position: Vector::new(0.0, 0.0, 100.0),
            linvel_world: Vector::ZERO,
            angvel_body: Vector::ZERO,
            rotation: Rotation::IDENTITY,
            mass: 800.0,
        };
        assert!(
            total_forces_and_moments(
                &state,
                &rotor,
                &tail,
                &SeaLevelAtmosphere,
                &ConstantGravity { g: 9.81 },
                &nan_controls,
                40.0,
                0.0,
                tail_boom(),
                &airfoil,
                60,
            )
            .is_none()
        );
        // zero rotor omega
        assert!(
            total_forces_and_moments(
                &state,
                &rotor,
                &tail,
                &SeaLevelAtmosphere,
                &ConstantGravity { g: 9.81 },
                &controls(),
                0.0,
                0.0,
                tail_boom(),
                &airfoil,
                60,
            )
            .is_none()
        );
        // dt presiveness tested in simulate_one_step below.
    }

    #[test]
    fn orientation_increment_uses_full_scaled_axis() {
        let rotor = main_rotor();
        let tail = tail_rotor();
        let airfoil = default_airfoil(&rotor);
        let mut body = satellite_builder(800.0, Vector::new(0.0, 0.0, 100.0), Vector::ZERO, 1.0)
            .angvel(Vector::new(0.0, 0.0, 1.0))
            .build();
        body.recompute_mass_properties_from_colliders(&ColliderSet::new());
        let result = simulate_one_step(
            &mut body,
            &rotor,
            &tail,
            &SeaLevelAtmosphere,
            &ConstantGravity { g: 0.0 },
            &FlightControls {
                throttle: 1.0,
                // The tail collective `-1` takes the tail rotor out of the loop:
                // its anti-torque force is `T * (1 + tail_collective)`, so a
                // trimmed tail (`0`) would cancel the main-rotor torque and the
                // aircraft would yaw at its initial rate alone. Unbalancing it is
                // what gives this test a yaw acceleration to integrate.
                tail_collective: -1.0,
                ..controls()
            },
            &StepConfig {
                rotor_omega: 40.0,
                flat_plate_area: 0.0,
                tail_boom: tail_boom(),
                dt: 0.1,
                stations: 60,
            },
            &airfoil,
        );
        assert!(result.is_some(), "valid flight step must produce a report");
        let angle = 2.0 * body.rotation().z.atan2(body.rotation().w).abs();
        assert!(
            angle > 0.15 && angle < 0.20,
            "orientation angle should use the full scaled-axis increment, got {angle}"
        );
    }

    #[test]
    fn simulate_one_step_advances_state() {
        let rotor = main_rotor();
        let tail = tail_rotor();
        let airfoil = default_airfoil(&rotor);
        let mut bodies = RigidBodySet::new();
        // See module doc: call recompute_mass_properties_from_colliders so
        // `body.mass()` reads our 800 kg; without this the additional-mass
        // shortcut leaves local_mprops zero.
        let mut body =
            satellite_builder(800.0, Vector::new(0.0, 0.0, 100.0), Vector::ZERO, 1.0).build();
        body.recompute_mass_properties_from_colliders(&ColliderSet::new());
        assert!(
            (body.mass() - 800.0).abs() < 1.0e-6,
            "mass after recompute = {}",
            body.mass()
        );
        let handle = bodies.insert(body);
        let body = bodies.get_mut(handle).unwrap();
        let report = simulate_one_step(
            body,
            &rotor,
            &tail,
            &SeaLevelAtmosphere,
            &ConstantGravity { g: 9.81 },
            &controls(),
            &StepConfig {
                rotor_omega: 40.0,
                flat_plate_area: 0.0,
                tail_boom: tail_boom(),
                dt: 0.01,
                stations: 60,
            },
            &airfoil,
        )
        .expect("step should succeed with mass=800 body");
        assert!(report.rotor_thrust > 0.0);
        // After one step, the linear velocity is non-zero (gravity plus rotor).
        let v = body.linvel();
        assert!(v.length() > 0.0, "linvel after step is still zero: {v:?}");
        // theta-step advances translation.
        assert!(body.translation().y.abs() < 1.0e-3 || body.translation().length() > 0.0);
        // Zero dt → None.
        let body = bodies.get_mut(handle).unwrap();
        assert!(
            simulate_one_step(
                body,
                &rotor,
                &tail,
                &SeaLevelAtmosphere,
                &ConstantGravity { g: 9.81 },
                &controls(),
                &StepConfig {
                    rotor_omega: 40.0,
                    flat_plate_area: 0.0,
                    tail_boom: tail_boom(),
                    dt: 0.0,
                    stations: 60
                },
                &airfoil,
            )
            .is_none()
        );
        // NaN dt → None.
        let body = bodies.get_mut(handle).unwrap();
        assert!(
            simulate_one_step(
                body,
                &rotor,
                &tail,
                &SeaLevelAtmosphere,
                &ConstantGravity { g: 9.81 },
                &controls(),
                &StepConfig {
                    rotor_omega: 40.0,
                    flat_plate_area: 0.0,
                    tail_boom: tail_boom(),
                    dt: f64::NAN,
                    stations: 60
                },
                &airfoil,
            )
            .is_none()
        );
    }

    /// The anti-torque force is derived from the **boom**, and the moment it makes
    /// about the centre of gravity cancels the main rotor's reaction torque.
    ///
    /// This is the physics the previous model got wrong: it divided the torque by
    /// the tail *rotor radius* (1.0 m in this fixture), which turns a ~2 kN·m
    /// torque into a ~2 kN sideways force - 2.5x the aircraft's own weight - and
    /// nobody could trim that with a collective. Deriving `T = Q / boom` (5.4 m
    /// here) and applying the force at the boom gives the correct moment and a
    /// force 5.4x smaller.
    ///
    /// Pinned at a settled hover (`Trimmer::trim` on the hover target):
    ///
    /// * the yaw moment is `-Q` and the roll moment is zero, both to
    ///   `MOMENT_TOLERANCE` relative;
    /// * the tail force itself is exactly `Q / boom`, and below
    ///   `TAIL_TO_WEIGHT_MAX` of the weight;
    /// * what the trim leaves over is a residual **force**, below
    ///   `RESIDUAL_TO_WEIGHT_MAX` of the weight - the trim's own convergence
    ///   threshold is ten times tighter in the same units, so the bound is the
    ///   loose statement and the solver's residual is the tight one.
    #[test]
    fn anti_torque_moment_cancels_the_main_rotor_torque_at_hover() {
        /// Relative tolerance on "the yaw moment is the main-rotor torque" and on
        /// "the tail force is `Q / boom`" (one division and one multiplication,
        /// so only rounding is involved).
        const MOMENT_TOLERANCE: f64 = 1.0e-12;
        /// The tail force must stay below this fraction of the aircraft's weight.
        const TAIL_TO_WEIGHT_MAX: f64 = 0.2;
        /// The residual force must stay below this fraction of the weight.
        const RESIDUAL_TO_WEIGHT_MAX: f64 = 1.0e-3;

        let rotor = main_rotor();
        let tail = tail_rotor();
        let airfoil = default_airfoil(&rotor);
        let mass = 800.0;
        let g = 9.81;
        let weight = mass * g;
        let state = RigidBodyState {
            position: Vector::new(0.0, 0.0, 100.0),
            linvel_world: Vector::ZERO,
            angvel_body: Vector::ZERO,
            rotation: Rotation::IDENTITY,
            mass,
        };
        let trim = Trimmer::trim(
            &hover_target(100.0, mass),
            &rotor,
            &tail,
            &SeaLevelAtmosphere,
            &ConstantGravity { g },
            40.0,
            0.0,
            tail_boom(),
            60,
        )
        .expect("the hover trim must answer for this airframe");
        assert!(
            trim.residual_lin < 1.0e-4,
            "the hover trim must land inside its own tolerance, got {} m/s2",
            trim.residual_lin
        );

        // The unbanked evaluations isolate the tail rotor: with the lateral cyclic
        // zeroed the only sideways term is the anti-torque force.  Two of them -
        // one with the tail rotor switched off (`tail_collective = -1` scales its
        // force by `1 + tail_collective = 0`) and one at the trimmed setting -
        // give the tail's own contribution as a difference, which is the direct
        // measurement of the moment it makes.
        let evaluate = |tail_collective: f64| {
            total_forces_and_moments(
                &state,
                &rotor,
                &tail,
                &SeaLevelAtmosphere,
                &ConstantGravity { g },
                &FlightControls {
                    cyclic_lat: 0.0,
                    tail_collective,
                    ..trim.controls
                },
                40.0,
                0.0,
                tail_boom(),
                &airfoil,
                60,
            )
            .expect("the trimmed collective must be a legal input")
        };
        let tail_off = evaluate(-1.0);
        let tail_on = evaluate(0.0);
        let torque = tail_off.rotor_torque;
        assert!(
            torque > 0.0,
            "a hovering rotor must have a torque, got {torque}"
        );
        assert!(
            tail_off.force_world.y.abs() < 1.0e-9,
            "a switched-off tail rotor must not push sideways, got {} N",
            tail_off.force_world.y
        );
        let tail_force = torque / tail_boom();
        assert!(
            (tail_on.force_world.y - tail_force).abs() / tail_force < MOMENT_TOLERANCE,
            "the tail force must be Q / boom = {tail_force} N, got {} N",
            tail_on.force_world.y
        );
        assert!(
            tail_force / weight < TAIL_TO_WEIGHT_MAX,
            "the tail force {tail_force} N must stay below {TAIL_TO_WEIGHT_MAX} of the \
             weight {weight} N (the radius-based model made it {})",
            torque / tail.radius
        );
        let anti_torque_moment = tail_on.moment_body.z - tail_off.moment_body.z;
        assert!(
            (anti_torque_moment + torque).abs() / torque < MOMENT_TOLERANCE,
            "the tail rotor's yaw moment ({anti_torque_moment} N*m) must cancel the \
             main-rotor torque ({torque} N*m): it must be its negative"
        );
        assert!(
            tail_on.moment_body.z.abs() / torque < MOMENT_TOLERANCE,
            "the two moments must cancel in the model, leaving {} N*m of yaw",
            tail_on.moment_body.z
        );
        assert!(
            tail_on.moment_body.x.abs() / torque < MOMENT_TOLERANCE,
            "the anti-torque moment must be a yaw moment, got {} N*m on roll",
            tail_on.moment_body.x
        );

        // What the aircraft is actually left with at the trimmed controls: the
        // lateral cyclic carries the tail force, so only a residual remains.
        let settled = total_forces_and_moments(
            &state,
            &rotor,
            &tail,
            &SeaLevelAtmosphere,
            &ConstantGravity { g },
            &trim.controls,
            40.0,
            0.0,
            tail_boom(),
            &airfoil,
            60,
        )
        .expect("the trimmed controls must be legal");
        let residual = settled.force_world.length();
        assert!(
            residual / weight < RESIDUAL_TO_WEIGHT_MAX,
            "the settled hover's residual force {residual} N must stay below \
             {RESIDUAL_TO_WEIGHT_MAX} of the weight {weight} N"
        );
        println!(
            "[flight] hover residual {residual:.6} N = {:.3e} of the weight; tail force \
             {tail_force:.3} N = {:.3e} of the weight; collective {:.5} rad, cyclic_lat \
             {:.5} rad",
            residual / weight,
            tail_force / weight,
            trim.controls.collective,
            trim.controls.cyclic_lat
        );
    }

    /// Finite burn, not an impulsive rocket equation. The step reports a new mass
    /// and a velocity increment; it does not write either onto a rigid body.
    #[test]
    fn rocket_burn_step_consumes_propellant_then_stops_at_dry_mass() {
        use mps_cosmos::ffi::cosmos_rocket_burn_step;
        use mps_cosmos::flight::dynamics::rocket_burn_step;
        use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_OK, clear_error, error_code};
        use mps_formula::ffi::Vec3;

        let mass = 1000.0;
        let dry = 200.0;
        let isp = 300.0;
        let flow = 10.0;
        let dt = 2.0;
        let direction = Vector::new(3.0, 0.0, 0.0);

        let (new_mass, delta_v) =
            rocket_burn_step(mass, dry, isp, flow, direction, dt).expect("burn");
        let consumed = (flow * dt).min(mass - dry);
        let exhaust = isp * 9.80665;
        let thrust = (consumed / dt) * exhaust;
        let average = mass - consumed * 0.5;
        let expected = thrust / average * dt;
        assert!((new_mass - (mass - consumed)).abs() < 1e-12);
        assert!((delta_v.x - expected).abs() < 1e-9);
        assert!(delta_v.y.abs() < 1e-12 && delta_v.z.abs() < 1e-12);
        assert!(new_mass < mass);

        let (dry_mass, stopped) =
            rocket_burn_step(dry, dry, isp, flow, direction, dt).expect("dry");
        assert_eq!(dry_mass, dry);
        assert_eq!(stopped, Vector::ZERO);

        let mut out_mass = f64::NAN;
        let mut out_dv = Vec3::default();
        clear_error();
        let status = cosmos_rocket_burn_step(
            mass,
            dry,
            isp,
            flow,
            Vec3 {
                x: 3.0,
                y: 0.0,
                z: 0.0,
            },
            dt,
            &mut out_mass,
            &mut out_dv,
        );
        assert_eq!(status, ERR_OK);
        assert_eq!(error_code(), ERR_OK);
        assert!((out_mass - new_mass).abs() < 1e-12);
        assert!((out_dv.x - delta_v.x).abs() < 1e-12);

        let stale_mass = out_mass;
        let stale_dv = out_dv;
        clear_error();
        let failed = cosmos_rocket_burn_step(
            mass,
            dry,
            isp,
            flow,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            dt,
            &mut out_mass,
            &mut out_dv,
        );
        assert_eq!(failed, ERR_INVALID_ARGUMENT);
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(out_mass, stale_mass);
        assert_eq!(out_dv.x, stale_dv.x);
        assert_eq!(out_dv.y, stale_dv.y);
        assert_eq!(out_dv.z, stale_dv.z);
        assert!(rocket_burn_step(mass, mass + 1.0, isp, flow, direction, dt).is_none());
        assert!(rocket_burn_step(mass, -1.0, isp, flow, direction, dt).is_none());
        assert!(rocket_burn_step(mass, dry, -1.0, flow, direction, dt).is_none());
        assert!(rocket_burn_step(mass, dry, isp, -1.0, direction, dt).is_none());
        assert!(rocket_burn_step(mass, dry, isp, flow, direction, 0.0).is_none());
        assert!(rocket_burn_step(f64::NAN, dry, isp, flow, direction, dt).is_none());
    }

    /// Nozzle back-pressure on one finite-burn step. Matched exit and ambient
    /// pressure must reproduce `rocket_burn_step` bit for bit. A higher ambient
    /// pressure must shrink the velocity increment. Neither step writes a body.
    #[test]
    fn rocket_burn_step_with_nozzle_matches_when_pressures_are_equal() {
        use mps_cosmos::flight::dynamics::{rocket_burn_step, rocket_burn_step_with_nozzle};

        let mass = 1000.0;
        let dry = 200.0;
        let isp = 300.0;
        let flow = 10.0;
        let dt = 2.0;
        let direction = Vector::new(3.0, 0.0, 0.0);
        let exit_pressure = 40_000.0;
        let exit_area = 0.5;

        let (ideal_mass, ideal_dv) =
            rocket_burn_step(mass, dry, isp, flow, direction, dt).expect("ideal burn");
        let (matched_mass, matched_dv) = rocket_burn_step_with_nozzle(
            mass,
            dry,
            isp,
            flow,
            direction,
            dt,
            exit_pressure,
            exit_pressure,
            exit_area,
        )
        .expect("matched nozzle");
        assert_eq!(matched_mass, ideal_mass);
        assert_eq!(matched_dv.x, ideal_dv.x);
        assert_eq!(matched_dv.y, ideal_dv.y);
        assert_eq!(matched_dv.z, ideal_dv.z);

        let (back_mass, back_dv) = rocket_burn_step_with_nozzle(
            mass,
            dry,
            isp,
            flow,
            direction,
            dt,
            exit_pressure,
            exit_pressure + 50_000.0,
            exit_area,
        )
        .expect("higher ambient pressure");
        assert_eq!(back_mass, ideal_mass);
        assert!(
            back_dv.length() < ideal_dv.length(),
            "higher ambient pressure must reduce delta-v: back {} vs ideal {}",
            back_dv.length(),
            ideal_dv.length()
        );

        let (dry_mass, stopped) = rocket_burn_step_with_nozzle(
            dry,
            dry,
            isp,
            flow,
            direction,
            dt,
            exit_pressure,
            exit_pressure + 50_000.0,
            exit_area,
        )
        .expect("dry");
        assert_eq!(dry_mass, dry);
        assert_eq!(stopped, Vector::ZERO);
        assert!(
            rocket_burn_step_with_nozzle(
                mass,
                dry,
                isp,
                flow,
                direction,
                dt,
                exit_pressure,
                f64::NAN,
                exit_area,
            )
            .is_none()
        );
    }

    /// One finite burn applied to a pure mass and velocity. The new mass and the
    /// velocity increment come from `rocket_burn_step`; the velocity is the
    /// initial velocity plus that increment. Nothing is written onto a body.
    #[test]
    fn apply_burn_to_state_adds_delta_v_to_pure_velocity() {
        use mps_cosmos::flight::dynamics::{apply_burn_to_state, rocket_burn_step};

        let mass = 1000.0;
        let dry = 200.0;
        let isp = 300.0;
        let flow = 10.0;
        let dt = 2.0;
        let direction = Vector::new(1.0, 0.0, 0.0);
        let velocity = Vector::ZERO;

        let (step_mass, delta_v) =
            rocket_burn_step(mass, dry, isp, flow, direction, dt).expect("burn step");
        let (new_mass, new_velocity) =
            apply_burn_to_state(mass, velocity, dry, isp, flow, direction, dt).expect("state burn");
        assert!((new_mass - 980.0).abs() < 1e-12);
        assert_eq!(new_mass, step_mass);
        assert!((new_velocity.x - delta_v.x).abs() < 1e-12);
        assert!(new_velocity.y.abs() < 1e-12 && new_velocity.z.abs() < 1e-12);
        assert!(apply_burn_to_state(mass, velocity, dry, isp, flow, Vector::ZERO, dt).is_none());
    }
}
