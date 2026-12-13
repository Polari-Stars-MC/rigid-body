//! `flight::controller` tests — the C ABI surface of the flight layer.
//!
//! `flight/dynamics.rs` (the test mirror of the same-named source module) already
//! pins the physics: force synthesis, one-step integration, orientation. What it
//! cannot pin is the *stateful handle* a C host drives — create / set controls /
//! evaluate / step / trim / dispose — and the two lifecycle rules that only exist
//! at this level:
//!
//! 1. a controller is bound to a rigid body, so removing that body must take the
//!    controller with it ([`cosmos_world_remove_body`]; the body-removal tests in
//!    `cosmos/world.rs` cover the rest of that teardown);
//! 2. disposing a controller must stop it from moving the body at all.
//!
//! Everything here goes through the **C entries**, not the Rust methods: the point
//! is the published surface (status codes, out-structs, validation), while the
//! numbers it produces are already covered by the physics mirror.
//!
//! # The analytic references, and what is deliberately not tested
//!
//! This layer models a **rotorcraft**: blade-element rotor forces, a
//! momentum-theory induced velocity, a fixed atmosphere, a fixed gravity. It has
//! no propellant tank, no exhaust velocity and no mass flow, so there is no
//! rocket-equation delta-v to compare against — the Tsiolkovsky equation lives in
//! `mps_formula::spaceflight` and no `crate::flight` code consumes it. The three
//! analytic references that *do* exist are used here:
//!
//! - **momentum theory**: the induced velocity the report carries satisfies
//!   `T_guess = 2·ρ·A·v_i²`, which is exactly how the model derives it;
//! - **Newton's second law**: `force = mass · acceleration` per component, and the
//!   vertical force is exactly `rotor_thrust − m·g` (no other term contributes a
//!   `z` component at zero attitude);
//! - **impulse–momentum**: the velocity change over a run is the accumulated
//!   `a·dt` of the per-step accelerations (`evaluate` is called separately from
//!   the step that integrates it, so this is a cross-check of the two entries, not
//!   a restatement of one).
//!
//! The propellant assertion is the honest inverse of the requirement: mass must not
//! change, because nothing in this layer burns it.

#[cfg(test)]
mod tests {
    use mps_cosmos::CosmosWorld;
    use mps_cosmos::ffi::{
        CosmosFlightConfig, CosmosFlightControls, CosmosFlightReport, CosmosFlightTrim,
        CosmosRotorParams, cosmos_body_linvel_out, cosmos_body_mass,
        cosmos_flight_clear_principal_inertia, cosmos_flight_controller_create,
        cosmos_flight_controller_destroy, cosmos_flight_controller_exists,
        cosmos_flight_controls_out, cosmos_flight_evaluate, cosmos_flight_principal_inertia_out,
        cosmos_flight_set_controls, cosmos_flight_set_principal_inertia, cosmos_flight_step,
        cosmos_flight_trim_hover, cosmos_flight_trim_level, cosmos_satellite_builder,
        cosmos_world_body_count, cosmos_world_create, cosmos_world_destroy,
        cosmos_world_insert_body, cosmos_world_remove_body,
    };
    use mps_cosmos::flight::{
        ConstantAtmosphere, ConstantGravity, FlightControls, RigidBodyState, TrimControls, Trimmer,
        airframe_principal_inertia, default_airfoil, level_flight_target, total_forces_and_moments,
        trim_converged, trim_residual,
    };
    use mps_formula::error::error_code;
    use mps_formula::ffi::Vec3;
    use mps_formula::rotor::RotorParams;
    use rapier3d::prelude::{Rotation, Vector};

    /// The main rotor of the shared fixture (`crate::rotor_fixtures::rotor`), as C sees it.
    fn main_rotor() -> CosmosRotorParams {
        let rotor = crate::rotor_fixtures::rotor();
        CosmosRotorParams {
            radius: rotor.radius,
            n_blades: rotor.n_blades,
            chord: rotor.chord,
            hinge_offset: rotor.hinge_offset,
            lift_slope: rotor.lift_slope,
            zero_lift_alpha: rotor.zero_lift_alpha,
            profile_cd0: rotor.profile_cd0,
            cd_k: rotor.cd_k,
        }
    }

    /// The tail rotor of the dynamics mirror: a small two-bladed propeller.
    fn tail_rotor() -> CosmosRotorParams {
        CosmosRotorParams {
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

    /// [`tail_rotor`] as the Rust-side parameter struct, for the tests that call
    /// the solver directly instead of going through the C entries.
    fn tail_rotor_params() -> RotorParams {
        let rotor = tail_rotor();
        RotorParams {
            radius: rotor.radius,
            n_blades: rotor.n_blades,
            chord: rotor.chord,
            hinge_offset: rotor.hinge_offset,
            lift_slope: rotor.lift_slope,
            zero_lift_alpha: rotor.zero_lift_alpha,
            profile_cd0: rotor.profile_cd0,
            cd_k: rotor.cd_k,
        }
    }

    /// The controller configuration every test starts from: the fixture rotor at
    /// 40 rad/s, a 5.4 m tail boom (one main-rotor radius), ISA sea-level
    /// density, `g = 9.81`, a 10 ms step and 60 stations.
    fn config() -> CosmosFlightConfig {
        CosmosFlightConfig {
            main_rotor: main_rotor(),
            tail_rotor: tail_rotor(),
            rotor_omega: 40.0,
            flat_plate_area: 0.0,
            tail_boom: 5.4,
            dt: 0.01,
            stations: 60,
            air_density: 1.225,
            gravity: 9.81,
        }
    }

    /// A pilot input set at a given collective, full throttle, no cyclic.
    fn controls_at(collective: f64) -> CosmosFlightControls {
        CosmosFlightControls {
            collective,
            cyclic_lon: 0.0,
            cyclic_lat: 0.0,
            tail_collective: 0.0,
            throttle: 1.0,
        }
    }

    /// The near-hover collective of the fixture rotor (`T ≈ m·g` within a few
    /// percent, still slightly below it: `T = 7.69 kN` against a 7.85 kN weight).
    fn lift_controls() -> CosmosFlightControls {
        controls_at(0.10)
    }

    const MASS: f64 = 800.0;

    /// `cosmos_world_create` with the parameters the ABI contract test uses.
    fn make_world() -> *mut CosmosWorld {
        let world = cosmos_world_create(0.01, 4, 1, 1, 1, 1.0e6);
        assert!(!world.is_null(), "cosmos_world_create returned null");
        world
    }

    /// Insert one 800 kg sphere at the origin (at rest, mass known to the model).
    fn add_body(world: *mut CosmosWorld) -> u64 {
        let builder = cosmos_satellite_builder(MASS, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        assert!(!builder.is_null(), "satellite builder returned null");
        let body = cosmos_world_insert_body(world, builder);
        assert_ne!(body, 0, "body insertion failed");
        body
    }

    /// A body that has a controller and is ready to be flown.
    fn flying_body(world: *mut CosmosWorld) -> u64 {
        let body = add_body(world);
        let config = config();
        assert_eq!(
            cosmos_flight_controller_create(world, body, &config),
            0,
            "controller creation failed"
        );
        assert_eq!(
            cosmos_flight_set_controls(world, body, &lift_controls()),
            0,
            "setting controls failed"
        );
        body
    }

    fn linvel(world: *mut CosmosWorld, body: u64) -> Vec3 {
        let mut out = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(cosmos_body_linvel_out(world, body, &mut out), 1);
        out
    }

    /// A valid pilot-input struct with every channel zeroed.
    fn zero_controls() -> CosmosFlightControls {
        CosmosFlightControls {
            collective: 0.0,
            cyclic_lon: 0.0,
            cyclic_lat: 0.0,
            tail_collective: 0.0,
            throttle: 0.0,
        }
    }

    /// One step must change the velocity by exactly the reported acceleration
    /// times the configured timestep, and the reported force must decompose into
    /// `rotor thrust + gravity` with no leftover term.
    ///
    /// The report of a step **is** the evaluation that step integrated, so the
    /// velocity identity is the tightest statement the layer makes: `v' = v +
    /// (F/m)·dt`, component for component, with no tolerance. It catches a report
    /// computed from a different state than the one advanced (the classic "report
    /// written after the write-back" bug, invisible to a magnitude check). The
    /// force decomposition catches a term that is reported in one entry and
    /// silently dropped in the other.
    #[test]
    fn one_step_velocity_equals_the_reported_acceleration_impulse() {
        let world = make_world();
        let body = flying_body(world);
        let dt = config().dt;
        let weight = MASS * config().gravity;

        let before = linvel(world, body);
        let mut report = CosmosFlightReport::default();
        assert_eq!(cosmos_flight_step(world, body, 1, &mut report), 0);
        let after = linvel(world, body);

        assert_eq!(report.steps, 1, "the step counter advances by exactly one");
        assert_eq!(
            after.x,
            before.x + report.acceleration_x * dt,
            "v_x must be v_x + a_x·dt bit-exactly"
        );
        assert_eq!(
            after.y,
            before.y + report.acceleration_y * dt,
            "v_y must be v_y + a_y·dt bit-exactly"
        );
        assert_eq!(
            after.z,
            before.z + report.acceleration_z * dt,
            "v_z must be v_z + a_z·dt bit-exactly"
        );
        // Newton's second law, reported consistently.
        assert_eq!(report.acceleration_x, report.force_x / report.mass);
        assert_eq!(report.acceleration_z, report.force_z / report.mass);
        // The applied rotor speed is the configured one times the throttle.
        assert_eq!(report.applied_rotor_speed, 40.0);
        // At zero attitude only the main rotor and gravity contribute a vertical
        // component (the tail rotor pushes along body +y, the parasite-drag term
        // is zero here) — so this is an exact decomposition, not an estimate.
        assert_eq!(
            report.force_z,
            report.rotor_thrust - weight,
            "force_z must be exactly rotor_thrust − m·g at zero attitude"
        );
        assert_eq!(report.force_x, 0.0, "no cyclic, no forward force");
        assert!(
            report.rotor_thrust > 0.0,
            "a positive collective must produce positive thrust, got {}",
            report.rotor_thrust
        );
        assert!(
            report.total_power > 0.0,
            "a spinning rotor must cost power, got {}",
            report.total_power
        );
        cosmos_world_destroy(world);
    }

    /// The reported induced velocity satisfies momentum theory: `T = 2·ρ·A·v_i²`.
    ///
    /// `rotor_forward_induced_velocity` solves that relation for `v_i` given a hover
    /// thrust guess of `m·g` (at zero axial speed), and this pins the number the
    /// report publishes to it. The tolerance is stated relative: the model's own
    /// fixed-point recursion stops at `1e-8` relative, and the identity adds one
    /// square root, so `1e-6` is comfortably above the noise and far below any
    /// modelling question.
    #[test]
    fn reported_induced_velocity_satisfies_momentum_theory() {
        /// Relative tolerance on `2·ρ·A·v_i² = m·g`.
        const RELATIVE_TOLERANCE: f64 = 1.0e-6;

        let world = make_world();
        let body = flying_body(world);
        let mut report = CosmosFlightReport::default();
        assert_eq!(cosmos_flight_evaluate(world, body, &mut report), 0);

        let cfg = config();
        let disk_area = std::f64::consts::PI * cfg.main_rotor.radius * cfg.main_rotor.radius;
        let momentum_theory = 2.0 * cfg.air_density * disk_area * report.induced_velocity.powi(2);
        let hover_thrust = MASS * cfg.gravity;
        let relative = (momentum_theory - hover_thrust).abs() / hover_thrust;
        assert!(
            relative < RELATIVE_TOLERANCE,
            "2·rho·A·v_i² = {momentum_theory} N vs m·g = {hover_thrust} N (relative {relative})"
        );
        cosmos_world_destroy(world);
    }

    /// Impulse–momentum over a run: `v_N − v_0 = Σ a_k·dt` within `1e-12` relative.
    ///
    /// The accelerations come from separate [`cosmos_flight_evaluate`] calls taken
    /// *before* each [`cosmos_flight_step`], so this cross-checks the query entry
    /// against the stepping entry across 50 states, with the body moving and the
    /// rotor inflow changing under it. The only difference left is the summation
    /// order, which is why the tolerance is a stated relative bound rather than
    /// exact equality. A collective of 0.15 rad puts the thrust above the weight,
    /// so the aircraft must climb.
    #[test]
    fn delta_v_over_fifty_steps_is_the_integrated_acceleration() {
        const STEPS: u32 = 50;
        /// Relative tolerance on the accumulated delta-v: summation order only.
        const RELATIVE_TOLERANCE: f64 = 1.0e-12;

        let world = make_world();
        let body = flying_body(world);
        let dt = config().dt;
        let start = linvel(world, body);
        assert_eq!(
            cosmos_flight_set_controls(world, body, &controls_at(0.15)),
            0
        );

        let mut accumulated = [0.0_f64; 3];
        for _ in 0..STEPS {
            let mut evaluation = CosmosFlightReport::default();
            assert_eq!(
                cosmos_flight_evaluate(world, body, &mut evaluation),
                0,
                "the query entry must agree with the stepping entry"
            );
            accumulated[0] += evaluation.acceleration_x * dt;
            accumulated[1] += evaluation.acceleration_y * dt;
            accumulated[2] += evaluation.acceleration_z * dt;
            let mut report = CosmosFlightReport::default();
            assert_eq!(cosmos_flight_step(world, body, 1, &mut report), 0);
        }

        let end = linvel(world, body);
        let measured = [end.x - start.x, end.y - start.y, end.z - start.z];
        for (axis, (stepped, integrated)) in ["x", "y", "z"]
            .iter()
            .zip(measured.iter().zip(accumulated.iter()))
        {
            let scale = stepped.abs().max(integrated.abs()).max(1.0e-9);
            assert!(
                (stepped - integrated).abs() / scale < RELATIVE_TOLERANCE,
                "delta-v on {axis}: stepped {stepped} vs integrated {integrated} \
                 (relative difference above {RELATIVE_TOLERANCE})"
            );
        }
        assert!(
            measured[2] > 0.0,
            "a collective above the hover point must climb, got delta-v_z = {}",
            measured[2]
        );
        cosmos_world_destroy(world);
    }

    /// The controller does not burn anything: the body's mass is bit-identical
    /// after a run, and the step counter is the only monotonic quantity.
    ///
    /// This layer has no propellant model (no tank, no mass flow, no exhaust
    /// velocity), so "propellant decreases monotonically" has no referent here —
    /// what must hold is the opposite, and it is asserted instead of quietly
    /// omitted: a flight step changes position, velocity and attitude, never mass.
    #[test]
    fn flight_steps_never_change_the_body_mass_and_count_monotonically() {
        let world = make_world();
        let body = flying_body(world);
        assert_eq!(cosmos_body_mass(world, body), MASS);

        let mut last_steps = 0u64;
        for _ in 0..10 {
            let mut report = CosmosFlightReport::default();
            assert_eq!(cosmos_flight_step(world, body, 1, &mut report), 0);
            assert_eq!(report.mass, MASS, "the flight model must not burn mass");
            assert_eq!(
                cosmos_body_mass(world, body),
                MASS,
                "the body's mass must be untouched"
            );
            assert_eq!(
                report.steps,
                last_steps + 1,
                "the step counter must be monotonic"
            );
            last_steps = report.steps;
        }
        cosmos_world_destroy(world);
    }

    /// The hover trim now **converges**, and its residual is the same number the
    /// evaluate entry computes.
    ///
    /// Two facts are pinned here:
    ///
    /// 1. The entry answers `ERR_OK`, because the answer is inside the solver's
    ///    own stop tolerance (`1e-4 m/s²`). It used to answer `ERR_UNSUPPORTED`:
    ///    the anti-torque thrust was derived by dividing the main-rotor torque by
    ///    the tail *rotor radius*, a multi-kN lateral force no collective could
    ///    cancel. The force is now derived from the tail boom and cancelled by
    ///    the trimmed lateral cyclic, so the trim reaches the tolerance it
    ///    promises.
    /// 2. The reported residual must be *the same number* the evaluate entry
    ///    computes at the same controls: `|a| = residual_linear`. This cross-checks
    ///    the trim solver and the force evaluation, which are separate code paths
    ///    (`Trimmer` builds a frozen state at the target; `evaluate` reads the
    ///    body) — and it is what makes the residual a published fact rather than a
    ///    number the caller has to trust.
    #[test]
    fn hover_trim_converges_and_publishes_its_residual() {
        /// The trim solver's own linear-residual stop condition, in m/s².
        const SOLVER_TOLERANCE: f64 = 1.0e-4;
        /// Relative tolerance on "the reported residual is the evaluated |a|".
        const RESIDUAL_TOLERANCE: f64 = 1.0e-12;

        let world = make_world();
        let body = flying_body(world);
        let mut trim = CosmosFlightTrim::default();
        let status = cosmos_flight_trim_hover(world, body, 100.0, MASS, &mut trim);
        assert_eq!(
            status,
            mps_cosmos::error::ERR_OK,
            "the hover trim must converge for this airframe, got residual {} m/s2",
            trim.residual_linear
        );
        assert_eq!(trim.throttle, 1.0, "the hover trim holds the throttle at 1");
        assert!(
            trim.collective.is_finite() && (0.0..=1.0).contains(&trim.collective),
            "the trimmed collective must be a legal pitch, got {}",
            trim.collective
        );
        assert!(
            trim.residual_linear.is_finite() && trim.residual_linear < SOLVER_TOLERANCE,
            "the residual must be inside the solver's tolerance, got {}",
            trim.residual_linear
        );

        // The residual is the acceleration magnitude at the trimmed controls.
        let controls = CosmosFlightControls {
            collective: trim.collective,
            cyclic_lon: trim.cyclic_lon,
            cyclic_lat: trim.cyclic_lat,
            tail_collective: trim.tail_collective,
            throttle: trim.throttle,
        };
        assert_eq!(cosmos_flight_set_controls(world, body, &controls), 0);
        let mut report = CosmosFlightReport::default();
        assert_eq!(cosmos_flight_evaluate(world, body, &mut report), 0);
        let evaluated = (report.acceleration_x * report.acceleration_x
            + report.acceleration_y * report.acceleration_y
            + report.acceleration_z * report.acceleration_z)
            .sqrt();
        let relative = (evaluated - trim.residual_linear).abs() / evaluated.max(1.0e-12);
        assert!(
            relative < RESIDUAL_TOLERANCE,
            "the trim's residual ({}) must equal the evaluated |a| ({evaluated})",
            trim.residual_linear
        );
        cosmos_world_destroy(world);
    }

    /// A level-flight trim with a zero airspeed is not a level-flight trim: the
    /// solver refuses it, and the refusal is `ERR_INVALID_ARGUMENT`.
    #[test]
    fn level_flight_trim_refuses_a_zero_airspeed() {
        let world = make_world();
        let body = flying_body(world);
        let mut trim = CosmosFlightTrim::default();
        assert_eq!(
            cosmos_flight_trim_level(world, body, 0.0, 100.0, MASS, &mut trim),
            mps_cosmos::error::ERR_INVALID_ARGUMENT,
        );
        cosmos_world_destroy(world);
    }

    /// The principal-inertia estimate the angular residual is divided by is the
    /// thin disc of the main rotor, and it refuses the inputs it cannot compute.
    ///
    /// Why this exists at all: `TrimControls::residual_ang` used to be
    /// `moment_body / 0.5`, a placeholder inertia, and that residual decides
    /// whether [`trim_converged`] tells a host "converged" or `ERR_UNSUPPORTED`. A
    /// convergence criterion in rad/s² has to be an acceleration, so it needs a
    /// real moment of inertia. The trim target carries only the mass and the
    /// configuration has no inertia field (it mirrors the published C struct, whose
    /// layout is fixed), so the estimate is derived from the one dimension every
    /// rotorcraft configuration has — the main-rotor radius — as a uniform thin
    /// disc.
    #[test]
    fn principal_inertia_is_the_thin_disc_of_the_rotor_radius() {
        /// Relative tolerance on `I_zz = 2·I_xx` (two roundings).
        const RELATIVE_TOLERANCE: f64 = 1.0e-15;

        let rotor = crate::rotor_fixtures::rotor();
        let inertia = airframe_principal_inertia(MASS, &rotor)
            .expect("an 800 kg craft with a finite rotor radius has an inertia");
        let r2 = rotor.radius * rotor.radius;

        // Thin disc about a diameter / about its normal: the documented formula,
        // bit for bit (the same expression the source evaluates).
        assert_eq!(inertia.x, MASS * r2 / 4.0);
        assert_eq!(inertia.y, inertia.x, "roll and pitch are symmetric here");
        let relative = (inertia.z - 2.0 * inertia.x).abs() / inertia.z;
        assert!(
            relative < RELATIVE_TOLERANCE,
            "the yaw inertia must be twice the roll inertia for a disc, got {} vs {}",
            inertia.z,
            inertia.x
        );
        assert!(
            inertia.x > 0.0 && inertia.z > inertia.x,
            "the yaw axis must be the hardest to accelerate, got {inertia:?}"
        );

        // The estimate is proportional to mass and to the squared radius: the
        // residual built on it therefore scales with the airframe instead of
        // being an arbitrary constant.
        let heavier = airframe_principal_inertia(2.0 * MASS, &rotor).expect("2x mass is in domain");
        assert_eq!(heavier.x, 2.0 * inertia.x, "inertia is linear in the mass");
        let mut wider = rotor;
        wider.radius *= 2.0;
        let wider = airframe_principal_inertia(MASS, &wider).expect("2x radius is in domain");
        assert_eq!(wider.x, 4.0 * inertia.x, "inertia is quadratic in R");

        // Outside the model's domain: no inertia, so no residual to build.
        for mass in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(
                airframe_principal_inertia(mass, &rotor).is_none(),
                "mass {mass} must not produce an inertia"
            );
        }
        for radius in [0.0, -5.4, f64::NAN, f64::INFINITY] {
            let mut bad = rotor;
            bad.radius = radius;
            assert!(
                airframe_principal_inertia(MASS, &bad).is_none(),
                "rotor radius {radius} must not produce an inertia"
            );
        }
    }

    /// The same `LevelFlight` target, the same controls and the same rotor: only
    /// the principal inertia differs, and the angular residual differs by exactly
    /// that ratio instead of being divided by the old `0.5` constant.
    ///
    /// This is the property the audit item asks for. Two airframes of the same
    /// mass and rotor can still have different mass distributions (a dense central
    /// fuselage against tip weights), and the trim residual must reflect it — an
    /// airframe with four times the inertia is left with a quarter of the angular
    /// acceleration for the same moment. The linear channel is unaffected bit for
    /// bit, which is what makes the two numbers separable.
    #[test]
    fn level_flight_angular_residual_scales_inversely_with_the_inertia() {
        /// Relative tolerance on the residual laws (one division, one square root).
        const RELATIVE_TOLERANCE: f64 = 1.0e-12;
        /// The constant the residual used to be divided by.
        const PLACEHOLDER_INERTIA: f64 = 0.5;

        let rotor = crate::rotor_fixtures::rotor();
        let tail = tail_rotor_params();
        let atmosphere = ConstantAtmosphere { density: 1.225 };
        let gravity = ConstantGravity { g: 9.81 };
        let target = level_flight_target(30.0, 100.0, MASS);
        // A forward cyclic, so the hinge moment is non-zero and the two inertias
        // cannot hide behind a zero.
        let controls = FlightControls {
            collective: 0.10,
            cyclic_lon: 0.02,
            cyclic_lat: 0.0,
            tail_collective: 0.0,
            throttle: 1.0,
        };
        let estimate =
            airframe_principal_inertia(MASS, &rotor).expect("the fixture airframe has an inertia");

        let residual = |inertia| {
            trim_residual(
                &target,
                &rotor,
                &tail,
                &atmosphere,
                &gravity,
                40.0,
                0.0,
                5.4,
                60,
                &controls,
                inertia,
            )
            .expect("the fixture inputs are inside the flight model's domain")
        };
        let (lin, ang) = residual(estimate);
        let (lin_heavy, ang_heavy) = residual(estimate * 4.0);

        // The linear channel is `force / mass`: the inertia must not leak into it.
        assert_eq!(
            (lin.x, lin.y, lin.z),
            (lin_heavy.x, lin_heavy.y, lin_heavy.z),
            "the linear residual must not depend on the inertia"
        );

        // The angular channel is `I⁻¹ · moment_body`, checked against the moment the
        // public force model reports for the same frozen target state.
        let state = RigidBodyState {
            position: Vector::new(0.0, 0.0, 100.0),
            linvel_world: Vector::new(30.0, 0.0, 0.0),
            angvel_body: Vector::ZERO,
            rotation: Rotation::IDENTITY,
            mass: MASS,
        };
        let moment = total_forces_and_moments(
            &state,
            &rotor,
            &tail,
            &atmosphere,
            &gravity,
            &controls,
            40.0,
            0.0,
            5.4,
            &default_airfoil(&rotor),
            60,
        )
        .expect("the same inputs must produce a force report")
        .moment_body;
        assert!(
            moment.length() > 0.0,
            "the fixture must produce a moment for this test to mean anything"
        );
        for (value, inertia) in [(ang, estimate), (ang_heavy, estimate * 4.0)] {
            let expected = Vector::new(
                moment.x / inertia.x,
                moment.y / inertia.y,
                moment.z / inertia.z,
            );
            let relative = (value - expected).length() / expected.length();
            assert!(
                relative < RELATIVE_TOLERANCE,
                "the angular residual {value:?} must be moment/inertia {expected:?} \
                 (relative {relative})"
            );
        }

        // Four times the inertia, a quarter of the angular residual — and never the
        // old placeholder value, which was smaller by the whole inertia ratio.
        assert!(
            (ang.length() / 4.0 - ang_heavy.length()).abs() / ang.length() < RELATIVE_TOLERANCE,
            "4x inertia must give a quarter of the angular residual: {} vs {}",
            ang.length(),
            ang_heavy.length()
        );
        assert!(
            ang.length() > 2.0 * ang_heavy.length(),
            "different inertias must give materially different residual magnitudes \
             (four times the inertia, a quarter of the residual): got {} and {}",
            ang.length(),
            ang_heavy.length()
        );
        let placeholder = moment.length() / PLACEHOLDER_INERTIA;
        assert!(
            placeholder > 1000.0 * ang.length(),
            "the residual must not be the old placeholder (moment/0.5 = {placeholder} rad/s² \
             against {} rad/s²)",
            ang.length()
        );
    }

    /// The level-flight entry publishes the **principal-inertia** residual: the
    /// out-struct's `residual_angular` is the Euler acceleration at the answer, not
    /// `moment/0.5`.
    ///
    /// The check is deliberately cross-entry: the moment comes from
    /// [`cosmos_flight_evaluate`] (the query entry, on the body at rest) and the
    /// inertia from [`airframe_principal_inertia`] (the estimate the solver used),
    /// so this pins the published number rather than re-deriving the solver's own
    /// arithmetic. The body at rest and the solver's frozen state share the same
    /// moment: the moment is built from the rotor thrust and torque, which depend on
    /// the *axial* inflow only, and level flight leaves that at zero. (The linear
    /// residual is not compared this way for exactly that reason: the flat-plate
    /// drag term differs between a body at rest and one flying at the target
    /// airspeed.)
    #[test]
    fn level_flight_trim_publishes_the_principal_inertia_residual() {
        /// Relative tolerance on "the reported residual is moment/inertia".
        const RELATIVE_TOLERANCE: f64 = 1.0e-12;
        /// The constant the residual used to be divided by.
        const PLACEHOLDER_INERTIA: f64 = 0.5;

        let world = make_world();
        let body = add_body(world);
        // A non-zero flat-plate area keeps the returned longitudinal cyclic away
        // from zero, so the angular residual is a real number and not zero over
        // zero.
        let cfg = CosmosFlightConfig {
            flat_plate_area: 0.3,
            ..config()
        };
        assert_eq!(cosmos_flight_controller_create(world, body, &cfg), 0);

        let mut trim = CosmosFlightTrim::default();
        let status = cosmos_flight_trim_level(world, body, 30.0, 100.0, MASS, &mut trim);
        // Level flight still exhausts the iteration budget: the collective and the
        // throttle are interchangeable for the vertical force, so the least-squares
        // valley is flat. That is the status the entry answered with the old
        // placeholder too; what changed is the *number* the host is given.
        assert_eq!(
            status,
            mps_cosmos::error::ERR_UNSUPPORTED,
            "the fixture's level trim is still above the solver's tolerance"
        );
        assert!(
            trim.residual_angular.is_finite() && trim.residual_angular > 0.0,
            "the published angular residual must be a positive acceleration, got {}",
            trim.residual_angular
        );

        let controls = CosmosFlightControls {
            collective: trim.collective,
            cyclic_lon: trim.cyclic_lon,
            cyclic_lat: trim.cyclic_lat,
            tail_collective: trim.tail_collective,
            throttle: trim.throttle,
        };
        assert_eq!(cosmos_flight_set_controls(world, body, &controls), 0);
        let mut report = CosmosFlightReport::default();
        assert_eq!(cosmos_flight_evaluate(world, body, &mut report), 0);
        let moment = Vector::new(report.moment_x, report.moment_y, report.moment_z);

        let rotor = crate::rotor_fixtures::rotor();
        let inertia =
            airframe_principal_inertia(MASS, &rotor).expect("the fixture airframe has an inertia");
        let expected = Vector::new(
            moment.x / inertia.x,
            moment.y / inertia.y,
            moment.z / inertia.z,
        )
        .length();
        let relative = (trim.residual_angular - expected).abs() / expected.max(1.0e-12);
        assert!(
            relative < RELATIVE_TOLERANCE,
            "the published residual ({}) must be |moment/inertia| ({expected}, relative \
             {relative}) for the estimate {inertia:?}",
            trim.residual_angular
        );

        // And it is not what the placeholder would have published.
        let placeholder = moment.length() / PLACEHOLDER_INERTIA;
        assert!(
            placeholder > 100.0 * trim.residual_angular,
            "the entry must not publish moment/0.5 ({placeholder} rad/s²) as the residual, \
             got {} rad/s²",
            trim.residual_angular
        );
        cosmos_world_destroy(world);
    }

    /// `trim_converged` applies both tolerances, inclusively, to the two
    /// accelerations the solver reports — the angular one included, now that it is a
    /// real angular acceleration.
    #[test]
    fn trim_converged_enforces_both_tolerances() {
        /// The solver's own stop conditions, restated here (they are crate-private):
        /// m/s² and rad/s².
        const LINEAR_TOLERANCE: f64 = 1.0e-4;
        const ANGULAR_TOLERANCE: f64 = 1.0e-4;
        /// A relative step that is certainly bigger than one f64 ulp.
        const JUST_ABOVE: f64 = 1.0e-9;

        let at = |residual_lin: f64, residual_ang: f64| TrimControls {
            controls: FlightControls::default(),
            residual_lin,
            residual_ang,
            iterations: 60,
        };

        assert!(trim_converged(&at(0.0, 0.0)), "a zero residual converges");
        assert!(
            trim_converged(&at(LINEAR_TOLERANCE, ANGULAR_TOLERANCE)),
            "the tolerance is inclusive: a residual exactly at it is converged"
        );
        assert!(trim_converged(&at(
            LINEAR_TOLERANCE * (1.0 - JUST_ABOVE),
            ANGULAR_TOLERANCE * (1.0 - JUST_ABOVE)
        )));
        assert!(
            !trim_converged(&at(LINEAR_TOLERANCE * (1.0 + JUST_ABOVE), 0.0)),
            "a linear residual above the tolerance does not converge"
        );
        assert!(
            !trim_converged(&at(0.0, ANGULAR_TOLERANCE * (1.0 + JUST_ABOVE))),
            "the angular residual is a criterion of its own"
        );
        assert!(
            !trim_converged(&at(f64::NAN, 0.0)),
            "a NaN residual must never read as converged"
        );
        assert!(
            !trim_converged(&at(0.0, f64::NAN)),
            "a NaN angular residual must never read as converged"
        );
    }

    /// Disposing the controller stops the burn: afterwards the step entry refuses
    /// the body and the body's velocity is untouched, bit for bit.
    #[test]
    fn disposing_the_controller_stops_the_burn() {
        let world = make_world();
        let body = flying_body(world);
        let mut report = CosmosFlightReport::default();
        assert_eq!(cosmos_flight_step(world, body, 3, &mut report), 0);
        assert_eq!(report.steps, 3);

        let before = linvel(world, body);
        assert_eq!(cosmos_flight_controller_destroy(world, body), 0);
        assert_eq!(cosmos_flight_controller_exists(world, body), 0);
        assert_eq!(
            cosmos_flight_step(world, body, 1, &mut report),
            mps_cosmos::error::ERR_NOT_FOUND,
            "a disposed controller must refuse to step"
        );
        let after = linvel(world, body);
        assert_eq!(
            (after.x.to_bits(), after.y.to_bits(), after.z.to_bits()),
            (before.x.to_bits(), before.y.to_bits(), before.z.to_bits()),
            "a refused step must not move the body"
        );
        // Destroying twice is a clean refusal, not a panic.
        assert_eq!(
            cosmos_flight_controller_destroy(world, body),
            mps_cosmos::error::ERR_NOT_FOUND
        );
        assert_eq!(error_code(), mps_cosmos::error::ERR_NOT_FOUND);
        cosmos_world_destroy(world);
    }

    /// Removing the body disposes its controller: no controller can outlive its
    /// body (the removal would otherwise leave a controller that steps a slot
    /// Rapier hands to the next body).
    #[test]
    fn removing_the_body_disposes_its_controller() {
        let world = make_world();
        let body = flying_body(world);
        assert_eq!(cosmos_flight_controller_exists(world, body), 1);
        assert_eq!(cosmos_world_body_count(world), 1);

        assert_eq!(
            cosmos_world_remove_body(world, body),
            1,
            "the removal must succeed"
        );
        assert_eq!(cosmos_world_body_count(world), 0);
        assert_eq!(
            cosmos_flight_controller_exists(world, body),
            0,
            "the controller must be gone with its body"
        );
        let mut report = CosmosFlightReport::default();
        assert_eq!(
            cosmos_flight_evaluate(world, body, &mut report),
            mps_cosmos::error::ERR_NOT_FOUND
        );
        assert_eq!(
            cosmos_flight_step(world, body, 1, &mut report),
            mps_cosmos::error::ERR_NOT_FOUND
        );
        assert_eq!(
            cosmos_flight_set_controls(world, body, &lift_controls()),
            mps_cosmos::error::ERR_NOT_FOUND
        );
        cosmos_world_destroy(world);
    }

    /// Rapier hands a removed body's slot number to the next inserted body, so the
    /// per-body controller table has to be cleared **with the body**: a new body in
    /// a reused slot must not inherit the old rotor, the old pilot inputs or the
    /// old step count.
    ///
    /// The slot index is the high half of the unpacked packed handle (see
    /// `ffi::pack_handle`), so this observes the reuse through the ABI alone.
    #[test]
    fn a_new_body_in_the_reused_slot_inherits_no_controller() {
        /// `(index << 32 | generation) + 1` — the ABI's packing, inverted.
        fn slot_index(packed: u64) -> u64 {
            ((packed - 1) >> 32) & 0xFFFF_FFFF
        }

        let world = make_world();
        let first = flying_body(world);
        assert_eq!(cosmos_flight_controller_exists(world, first), 1);
        assert_eq!(cosmos_world_remove_body(world, first), 1);

        let second = add_body(world);
        assert_eq!(
            slot_index(second),
            slot_index(first),
            "the test is only meaningful if Rapier reused the slot"
        );
        assert_eq!(
            cosmos_flight_controller_exists(world, second),
            0,
            "a body in a reused slot must not inherit a controller"
        );
        let mut report = CosmosFlightReport::default();
        assert_eq!(
            cosmos_flight_step(world, second, 1, &mut report),
            mps_cosmos::error::ERR_NOT_FOUND
        );
        // Attaching a controller to the new body works normally...
        assert_eq!(cosmos_flight_controller_create(world, second, &config()), 0);
        // ...but it is a *fresh* controller: zeroed controls, i.e. a stopped rotor.
        // The blade-element model refuses a non-positive rotor speed instead of
        // dividing by it, so the refusal must be visible, not a silent zero force.
        assert_eq!(
            cosmos_flight_evaluate(world, second, &mut report),
            mps_cosmos::error::ERR_INVALID_ARGUMENT,
            "a stopped rotor cannot be evaluated"
        );
        // Raise the throttle and the new body flies normally, from a zero counter.
        assert_eq!(
            cosmos_flight_set_controls(world, second, &lift_controls()),
            0
        );
        assert_eq!(cosmos_flight_evaluate(world, second, &mut report), 0);
        assert_eq!(report.steps, 0, "the counter starts at zero");
        cosmos_world_destroy(world);
    }

    /// Every refusal names the right code, and none of them panics.
    #[test]
    fn creation_and_controls_validate_their_inputs() {
        use mps_cosmos::error::{ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER};

        let world = make_world();
        let body = add_body(world);

        // A configuration outside the model's domain stores nothing.
        let bad = CosmosFlightConfig {
            air_density: 0.0,
            ..config()
        };
        assert_eq!(
            cosmos_flight_controller_create(world, body, &bad),
            ERR_INVALID_ARGUMENT
        );
        assert_eq!(cosmos_flight_controller_exists(world, body), 0);
        let nan_rotor = CosmosFlightConfig {
            main_rotor: CosmosRotorParams {
                radius: f64::NAN,
                ..main_rotor()
            },
            ..config()
        };
        assert_eq!(
            cosmos_flight_controller_create(world, body, &nan_rotor),
            ERR_INVALID_ARGUMENT
        );
        let zero_step = CosmosFlightConfig {
            dt: 0.0,
            ..config()
        };
        assert_eq!(
            cosmos_flight_controller_create(world, body, &zero_step),
            ERR_INVALID_ARGUMENT
        );
        // The tail boom is the anti-torque lever arm, so it is part of the
        // configuration's domain: zero would divide the torque by nothing.
        for boom in [0.0, -5.4, f64::NAN] {
            let bad_boom = CosmosFlightConfig {
                tail_boom: boom,
                ..config()
            };
            assert_eq!(
                cosmos_flight_controller_create(world, body, &bad_boom),
                ERR_INVALID_ARGUMENT,
                "tail boom {boom} must be refused"
            );
        }

        // A handle that is not a live body.
        assert_eq!(
            cosmos_flight_controller_create(world, 0, &config()),
            ERR_NOT_FOUND,
            "the 0 failure sentinel is not a body"
        );
        assert_eq!(
            cosmos_flight_controller_create(world, u64::MAX, &config()),
            ERR_NOT_FOUND
        );
        // A null config pointer is a null pointer, not an invalid argument.
        assert_eq!(
            cosmos_flight_controller_create(world, body, std::ptr::null()),
            ERR_NULL_POINTER
        );

        // With a controller but no controls set yet, the defaults are zeroed and
        // an infinite channel is refused without touching them.
        assert_eq!(cosmos_flight_controller_create(world, body, &config()), 0);
        let mut out = CosmosFlightControls::default();
        assert_eq!(cosmos_flight_controls_out(world, body, &mut out), 0);
        assert_eq!(
            (out.collective, out.cyclic_lon, out.cyclic_lat, out.throttle),
            (0.0, 0.0, 0.0, 0.0),
            "a fresh controller holds zeroed controls"
        );
        let infinite = CosmosFlightControls {
            collective: f64::INFINITY,
            ..zero_controls()
        };
        assert_eq!(
            cosmos_flight_set_controls(world, body, &infinite),
            ERR_INVALID_ARGUMENT
        );
        assert_eq!(cosmos_flight_controls_out(world, body, &mut out), 0);
        assert_eq!(
            out.collective, 0.0,
            "a refused write must not land anywhere"
        );

        // A zero step count is a query misuse, not a silent no-op.
        let mut report = CosmosFlightReport::default();
        assert_eq!(
            cosmos_flight_step(world, body, 0, &mut report),
            ERR_INVALID_ARGUMENT
        );
        assert_eq!(report.steps, 0, "a refused step must not fill the report");

        // Trim on a body that has no controller.
        let bare = add_body(world);
        let mut trim = CosmosFlightTrim::default();
        assert_eq!(
            cosmos_flight_trim_hover(world, bare, 100.0, MASS, &mut trim),
            ERR_NOT_FOUND
        );
        assert_eq!(
            cosmos_flight_trim_level(world, bare, 50.0, 100.0, MASS, &mut trim),
            ERR_NOT_FOUND
        );
        cosmos_world_destroy(world);
    }

    /// The reported rotor speed is the configured speed times the clamped
    /// throttle, so a host can read the "burn state" of this layer from the report
    /// without a second query.
    #[test]
    fn applied_rotor_speed_follows_the_throttle() {
        let world = make_world();
        let body = flying_body(world);
        let mut controls = lift_controls();
        controls.throttle = 0.5;
        assert_eq!(cosmos_flight_set_controls(world, body, &controls), 0);
        let mut report = CosmosFlightReport::default();
        assert_eq!(cosmos_flight_evaluate(world, body, &mut report), 0);
        assert_eq!(report.applied_rotor_speed, 20.0);
        assert_eq!(report.steps, 0, "an evaluation is not a step");

        // The throttle is clamped, not trusted: 2.0 means "full speed".
        controls.throttle = 2.0;
        assert_eq!(cosmos_flight_set_controls(world, body, &controls), 0);
        assert_eq!(cosmos_flight_evaluate(world, body, &mut report), 0);
        assert_eq!(report.applied_rotor_speed, 40.0);
        cosmos_world_destroy(world);
    }

    /// The C view of a trim answer, so its controls can be applied again.
    fn trim_controls(trim: &CosmosFlightTrim) -> CosmosFlightControls {
        CosmosFlightControls {
            collective: trim.collective,
            cyclic_lon: trim.cyclic_lon,
            cyclic_lat: trim.cyclic_lat,
            tail_collective: trim.tail_collective,
            throttle: trim.throttle,
        }
    }

    /// The Rust view of the same controls, for the solver's explicit-inertia residual.
    fn rust_controls(controls: &CosmosFlightControls) -> FlightControls {
        FlightControls {
            collective: controls.collective,
            cyclic_lon: controls.cyclic_lon,
            cyclic_lat: controls.cyclic_lat,
            tail_collective: controls.tail_collective,
            throttle: controls.throttle,
        }
    }

    /// The principal inertia the read entry publishes for `body`, in kg·m².
    fn published_inertia(world: *mut CosmosWorld, body: u64) -> Vector {
        let mut out = [f64::NAN; 3];
        assert_eq!(
            cosmos_flight_principal_inertia_out(world, body, out.as_mut_ptr()),
            3,
            "a controller with an inertia in effect must write three f64s"
        );
        Vector::new(out[0], out[1], out[2])
    }

    /// The body-frame moment the flight model reports for the body's current state.
    fn evaluated_moment(world: *mut CosmosWorld, body: u64) -> Vector {
        let mut report = CosmosFlightReport::default();
        assert_eq!(cosmos_flight_evaluate(world, body, &mut report), 0);
        Vector::new(report.moment_x, report.moment_y, report.moment_z)
    }

    /// `|I⁻¹ · moment|`: the angular residual a principal tensor `inertia` implies.
    fn angular_residual(moment: Vector, inertia: Vector) -> f64 {
        Vector::new(
            moment.x / inertia.x,
            moment.y / inertia.y,
            moment.z / inertia.z,
        )
        .length()
    }

    /// The principal-inertia override is what the level-flight trim divides by: the
    /// published angular residual is `|moment/override|`, four times the inertia
    /// leaves a quarter of the residual for the same moment, and clearing the
    /// override returns the estimate's answer bit for bit.
    ///
    /// This is the ABI half of `trim_residual`'s explicit inertia. The default is
    /// the thin-disc estimate (a documented approximation); a host whose body has a
    /// different mass distribution used to have no way to say so, so its residual
    /// was off by the same factor. The override is stored on the controller and is
    /// read back by [`cosmos_flight_principal_inertia_out`], so the number the trim
    /// publishes and the number the host set are the same number.
    ///
    /// The "a quarter of the residual" statement is the non-tautological one: it is
    /// evaluated at the **same** controls (the override run's own answer) through
    /// the solver's explicit-inertia residual, and the published value is compared
    /// against it. Two separate trim runs cannot be compared directly: scaling the
    /// inertia changes the weighting the damped Gauss–Newton step gives the angular
    /// channels, so the two runs land on different last iterates.
    #[test]
    fn principal_inertia_override_drives_the_published_angular_residual() {
        /// Relative tolerance on the residual laws (two divisions, one square root).
        const RELATIVE_TOLERANCE: f64 = 1.0e-12;

        let world = make_world();
        let body = add_body(world);
        // A non-zero flat-plate area keeps the longitudinal cyclic away from zero, so
        // the angular residual is a real number rather than zero over zero.
        let cfg = CosmosFlightConfig {
            flat_plate_area: 0.3,
            ..config()
        };
        assert_eq!(cosmos_flight_controller_create(world, body, &cfg), 0);

        let rotor = crate::rotor_fixtures::rotor();
        let estimate = airframe_principal_inertia(MASS, &rotor)
            .expect("the fixture airframe has a thin-disc inertia");

        // No override: the read entry publishes the estimate the solver falls back to.
        assert_eq!(published_inertia(world, body), estimate);

        let mut trim = CosmosFlightTrim::default();
        assert_eq!(
            cosmos_flight_trim_level(world, body, 30.0, 100.0, MASS, &mut trim),
            mps_cosmos::error::ERR_UNSUPPORTED,
            "the fixture's level trim is still above the solver's tolerance"
        );
        let estimate_residual = trim.residual_angular;
        assert!(
            estimate_residual.is_finite() && estimate_residual > 0.0,
            "the estimate run must publish a positive angular residual"
        );
        // The published number is the evaluated moment divided by the estimate.
        assert_eq!(
            cosmos_flight_set_controls(world, body, &trim_controls(&trim)),
            0
        );
        let estimate_moment = evaluated_moment(world, body);
        let expected_estimate = angular_residual(estimate_moment, estimate);
        let relative = (estimate_residual - expected_estimate).abs() / expected_estimate;
        assert!(
            relative < RELATIVE_TOLERANCE,
            "the estimate run must publish |moment/estimate| = {expected_estimate}, got \
             {estimate_residual} (relative {relative})"
        );

        // Four times the estimate: stored, read back, and used by the solver.
        let quad = estimate * 4.0;
        assert_eq!(
            cosmos_flight_set_principal_inertia(world, body, quad.x, quad.y, quad.z),
            0
        );
        assert_eq!(
            published_inertia(world, body),
            quad,
            "the read entry must answer the stored override, not the estimate"
        );

        let mut quad_trim = CosmosFlightTrim::default();
        assert_eq!(
            cosmos_flight_trim_level(world, body, 30.0, 100.0, MASS, &mut quad_trim),
            mps_cosmos::error::ERR_UNSUPPORTED
        );
        assert_eq!(
            cosmos_flight_set_controls(world, body, &trim_controls(&quad_trim)),
            0
        );
        let quad_moment = evaluated_moment(world, body);
        let expected_quad = angular_residual(quad_moment, quad);
        let relative = (quad_trim.residual_angular - expected_quad).abs() / expected_quad;
        assert!(
            relative < RELATIVE_TOLERANCE,
            "with the 4x override the published residual must be |moment/override| = \
             {expected_quad}, got {} (relative {relative})",
            quad_trim.residual_angular
        );

        // The residual law at the override run's own controls: the same moment against
        // 4I is exactly a quarter of what it is against I, and the published number is
        // that quarter.
        let tail = tail_rotor_params();
        let atmosphere = ConstantAtmosphere { density: 1.225 };
        let gravity = ConstantGravity { g: 9.81 };
        let target = level_flight_target(30.0, 100.0, MASS);
        let quad_controls = rust_controls(&trim_controls(&quad_trim));
        let residual_at = |inertia| {
            trim_residual(
                &target,
                &rotor,
                &tail,
                &atmosphere,
                &gravity,
                40.0,
                0.3,
                5.4,
                60,
                &quad_controls,
                inertia,
            )
            .expect("the fixture inputs are inside the flight model's domain")
            .1
            .length()
        };
        let against_estimate = residual_at(estimate);
        let against_quad = residual_at(quad);
        let quarter = (against_estimate / 4.0 - against_quad).abs() / against_quad;
        assert!(
            quarter < RELATIVE_TOLERANCE,
            "4x inertia must leave a quarter of the angular residual at the same \
             controls: {against_estimate} rad/s² against I vs {against_quad} rad/s² \
             against 4I (relative {quarter})"
        );
        let published = (quad_trim.residual_angular - against_quad).abs() / against_quad;
        assert!(
            published < RELATIVE_TOLERANCE,
            "the 4x trim must publish the quarter residual {against_quad}, got {} \
             (relative {published})",
            quad_trim.residual_angular
        );

        // Clearing returns the estimate — and the estimate run's answer bit for bit.
        assert_eq!(cosmos_flight_clear_principal_inertia(world, body), 0);
        assert_eq!(
            published_inertia(world, body),
            estimate,
            "clearing must return the read entry to the estimate"
        );
        let mut cleared = CosmosFlightTrim::default();
        assert_eq!(
            cosmos_flight_trim_level(world, body, 30.0, 100.0, MASS, &mut cleared),
            mps_cosmos::error::ERR_UNSUPPORTED
        );
        assert_eq!(
            (
                cleared.residual_angular.to_bits(),
                cleared.collective.to_bits()
            ),
            (estimate_residual.to_bits(), trim.collective.to_bits()),
            "a cleared override must reproduce the estimate run bit for bit"
        );
        cosmos_world_destroy(world);
    }

    /// The three principal-inertia entries validate their inputs: a tensor outside the
    /// principal-inertia domain is refused without landing anywhere, a body without a
    /// controller is `ERR_NOT_FOUND`, a null world or output is `ERR_NULL_POINTER`,
    /// and clearing an absent override is a successful no-op.
    #[test]
    fn principal_inertia_entries_validate_their_inputs() {
        use mps_cosmos::error::{ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER};

        let world = make_world();
        let body = add_body(world);

        // No controller yet: the two setters name it, the read entry answers 0 and
        // leaves the caller's buffer untouched.
        let mut out = [f64::NAN; 3];
        assert_eq!(
            cosmos_flight_set_principal_inertia(world, body, 1.0, 1.0, 1.0),
            ERR_NOT_FOUND
        );
        assert_eq!(
            cosmos_flight_clear_principal_inertia(world, body),
            ERR_NOT_FOUND
        );
        assert_eq!(
            cosmos_flight_principal_inertia_out(world, body, out.as_mut_ptr()),
            0,
            "a body without a controller has no inertia to publish"
        );
        assert_eq!(error_code(), ERR_NOT_FOUND);
        assert!(
            out.iter().all(|value| value.is_nan()),
            "a failed read must not write the buffer, got {out:?}"
        );

        assert_eq!(cosmos_flight_controller_create(world, body, &config()), 0);
        let estimate = airframe_principal_inertia(MASS, &crate::rotor_fixtures::rotor())
            .expect("the fixture airframe has a thin-disc inertia");
        assert_eq!(published_inertia(world, body), estimate);

        // A principal tensor needs every component finite and strictly positive.
        for (ix, iy, iz) in [
            (0.0, 1.0, 1.0),
            (1.0, -2.0, 1.0),
            (1.0, 1.0, 0.0),
            (1.0, 1.0, f64::NAN),
            (f64::INFINITY, 1.0, 1.0),
        ] {
            assert_eq!(
                cosmos_flight_set_principal_inertia(world, body, ix, iy, iz),
                ERR_INVALID_ARGUMENT,
                "({ix}, {iy}, {iz}) is not a principal inertia"
            );
            assert_eq!(
                published_inertia(world, body),
                estimate,
                "a refused write must not land anywhere"
            );
        }

        // Clearing a controller that holds no override is a no-op, not an error.
        assert_eq!(cosmos_flight_clear_principal_inertia(world, body), 0);
        assert_eq!(published_inertia(world, body), estimate);

        // Pointer guards: a null world is `ERR_NULL_POINTER` on all three, and a null
        // output buffer is one on the read entry.
        assert_eq!(
            cosmos_flight_set_principal_inertia(std::ptr::null_mut(), body, 1.0, 1.0, 1.0),
            ERR_NULL_POINTER
        );
        assert_eq!(
            cosmos_flight_clear_principal_inertia(std::ptr::null_mut(), body),
            ERR_NULL_POINTER
        );
        assert_eq!(
            cosmos_flight_principal_inertia_out(std::ptr::null(), body, out.as_mut_ptr()),
            0
        );
        assert_eq!(error_code(), ERR_NULL_POINTER);
        assert_eq!(
            cosmos_flight_principal_inertia_out(world, body, std::ptr::null_mut()),
            0
        );
        assert_eq!(error_code(), ERR_NULL_POINTER);
        cosmos_world_destroy(world);
    }

    /// When no estimate exists — a rotor radius whose squared value overflows — the
    /// read entry reports the failure instead of inventing a tensor, and an override
    /// still works: the override is the one path that does not need the estimate.
    #[test]
    fn an_unestimable_airframe_still_accepts_an_override() {
        use mps_cosmos::error::ERR_INVALID_ARGUMENT;

        let world = make_world();
        let body = add_body(world);
        let overflowing = CosmosFlightConfig {
            main_rotor: CosmosRotorParams {
                radius: 1.0e200,
                ..main_rotor()
            },
            ..config()
        };
        assert_eq!(
            cosmos_flight_controller_create(world, body, &overflowing),
            0,
            "the config is still inside the model's domain: the radius is finite"
        );

        let mut out = [f64::NAN; 3];
        assert_eq!(
            cosmos_flight_principal_inertia_out(world, body, out.as_mut_ptr()),
            0,
            "m*R^2 overflows, so there is no estimate to publish"
        );
        assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
        assert!(
            out.iter().all(|value| value.is_nan()),
            "the unestimable path must not write the buffer, got {out:?}"
        );

        // An override is stored and published without consulting the estimate.
        assert_eq!(
            cosmos_flight_set_principal_inertia(world, body, 2.0, 3.0, 4.0),
            0
        );
        assert_eq!(published_inertia(world, body), Vector::new(2.0, 3.0, 4.0));
        cosmos_world_destroy(world);
    }

    /// [`Trimmer::trim_with_inertia`] is the same solver as [`Trimmer::trim`]: an
    /// override equal to the estimate reproduces the estimate run bit for bit, a
    /// tensor outside the domain is `BadInputs`, and hover ignores the argument
    /// entirely (it reports a zero angular residual by construction).
    #[test]
    fn trim_with_inertia_matches_trim_and_rejects_bad_tensors() {
        use mps_cosmos::flight::TrimError;

        let rotor = crate::rotor_fixtures::rotor();
        let tail = tail_rotor_params();
        let atmosphere = ConstantAtmosphere { density: 1.225 };
        let gravity = ConstantGravity { g: 9.81 };
        let target = level_flight_target(30.0, 100.0, MASS);
        let estimate = airframe_principal_inertia(MASS, &rotor)
            .expect("the fixture airframe has a thin-disc inertia");

        let plain = Trimmer::trim(
            &target,
            &rotor,
            &tail,
            &atmosphere,
            &gravity,
            40.0,
            0.3,
            5.4,
            60,
        )
        .expect("the fixture level trim returns its last iterate");
        let explicit = Trimmer::trim_with_inertia(
            &target,
            &rotor,
            &tail,
            &atmosphere,
            &gravity,
            40.0,
            0.3,
            5.4,
            60,
            Some(estimate),
        )
        .expect("an override equal to the estimate is in the domain");
        assert_eq!(
            (
                explicit.controls.collective.to_bits(),
                explicit.controls.cyclic_lon.to_bits(),
                explicit.controls.cyclic_lat.to_bits(),
                explicit.controls.tail_collective.to_bits(),
                explicit.controls.throttle.to_bits(),
                explicit.residual_lin.to_bits(),
                explicit.residual_ang.to_bits(),
                explicit.iterations,
            ),
            (
                plain.controls.collective.to_bits(),
                plain.controls.cyclic_lon.to_bits(),
                plain.controls.cyclic_lat.to_bits(),
                plain.controls.tail_collective.to_bits(),
                plain.controls.throttle.to_bits(),
                plain.residual_lin.to_bits(),
                plain.residual_ang.to_bits(),
                plain.iterations,
            ),
            "an override equal to the estimate must not change a single bit"
        );

        // A tensor outside the domain is bad input, not a non-convergence.
        for bad in [
            Vector::ZERO,
            Vector::new(-1.0, 1.0, 1.0),
            Vector::new(1.0, f64::NAN, 1.0),
            Vector::new(f64::INFINITY, 1.0, 1.0),
        ] {
            assert!(
                matches!(
                    Trimmer::trim_with_inertia(
                        &target,
                        &rotor,
                        &tail,
                        &atmosphere,
                        &gravity,
                        40.0,
                        0.3,
                        5.4,
                        60,
                        Some(bad),
                    ),
                    Err(TrimError::BadInputs)
                ),
                "{bad:?} is not a principal inertia"
            );
        }

        // Hover does not consume the tensor and does not validate one.
        let hover_rotor = crate::rotor_fixtures::rotor();
        let ignored = Trimmer::trim_with_inertia(
            &mps_cosmos::flight::hover_target(100.0, MASS),
            &hover_rotor,
            &tail,
            &atmosphere,
            &gravity,
            40.0,
            0.0,
            5.4,
            60,
            Some(Vector::new(f64::NAN, 1.0, 1.0)),
        )
        .expect("hover ignores the principal inertia");
        assert_eq!(
            ignored.residual_ang, 0.0,
            "hover reports a zero angular residual by construction"
        );
    }
}
