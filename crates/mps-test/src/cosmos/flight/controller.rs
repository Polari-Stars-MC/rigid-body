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
        cosmos_flight_controller_create, cosmos_flight_controller_destroy,
        cosmos_flight_controller_exists, cosmos_flight_controls_out, cosmos_flight_evaluate,
        cosmos_flight_set_controls, cosmos_flight_step, cosmos_flight_trim_hover,
        cosmos_flight_trim_level, cosmos_satellite_builder, cosmos_world_body_count,
        cosmos_world_create, cosmos_world_destroy, cosmos_world_insert_body,
        cosmos_world_remove_body,
    };
    use mps_formula::error::error_code;
    use mps_formula::ffi::Vec3;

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
}
