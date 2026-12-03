//! End-to-end tests for the Pacejka-style tire model layered on the ray-cast
//! vehicle controller.

#[cfg(test)]
mod tests {
    use mps_core::rapier::error::{
        ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK,
        last_error_code,
    };
    use mps_core::rapier::ffi::{Bool, ShapeDesc, ShapeType, Vec3, WorldHandle};
    use mps_core::rapier::tire_model::{
        tire_model_create, tire_model_get_forces, tire_model_remove, tire_model_set_params,
        tire_model_update,
    };
    use mps_core::rapier::vehicle::{
        vehicle_controller_add_wheel, vehicle_controller_create, vehicle_controller_set_brake,
        vehicle_controller_set_engine_force, vehicle_controller_update,
    };
    use mps_core::rapier::world::{world_create, world_destroy};

    fn v3(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }

    fn make_world() -> *mut WorldHandle {
        world_create(v3(0.0, -9.81, 0.0))
    }

    /// A chassis + 4 wheels (corners, suspension down -Y, axle along -Z),
    /// floating in free space — no floor, so wheels are airborne and the
    /// static-load fallback drives the tire model.
    fn make_car(world: *mut WorldHandle) -> u32 {
        let chassis = ShapeDesc {
            shape_type: ShapeType::Cuboid as u32,
            a: 1.0,
            b: 0.3,
            c: 2.0,
            ..Default::default()
        };
        let id = vehicle_controller_create(world, chassis, v3(0.0, 20.0, 0.0));
        assert_ne!(id, u32::MAX);
        for x in [-0.9f64, 0.9] {
            for z in [-1.5f64, 1.5] {
                let idx = vehicle_controller_add_wheel(
                    world,
                    id,
                    v3(x, 0.0, z),
                    v3(0.0, -1.0, 0.0),
                    v3(0.0, 0.0, -1.0),
                    0.3,    // suspension rest length
                    0.4,    // wheel radius
                    24.0,   // suspension stiffness
                    0.8,    // damping compression
                    0.8,    // damping relaxation
                    1.5,    // friction slip
                    0.3,    // max suspension travel
                    6000.0, // max suspension force
                    0.5,    // side friction stiffness
                );
                assert_ne!(idx, u32::MAX);
            }
        }
        id
    }

    #[test]
    fn tire_model_create_requires_vehicle() {
        let world = make_world();
        assert_eq!(tire_model_create(world, 999, 4), u32::MAX);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn tire_model_create_validates_wheel_count() {
        let world = make_world();
        let vehicle = make_car(world);
        assert_eq!(tire_model_create(world, vehicle, 0), u32::MAX);
        assert_eq!(last_error_code(), ERR_CAPACITY);
        assert_eq!(tire_model_create(world, vehicle, 33), u32::MAX);
        assert_eq!(last_error_code(), ERR_CAPACITY);

        let id = tire_model_create(world, vehicle, 4);
        assert_ne!(id, u32::MAX);
        assert_eq!(last_error_code(), ERR_OK);
        assert_eq!(tire_model_remove(world, id), Bool::TRUE);
        assert_eq!(tire_model_remove(world, id), Bool::TRUE); // idempotent
        world_destroy(world);
    }

    #[test]
    fn tire_model_set_params_validates_input() {
        let world = make_world();
        let vehicle = make_car(world);
        let id = tire_model_create(world, vehicle, 4);
        assert_ne!(id, u32::MAX);

        assert_eq!(
            tire_model_set_params(world, id, 0, 1.4, 1.3, 0.12, 0.15, 0.85, 1.2),
            Bool::TRUE
        );
        // Wheel index out of range.
        assert_eq!(
            tire_model_set_params(world, id, 4, 1.4, 1.3, 0.12, 0.15, 0.85, 1.2),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // Non-physical parameter (zero peak friction).
        assert_eq!(
            tire_model_set_params(world, id, 0, 0.0, 1.3, 0.12, 0.15, 0.85, 1.2),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // Unknown tire model.
        assert_eq!(
            tire_model_set_params(world, 987654, 0, 1.4, 1.3, 0.12, 0.15, 0.85, 1.2),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn tire_model_update_reports_zero_forces_at_rest() {
        let world = make_world();
        let vehicle = make_car(world);
        let id = tire_model_create(world, vehicle, 4);
        assert_ne!(id, u32::MAX);

        assert_eq!(
            vehicle_controller_update(world, vehicle, 1.0 / 60.0),
            Bool::TRUE
        );
        assert_eq!(tire_model_update(world, id, 1.0 / 60.0), Bool::TRUE);

        let mut fx = 0.0;
        let mut fy = 0.0;
        for wheel in 0..4 {
            assert_eq!(
                tire_model_get_forces(world, id, wheel, &mut fx, &mut fy),
                Bool::TRUE
            );
            assert_eq!(fx, 0.0, "wheel {wheel} at rest must have no drive force");
            assert_eq!(fy, 0.0, "wheel {wheel} at rest must have no side force");
        }
        assert_eq!(last_error_code(), ERR_OK);
        world_destroy(world);
    }

    #[test]
    fn tire_model_engine_force_produces_longitudinal_force() {
        let world = make_world();
        let vehicle = make_car(world);
        let id = tire_model_create(world, vehicle, 4);
        assert_ne!(id, u32::MAX);

        assert_eq!(
            vehicle_controller_set_engine_force(world, vehicle, 0, 1000.0),
            Bool::TRUE
        );
        assert_eq!(
            vehicle_controller_update(world, vehicle, 1.0 / 60.0),
            Bool::TRUE
        );
        assert_eq!(tire_model_update(world, id, 1.0 / 60.0), Bool::TRUE);

        let mut fx = 0.0;
        let mut fy = 0.0;
        assert_eq!(
            tire_model_get_forces(world, id, 0, &mut fx, &mut fy),
            Bool::TRUE
        );
        assert!(
            fx > 0.0,
            "a driven wheel must produce positive longitudinal force, got {fx}"
        );
        // The force must saturate at the friction-ellipse cap, i.e. stay
        // bounded by peak μ · load^α · ellipse factor (well below 1e4 here).
        assert!(fx < 1.0e4, "force must stay bounded, got {fx}");
        world_destroy(world);
    }

    #[test]
    fn tire_model_brake_locks_wheels() {
        let world = make_world();
        let vehicle = make_car(world);
        let id = tire_model_create(world, vehicle, 4);
        assert_ne!(id, u32::MAX);

        // Spin the wheels up first.
        assert_eq!(
            vehicle_controller_set_engine_force(world, vehicle, 0, 2000.0),
            Bool::TRUE
        );
        assert_eq!(
            vehicle_controller_update(world, vehicle, 1.0 / 60.0),
            Bool::TRUE
        );
        assert_eq!(tire_model_update(world, id, 1.0 / 60.0), Bool::TRUE);

        // Full brake locks them: slip ratio becomes negative (wheel slower
        // than the road) and the longitudinal force opposes the motion.
        assert_eq!(
            vehicle_controller_set_brake(world, vehicle, 0, 1.0e9),
            Bool::TRUE
        );
        assert_eq!(
            vehicle_controller_update(world, vehicle, 1.0 / 60.0),
            Bool::TRUE
        );
        assert_eq!(tire_model_update(world, id, 1.0 / 60.0), Bool::TRUE);

        let mut fx = 0.0;
        let mut fy = 0.0;
        assert_eq!(
            tire_model_get_forces(world, id, 0, &mut fx, &mut fy),
            Bool::TRUE
        );
        assert!(fx <= 0.0, "a locked wheel must not drive, got {fx}");
        world_destroy(world);
    }

    #[test]
    fn tire_model_get_forces_validates_input() {
        let world = make_world();
        let vehicle = make_car(world);
        let id = tire_model_create(world, vehicle, 4);
        assert_ne!(id, u32::MAX);
        assert_eq!(tire_model_update(world, id, 1.0 / 60.0), Bool::TRUE);

        let mut fx = 0.0;
        let mut fy = 0.0;
        // Wheel index out of range.
        assert_eq!(
            tire_model_get_forces(world, id, 4, &mut fx, &mut fy),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // Null out pointers.
        assert_eq!(
            tire_model_get_forces(world, id, 0, std::ptr::null_mut(), std::ptr::null_mut()),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        // Invalid dt.
        assert_eq!(tire_model_update(world, id, 0.0), Bool::FALSE);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // Unknown tire model.
        assert_eq!(tire_model_update(world, 987654, 1.0 / 60.0), Bool::FALSE);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn tire_model_null_world_is_rejected() {
        assert_eq!(tire_model_create(std::ptr::null_mut(), 0, 4), u32::MAX);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        assert_eq!(
            tire_model_update(std::ptr::null_mut(), 0, 1.0 / 60.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }
    // ── Dimensional/physical invariants (ROADMAP historical defect #2) ─────────────────────

    /// Drive stably for `steps` steps and return the last `(fx, fy)` of the given wheel.
    ///
    /// **Multiple steps are required**: the slip ratio is a **state variable** (integrated step by step from `engine_force`); in a single step
    /// the wheel speed has not built up yet and the force is almost unrelated to the engine force. This was only discovered while writing these tests
    /// - the first version used one step and every assertion fell through.
    fn drive_steps(mu: f64, engine_force: f64, steps: u32) -> (f64, f64) {
        let dt = 1.0 / 60.0;
        let world = make_world();
        let vehicle = make_car(world);
        let id = tire_model_create(world, vehicle, 4);
        assert_ne!(id, u32::MAX);
        assert_eq!(
            tire_model_set_params(world, id, 0, mu, mu, 0.12, 0.15, 1.0, 1.0),
            Bool::TRUE
        );
        assert_eq!(
            vehicle_controller_set_engine_force(world, vehicle, 0, engine_force),
            Bool::TRUE
        );
        for _ in 0..steps {
            assert_eq!(vehicle_controller_update(world, vehicle, dt), Bool::TRUE);
            assert_eq!(tire_model_update(world, id, dt), Bool::TRUE);
        }
        let mut fx = 0.0;
        let mut fy = 0.0;
        assert_eq!(
            tire_model_get_forces(world, id, 0, &mut fx, &mut fy),
            Bool::TRUE
        );
        world_destroy(world);
        (fx, fy)
    }

    /// **Dimensional check**: the longitudinal force must be **linearly** proportional to `peak_mu_long`.
    ///
    /// The historical defect recorded in ROADMAP is "the tyre force has the wrong dimensions". A dimensional error usually shows up as a factor with the wrong
    /// power - `μ²`, a missing multiplication by `μ`, or `μ` put into an exponent.
    ///
    /// Criterion: `F(μ=1.4) / F(μ=0.7)` must equal exactly **2**.
    /// Using `μ²` gives 4; a missing `μ` gives 1.
    ///
    /// The load factor and slip are identical between the two settings (same scene, same engine force), so the only
    /// variable is `μ`.
    #[test]
    fn tire_longitudinal_force_scales_linearly_with_peak_mu() {
        let (f_low, _) = drive_steps(0.7, 3.0e4, 30);
        let (f_high, _) = drive_steps(1.4, 3.0e4, 30);
        assert!(
            f_low > 1e-6,
            "there should be drive force at low μ, got {f_low}"
        );
        let ratio = f_high / f_low;
        assert!(
            (ratio - 2.0).abs() < 1e-9,
            "longitudinal force should be linear in peak_mu: F(1.4)/F(0.7) = {ratio}, expected 2"
        );
    }

    /// **Coulomb limit**: `|Fx| ≤ μ · Fz_max`, `Fz_max = max_suspension_force = 6000 N`.
    ///
    /// Tyre force cannot exceed "friction coefficient x maximum normal load" - that is the definition of Coulomb friction.
    /// This catches "forgot to clamp": an unclamped implementation lets the drive force grow without bound with the engine force.
    #[test]
    fn tire_force_stays_below_the_coulomb_cap() {
        const MAX_SUSPENSION_FORCE: f64 = 6000.0;
        for mu in [0.7, 1.0, 1.4] {
            let (fx, fy) = drive_steps(mu, 1.0e6, 30);
            let cap = mu * MAX_SUSPENSION_FORCE;
            assert!(
                fx.abs() <= cap * 1.000_001,
                "μ={mu}: |Fx| = {fx:.3} N exceeds the Coulomb limit {cap:.3} N"
            );
            assert!(
                fy.abs() <= cap * 1.000_001,
                "μ={mu}: |Fy| = {fy:.3} N exceeds the Coulomb limit {cap:.3} N"
            );
        }
    }

    /// **Saturation**: engine force x100 leaves the longitudinal force almost unchanged.
    ///
    /// This is the signature behaviour of the Magic Formula and of every real tyre: once in the friction-saturation regime,
    /// the drive force is determined by `μ` and the normal load and is **independent** of the engine output.
    ///
    /// If the implementation does not clamp, the force is proportional to the engine force - the ratio approaches 100.
    #[test]
    fn tire_force_saturates_and_becomes_independent_of_engine_force() {
        let (f_small, _) = drive_steps(1.0, 600.0, 60);
        let (f_big, _) = drive_steps(1.0, 60_000.0, 60);
        assert!(
            f_small > 1e-6,
            "there should be drive force at a small engine force, got {f_small}"
        );

        // Saturation: the two are close (20% difference allowed - the slip is still evolving slowly).
        let ratio = f_big / f_small;
        assert!(
            (ratio - 1.0).abs() < 0.2,
            "after x100 engine force the force should be almost unchanged (saturation), actual ratio {ratio} ({f_small} → {f_big})"
        );
    }

    /// **Braking drops the force back to zero** (the correct behaviour for a locked stationary wheel), and **never produces positive force** along the way.
    ///
    /// ## This verifies one specific (and easily misunderstood) physical scene
    ///
    /// This file's `make_car` suspends the whole car in **free space** (no floor, no horizontal force applied to the chassis),
    /// so the vehicle speed is always 0. In that situation:
    ///
    /// * drive → the wheel spins in place, `slip > 0`, producing positive force
    /// * full brake → the wheel speed goes to zero, `slip = 0`, and the force falls back to **0**
    ///
    /// **This is not a bug**: real "slip braking" (the car faster than the wheel, `slip < 0`) needs the chassis to actually be
    /// moving, and this file's test harness does not apply tyre forces to the chassis (that is the caller's job, see the module docs).
    ///
    /// So this line checks that braking has the correct **sign direction** (the force never turns positive) and ends at zero.
    /// **The slip-braking regime (`slip < 0`) is not covered** - recorded honestly.
    #[test]
    fn tire_braking_returns_force_to_zero_without_going_positive() {
        const MAX_SUSPENSION_FORCE: f64 = 6000.0;
        let mu = 1.0;
        let dt = 1.0 / 60.0;

        let world = make_world();
        let vehicle = make_car(world);
        let id = tire_model_create(world, vehicle, 4);
        assert_ne!(id, u32::MAX);
        assert_eq!(
            tire_model_set_params(world, id, 0, mu, mu, 0.12, 0.15, 1.0, 1.0),
            Bool::TRUE
        );

        let read_fx = || {
            let mut fx = 0.0;
            let mut fy = 0.0;
            assert_eq!(
                tire_model_get_forces(world, id, 0, &mut fx, &mut fy),
                Bool::TRUE
            );
            fx
        };

        // Drive for 30 steps to build up slip.
        assert_eq!(
            vehicle_controller_set_engine_force(world, vehicle, 0, 3.0e4),
            Bool::TRUE
        );
        for _ in 0..30 {
            assert_eq!(vehicle_controller_update(world, vehicle, dt), Bool::TRUE);
            assert_eq!(tire_model_update(world, id, dt), Bool::TRUE);
        }
        let fx_drive = read_fx();
        assert!(
            fx_drive > 1e-6,
            "the drive phase should produce positive force, got {fx_drive}"
        );

        // Full brake, then run 60 more steps.
        assert_eq!(
            vehicle_controller_set_engine_force(world, vehicle, 0, 0.0),
            Bool::TRUE
        );
        assert_eq!(
            vehicle_controller_set_brake(world, vehicle, 0, 1.0e9),
            Bool::TRUE
        );
        let cap = mu * MAX_SUSPENSION_FORCE;
        let mut last = f64::NAN;
        for step in 0..60 {
            assert_eq!(vehicle_controller_update(world, vehicle, dt), Bool::TRUE);
            assert_eq!(tire_model_update(world, id, dt), Bool::TRUE);
            last = read_fx();
            assert!(
                last <= 1e-9,
                "braking step {step} produced positive force {last} - braking must never drive the wheel"
            );
            assert!(
                last.abs() <= cap * 1.000_001,
                "braking force exceeds the Coulomb limit"
            );
        }

        // After locking at standstill the force must return to zero.
        assert!(
            last.abs() < 1e-6,
            "with the wheel locked and vehicle speed zero the longitudinal force should be zero, got {last}"
        );

        world_destroy(world);
    }
}
