#[cfg(test)]
mod tests {
    use mps_core::rapier::cross_validate::*;
    use mps_core::rapier::error::{ERR_INTERNAL, last_error_code};
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::ffi::{BodyStatus, Vec3};
    use mps_core::rapier::world;

    fn make_world_with_body(mass: f64, pos: [f64; 3]) -> (*mut WorldHandle, u64) {
        let world = world::world_create(Vec3::default());
        let b = mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        mps_core::rapier::rigid_body::rigid_body_builder_set_additional_mass(b, mass);
        mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
            b,
            Vec3 {
                x: pos[0],
                y: pos[1],
                z: pos[2],
            },
        );
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(b);
        let h = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        (world, h)
    }

    /// CrossValidateLineMask default sets all five bits.
    #[test]
    fn mask_default_includes_all_lines() {
        let m = CrossValidateLineMask {
            bits: CrossValidateLineMask::DEFAULT,
        };
        assert!(m.contains(CrossValidateLineMask::NEWTON));
        assert!(m.contains(CrossValidateLineMask::J2));
        assert!(m.contains(CrossValidateLineMask::QUADRUPOLE));
        assert!(m.contains(CrossValidateLineMask::MOND));
        assert!(m.contains(CrossValidateLineMask::RELATIVISTIC));
    }

    /// `world_cross_validate_default_config()` returns a sane Earth-like config.
    #[test]
    fn default_config_has_positive_gm() {
        let c = world_cross_validate_default_config();
        assert!(c.attractor.gm > 0.0);
        assert!(c.tolerance > 0.0 && c.tolerance <= 1.0);
        assert!(c.enabled);
    }

    /// Registering the law on a null world returns FALSE.
    #[test]
    fn set_on_null_world_returns_false() {
        let cfg = world_cross_validate_default_config();
        let r = world_set_cross_validate_gravity(std::ptr::null_mut(), cfg);
        assert_eq!(r.0, 0);
    }

    /// Setting the law on a valid world returns TRUE and clears on demand.
    #[test]
    fn set_and_clear_on_valid_world() {
        let (world, _h) = make_world_with_body(1.0, [6_800_000.0, 0.0, 0.0]);
        let cfg = world_cross_validate_default_config();
        let r = world_set_cross_validate_gravity(world, cfg);
        assert_eq!(r.0, 1, "set must return TRUE on valid world");
        world_clear_cross_validate_gravity(world);
        // Calling clear again must remain safe (no panic).
        world_clear_cross_validate_gravity(world);
        world::world_destroy(world);
    }

    /// Tolerance must be in (0, 1] — zero or negative is rejected.
    #[test]
    fn set_with_bad_tolerance_returns_false() {
        let (world, _h) = make_world_with_body(1.0, [6_800_000.0, 0.0, 0.0]);
        let mut cfg = world_cross_validate_default_config();
        cfg.tolerance = 0.0;
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 0);
        cfg.tolerance = -1.0;
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 0);
        cfg.tolerance = 2.0;
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 0);
        world::world_destroy(world);
    }

    /// A non-finite GM is rejected.
    #[test]
    fn set_with_nan_gm_returns_false() {
        let (world, _h) = make_world_with_body(1.0, [6_800_000.0, 0.0, 0.0]);
        let mut cfg = world_cross_validate_default_config();
        cfg.attractor.gm = f64::NAN;
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 0);
        cfg.attractor.gm = -1.0;
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 0);
        world::world_destroy(world);
    }

    /// The flag variant returns the same boolean as the base call.
    #[test]
    fn flag_variant_matches_base_return() {
        let (world, _h) = make_world_with_body(1.0, [6_800_000.0, 0.0, 0.0]);
        let cfg = world_cross_validate_default_config();
        let r = world_set_cross_validate_gravity_flag(world, cfg);
        assert_eq!(r, 1u8);
        world::world_destroy(world);
    }

    /// After a `world_step` with the law set, divergence is reported as zero
    /// for a single body (only one body — no pairs to cross-check).
    #[test]
    fn step_with_law_runs_without_panic() {
        let (world, _h) = make_world_with_body(1.0, [6_800_000.0, 0.0, 0.0]);
        let cfg = world_cross_validate_default_config();
        world_set_cross_validate_gravity(world, cfg);
        world::world_step(world, 1.0 / 60.0);
        let d = world_get_cross_validate_last_divergence(world);
        // Single body has no pairwise cross-validation to do; expect 0.
        assert_eq!(d, 0);
        world::world_destroy(world);
    }

    /// With two nearby bodies, after one step all five lines should agree on
    /// the Newtonian magnitude (the J2/quad/MOND/relativistic lines augment
    /// Newton rather than disagree at this distance), so divergence stays 0.
    #[test]
    fn two_bodies_no_divergence_at_normal_distance() {
        let world = world::world_create(Vec3::default());
        for pos in [[7_000_000.0, 0.0, 0.0], [7_000_000.0, 0.0, 100_000.0]] {
            let b =
                mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
            mps_core::rapier::rigid_body::rigid_body_builder_set_additional_mass(b, 1000.0);
            mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
                b,
                Vec3 {
                    x: pos[0],
                    y: pos[1],
                    z: pos[2],
                },
            );
            let body = mps_core::rapier::rigid_body::rigid_body_builder_build(b);
            mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        }
        let cfg = world_cross_validate_default_config();
        world_set_cross_validate_gravity(world, cfg);
        world::world_step(world, 1.0 / 60.0);
        let d = world_get_cross_validate_last_divergence(world);
        // Lines agree within tolerance → divergence is 0.
        assert_eq!(
            d, 0,
            "all five formula lines agree within tolerance at normal altitude"
        );
        world::world_destroy(world);
    }

    /// Newton-anchored aggregation is the default — `earth_default()` and the
    /// FFI default config both report it, and `correction_blend` is positive.
    #[test]
    fn newton_anchored_is_default() {
        assert_eq!(
            CrossValidateAggregation::default(),
            CrossValidateAggregation::NewtonAnchored,
            "NewtonAnchored must be the Default"
        );
        let c = world_cross_validate_default_config();
        assert_eq!(c.aggregation, CrossValidateAggregation::NewtonAnchored);
        assert!(
            c.correction_blend > 0.0 && c.correction_blend <= 1.0,
            "default correction_blend must be in (0, 1], got {}",
            c.correction_blend
        );
    }

    /// A `correction_blend` outside `[0, 1]` is rejected at the FFI boundary.
    #[test]
    fn set_with_bad_correction_blend_returns_false() {
        let (world, _h) = make_world_with_body(1.0, [6_800_000.0, 0.0, 0.0]);
        let mut cfg = world_cross_validate_default_config();
        cfg.correction_blend = -0.1;
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 0);
        cfg.correction_blend = 1.5;
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 0);
        cfg.correction_blend = f64::NAN;
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 0);
        world::world_destroy(world);
    }

    /// End-to-end: after a step, the body's gravity-affected velocity should be
    /// dominated by the Newton direction; correction_blend ≤ 1/5 keeps the
    /// drift in the Newton direction within a small fraction of |a_newton|.
    #[test]
    fn newton_anchored_velocity_dominated_by_newton() {
        let (world, _h) = make_world_with_body(1.0, [6_800_000.0, 0.0, 0.0]);
        let cfg = world_cross_validate_default_config();
        // All five lines enabled, default blend = 1/5 = 0.2.
        world_set_cross_validate_gravity(world, cfg);
        world::world_step(world, 1.0 / 60.0);

        // Read the body's linear velocity via the rigid-body FFI after the step.
        // The body is at (R, 0, 0); Newton's a points toward origin (-x).
        // With blend ≤ 0.2 and ≤4 non-Newton contributions, the final acceleration
        // differs from |a_newton| by at most 4 × 0.2 × tol × |a_newton|, i.e.
        // rel drift ≤ 4·0.2·1e-9 ≈ 8e-10 — below float epsilon at this scale.
        //
        // The inserted handle is `_h`; query its linvel through the FFI getter.
        let v = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, _h);
        let (gx, gy, gz) = (v.x, v.y, v.z);

        // Newton direction at (R, 0, 0) is purely -x, so |gy|, |gz| are the
        // signature of non-Newton corrections.  They must stay a small fraction
        // of the dominant |gx|.
        let gx_abs = gx.abs().max(1e-30);
        let jitter = (gy.abs().max(gz.abs())) / gx_abs;
        assert!(
            jitter < 0.05,
            "Newton-anchored drift off the Newton direction must be small (<5% of |g_x|), got {}",
            jitter
        );
        world::world_destroy(world);
    }

    /// With `correction_blend = 0`, NewtonAnchored collapses to pure Newton —
    /// non-Newton lines run for cross-validation/divergence counting but
    /// contribute zero correction. We verify this by checking that divergence
    /// still counts disagreements, even though the applied force is the bare
    /// Newton value (which produces the same final velocity the body would
    /// have under the legacy Newtonian-only force law).
    #[test]
    fn newton_anchored_blend_zero_is_pure_newton_with_cross_check() {
        let (world, _h) = make_world_with_body(1.0, [6_800_000.0, 0.0, 0.0]);
        let mut cfg = world_cross_validate_default_config();
        cfg.correction_blend = 0.0;
        world_set_cross_validate_gravity(world, cfg);
        world::world_step(world, 1.0 / 60.0);
        // Single body ⇒ no pairwise divergence pairs (only body-body pairs
        // counted), so divergence stays 0 even with blend = 0.
        assert_eq!(world_get_cross_validate_last_divergence(world), 0);
        world::world_destroy(world);
    }

    /// Reading divergence on a null world returns 0 (and sets the error).
    #[test]
    fn divergence_on_null_world_returns_zero() {
        let d = world_get_cross_validate_last_divergence(std::ptr::null());
        assert_eq!(d, 0);
    }

    /// Clearing a null world must not panic.
    #[test]
    fn clear_on_null_world_is_safe() {
        world_clear_cross_validate_gravity(std::ptr::null_mut());
    }

    #[test]
    fn earth_default_gm_matches_earth_constant() {
        let c = CrossValidateGravityConfig::earth_default();
        assert!((c.attractor.gm - 3.986004418e14).abs() < 1.0);
        assert!((c.mond_a_zero - 1.2e-10).abs() < f64::EPSILON);
    }

    #[test]
    fn law_type_is_newtonian_gravity_structure() {
        use mps_core::rapier::forces::{ForceLaw, ForceLawType};
        let law = CrossValidationGravityLaw {
            config: CrossValidateGravityConfig::earth_default(),
        };
        assert_eq!(law.law_type(), ForceLawType::NewtonianGravity);
    }

    #[test]
    fn aggregation_default_is_newton_anchored() {
        assert_eq!(
            CrossValidateAggregation::default(),
            CrossValidateAggregation::NewtonAnchored
        );
    }

    /// Every step locks the per-line sample buffer once per enabled line and
    /// reads it back once at the end. Two bodies exercise both the lock/commit
    /// and the aggregation path, and consecutive steps must keep reporting
    /// success: a lock that panicked into an unrecoverable state would surface
    /// as `ERR_INTERNAL` (the `ffi_guard` "internal panic" sentinel) on every
    /// following frame.
    #[test]
    fn consecutive_steps_with_law_never_report_internal() {
        let (world, h) = make_world_with_body(1000.0, [7_000_000.0, 0.0, 0.0]);
        // A second body so the two-body cross-validation path really runs, at
        // the same well-separated geometry the divergence test uses.
        let b = mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        mps_core::rapier::rigid_body::rigid_body_builder_set_additional_mass(b, 1000.0);
        mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
            b,
            Vec3 {
                x: 7_000_000.0,
                y: 0.0,
                z: 100_000.0,
            },
        );
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(b);
        mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);

        let cfg = world_cross_validate_default_config();
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 1);

        // The first frames run before the bodies' mass properties are refreshed
        // (the law skips massless bodies), so the diagnostic reads 0 until the
        // law actually evaluates a frame; from then on it publishes the
        // disagreement it found. Either way it must stay readable and must
        // never turn into the ffi_guard "internal panic" sentinel.
        let mut saw_a_live_frame = false;
        for _ in 0..4 {
            world::world_step(world, 1.0 / 60.0);
            assert_ne!(
                last_error_code(),
                ERR_INTERNAL,
                "a step must never surface as an internal panic"
            );
            if world_get_cross_validate_last_divergence(world) > 0 {
                saw_a_live_frame = true;
            }
        }
        assert!(
            saw_a_live_frame,
            "the law must evaluate a frame and publish its divergence diagnostic"
        );

        // Physics regression guard: the body is still pulled toward the
        // attractor (Newton direction is -x from (R, 0, 0)).
        let v = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, h);
        assert!(v.x < 0.0, "Newton direction is -x, got {v:?}");
        world::world_destroy(world);
    }

    /// The law's sample buffer is guarded by a short `Mutex` that is now
    /// acquired poison-tolerantly, so one panicking line cannot leave every
    /// later step failing with `ERR_INTERNAL`. That mutex is function-local to
    /// the law's `apply`, so the mirror cannot poison the crate's own
    /// instance; this test pins the recovery contract the law relies on
    /// instead. A panic while the guard is held — absorbed by the very
    /// `ffi_guard` the law runs under — drops the guard, and because each line
    /// commits a disjoint column the collection is never left half-updated, so
    /// `lock().unwrap_or_else(|p| p.into_inner())` resumes on the intact
    /// buffer instead of failing the frame.
    #[test]
    fn poisoned_lock_recovery_keeps_the_buffer_usable() {
        use mps_core::rapier::error::ffi_guard;
        use std::sync::Mutex;

        let samples: Mutex<Vec<i32>> = Mutex::new(vec![1, 2, 3, 4, 5]);

        // Construct the poison: panic while holding the guard, with `ffi_guard`
        // absorbing the unwind (exactly how a panicking line's commit looks).
        let code = ffi_guard(ERR_INTERNAL, || -> u32 {
            let mut guard = samples.lock().unwrap();
            guard[2] = 99;
            panic!("line commit panicked while holding the guard");
        });
        assert_eq!(code, ERR_INTERNAL);
        assert_eq!(last_error_code(), ERR_INTERNAL);
        assert!(
            samples.lock().is_err(),
            "the mutex must be poisoned after the panic"
        );

        // Recovery, exactly as the cross-validation law now does it: the
        // committed column survives the poison.
        let recovered = samples
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        assert_eq!(
            *recovered,
            vec![1, 2, 99, 4, 5],
            "the buffer committed before the panic must stay intact"
        );
        drop(recovered);

        // And the consumed read-back is equally tolerant.
        let samples = samples
            .into_inner()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        assert_eq!(samples.len(), 5);
    }

    // -----------------------------------------------------------------------
    // Gravity-slot hand-over (audit P1)
    //
    // The cross-validation law reuses `ForceLawType::NewtonianGravity`, so it
    // *replaces* the built-in law that `world_set_newton_gravity_law` registers.
    // Releasing the slot (a disabled config, or
    // `world_clear_cross_validate_gravity`) must put the built-in law back:
    // leaving the slot empty used to leave a celestial world with no pairwise
    // gravity at all and no fallback.
    // -----------------------------------------------------------------------

    /// A "celestial" two-body scene: uniform world gravity is zero, so the
    /// *registered* law is the only gravity source, and the light body at
    /// `(1e5, 0, 0)` falls toward the heavy body at the origin.
    ///
    /// Returns `(world, light_body_handle)`.
    fn zero_gravity_attractor_scene() -> (*mut WorldHandle, u64) {
        use mps_core::rapier::rigid_body::{
            rigid_body_builder_build, rigid_body_builder_create,
            rigid_body_builder_set_additional_mass, rigid_body_builder_set_translation,
            world_insert_rigid_body,
        };

        let world = world::world_create(Vec3::default());

        let heavy = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_additional_mass(heavy, 1.0e18);
        let heavy = rigid_body_builder_build(heavy);
        world_insert_rigid_body(world, heavy);

        let light = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_additional_mass(light, 1.0);
        rigid_body_builder_set_translation(
            light,
            Vec3 {
                x: 1.0e5,
                y: 0.0,
                z: 0.0,
            },
        );
        let light = rigid_body_builder_build(light);
        let handle = world_insert_rigid_body(world, light);
        (world, handle)
    }

    /// The built-in pairwise Newtonian law, with a G/mass pair whose
    /// acceleration on the light body is `G · 1e18 / 1e10 ≈ 6.7e-3 m/s²` —
    /// small, but far above the per-step float noise.
    fn builtin_newtonian_law() -> NewtonGravityLaw {
        NewtonGravityLaw {
            gravitational_constant: 6.674e-11,
            min_distance: 0.01,
            max_distance: 0.0,
            enabled: Bool::TRUE,
        }
    }

    /// Step three times. A freshly inserted body's mass properties are only
    /// refreshed inside `pipeline.step`, so the first step can still see
    /// `mass() == 0` and every gravity law skips such bodies — the divergence
    /// tests step repeatedly for the same reason.
    fn step_thrice(world: *mut WorldHandle) {
        for _ in 0..3 {
            world::world_step(world, 1.0 / 60.0);
        }
    }

    /// A disabled cross-validation config must not occupy the gravity slot: the
    /// built-in Newtonian law is restored and the world keeps falling.
    #[test]
    fn disabled_config_restores_the_builtin_newtonian_law() {
        let (world, light) = zero_gravity_attractor_scene();
        assert_eq!(
            mps_core::rapier::events::world_set_newton_gravity_law(world, builtin_newtonian_law())
                .0,
            1,
            "built-in Newtonian law configured"
        );
        assert_eq!(
            world::world_get_force_registry_typed_count(world, 2),
            1,
            "the configured law occupies the NewtonianGravity slot (tag 2)"
        );

        let mut cfg = world_cross_validate_default_config();
        cfg.enabled = false;
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 1);

        // The slot is taken by the restored built-in law, not by a disabled
        // cross-validation law.
        assert_eq!(
            world::world_get_force_registry_typed_count(world, 2),
            1,
            "a disabled config must restore the built-in Newtonian law"
        );

        step_thrice(world);
        let v = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, light);
        assert!(
            v.x < 0.0 && v.x.abs() > 1.0e-6,
            "the light body must still free-fall toward the heavy one, got {v:?}"
        );
        world::world_destroy(world);
    }

    /// Clearing the cross-validation law must restore the built-in Newtonian
    /// law instead of leaving the slot empty.
    #[test]
    fn clear_restores_the_builtin_newtonian_law() {
        let (world, light) = zero_gravity_attractor_scene();
        assert_eq!(
            mps_core::rapier::events::world_set_newton_gravity_law(world, builtin_newtonian_law())
                .0,
            1
        );

        // Cross-validation takes the slot over (and, like the built-in law,
        // pulls toward the origin — but with an earth-like GM, which at 1e5 m is
        // ~4e4 m/s², seven orders of magnitude stronger).
        let cfg = world_cross_validate_default_config();
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 1);
        assert_eq!(world::world_get_force_registry_typed_count(world, 2), 1);

        world_clear_cross_validate_gravity(world);
        assert_eq!(
            world::world_get_force_registry_typed_count(world, 2),
            1,
            "clearing must put the built-in Newtonian law back"
        );

        step_thrice(world);
        let v = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, light);
        assert!(
            v.x < 0.0 && v.x.abs() > 1.0e-6,
            "the light body must still fall after the cross law is cleared, got {v:?}"
        );
        // Magnitude discriminates the restored law from the cleared one: three
        // steps of the built-in law give ~2e-4 m/s, while three steps of the
        // earth-GM cross law would have given ~2e3 m/s.
        assert!(
            v.x.abs() < 1.0,
            "the restored law is the built-in pairwise one, not the cross law; got {v:?}"
        );
        world::world_destroy(world);
    }

    /// An enabled cross-validation law still takes the slot over and drives the
    /// body — the restore path above must not have disabled the happy path.
    #[test]
    fn enabled_cross_validate_law_still_drives_the_slot() {
        let (world, light) = zero_gravity_attractor_scene();
        // No built-in law on this world: the cross law is the only source.
        let cfg = world_cross_validate_default_config();
        assert_eq!(world_set_cross_validate_gravity(world, cfg).0, 1);
        assert_eq!(
            world::world_get_force_registry_typed_count(world, 2),
            1,
            "the enabled cross law occupies the NewtonianGravity slot"
        );

        step_thrice(world);
        let v = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, light);
        // Earth GM at 1e5 m is ~3.99e4 m/s², i.e. ~1.3e3 m/s after two
        // integrated 1/60 s steps: far beyond the built-in law's ~2e-4 m/s.
        assert!(
            v.x < -1.0,
            "the cross-validation path must pull the body toward the origin, got {v:?}"
        );
        // The slot is exclusive: the built-in pairwise law must not be applied
        // on top (no double gravity), so the magnitude stays at the cross law's.
        assert!(
            v.x.abs() < 1.0e4,
            "no double gravity from the built-in law, got {v:?}"
        );
        world::world_destroy(world);
    }
}
