//! JNI surface: null-argument guards and builder ownership.
//!
//! These entries read a `T` **by value** out of a caller-supplied `long` buffer
//! (`particle_a`, `material`, ...). A null address used to be dereferenced straight
//! away (`*p::<T>(ptr)`), which faults the whole JVM: the `catch_unwind` in the `jni!`
//! macro cannot catch an access violation, so the process died instead of returning an
//! error code. Every by-value read now goes through `mps-jni`'s `read_arg`, and these
//! tests feed it null on purpose.
//!
//! The builder case is the mirror image: `cosmosBuilderLockTranslations` used to move
//! the builder into a fresh allocation and discard the new address, leaving the
//! Java-side `long` dangling — the next `cosmosBuilderSet*` was a use-after-free and
//! `cosmosBuilderDestroy` a double free.

use mps_core::rapier::error::{ERR_NULL_POINTER, last_error_code};
use mps_core::rapier::ffi::Vec3;

/// The generated entries take `JNIEnv` / `jclass`, but none of the bodies exercised
/// here touches either. `JNIEnv::from_raw` rejects a null pointer, so hand it a
/// dangling (never dereferenced) one. `JNIEnv` is not `Copy`, hence a fresh value per
/// call site.
fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: the value is only ever passed through to bodies that ignore `_env`.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

#[test]
fn fracture_mesh_body_create_rejects_a_null_material_buffer() {
    // `world = 0` too: the material guard runs first, so this stays a material test.
    let handle = mps::fractureMeshBodyCreate(
        test_env(),
        std::ptr::null_mut(),
        0,   // world
        0,   // shape_type
        1.0, // a
        1.0, // b
        1.0, // c
        0.0, // d
        0.0, // tx
        0.0, // ty
        0.0, // tz
        0,   // fragments
        0,   // fragment_count
        0,   // material (null!)
        1,   // connect_fragments
    );

    assert_eq!(handle, -1, "a null material buffer must fail, not fault");
    assert_eq!(
        last_error_code(),
        ERR_NULL_POINTER,
        "the failure must be reported as ERR_NULL_POINTER"
    );
}

#[test]
fn fracture_mesh_body_create_with_voronoi_rejects_a_null_material_buffer() {
    let handle = mps::fractureMeshBodyCreateWithVoronoi(
        test_env(),
        std::ptr::null_mut(),
        0,    // world
        0,    // shape_type
        1.0,  // a
        1.0,  // b
        1.0,  // c
        0.0,  // d
        0.0,  // tx
        0.0,  // ty
        0.0,  // tz
        -1.0, // min_x
        -1.0, // min_y
        -1.0, // min_z
        1.0,  // max_x
        1.0,  // max_y
        1.0,  // max_z
        0,    // seeds
        0,    // seed_count
        0,    // material (null!)
        1,    // connect_fragments
        0.0,  // edge_shrink
    );

    assert_eq!(handle, -1, "a null material buffer must fail, not fault");
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
}

#[test]
fn fracture_griffith_criterion_rejects_a_null_material_buffer() {
    // Returns a boolean (`jbyte`); `0` is the documented failure value.
    let ok = mps::fractureGriffithCriterion(
        test_env(),
        std::ptr::null_mut(),
        1.0e6,  // stress
        1.0e-3, // crack_length
        0,      // material (null!)
        0,      // out_report
    );

    assert_eq!(ok, 0, "a null material buffer must fail, not fault");
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
}

#[test]
fn molecular_pair_entries_reject_null_particle_buffers() {
    let plain = mps::molecularApplyPairForces(
        test_env(),
        std::ptr::null_mut(),
        0,   // world
        0,   // body_a
        0,   // body_b
        0,   // particle_a (null!)
        0,   // particle_b (null!)
        0.1, // coulomb_constant
        1.0, // relative_permittivity
        1.0, // cutoff_radius
        0.0, // softening
        1,   // lennard_jones_enabled
        1,   // coulomb_enabled
        1,   // wake_up
        0,   // out_report
    );
    assert_eq!(plain, 0, "null particle buffers must fail, not fault");
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    let flagged = mps::molecularApplyPairForcesFlag(
        test_env(),
        std::ptr::null_mut(),
        0,
        0,
        0,
        0,
        0,
        0.1,
        1.0,
        1.0,
        0.0,
        1,
        1,
        1,
        0,
    );
    assert_eq!(flagged, 0, "null particle buffers must fail, not fault");
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
}

#[test]
fn builder_handle_survives_lock_translations_and_stays_usable() {
    let class = std::ptr::null_mut();
    let dt = 1.0 / 60.0;

    let world = mps::cosmosWorldCreate(test_env(), class, dt, 4, 0, 0, 1, 0.0);
    assert!(world > 0, "world creation must succeed");

    // Two identical builders, both starting at the origin with 10 m/s along +x.
    let locked =
        mps::cosmosSatelliteBuilder(test_env(), class, 1.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.5);
    let free =
        mps::cosmosSatelliteBuilder(test_env(), class, 1.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.5);
    assert!(locked > 0 && free > 0, "builder allocation must succeed");

    // Before the fix the lock call freed this allocation and threw the new address
    // away, so every call below operated on a dangling pointer.
    mps::cosmosBuilderLockTranslations(test_env(), class, locked);
    mps::cosmosBuilderSetLinearDamping(test_env(), class, locked, 0.0);

    let h_locked = mps::cosmosWorldInsertBody(test_env(), class, world, locked);
    let h_free = mps::cosmosWorldInsertBody(test_env(), class, world, free);
    assert!(
        h_locked > 0 && h_free > 0,
        "insertion must succeed for both builders"
    );

    for _ in 0..60 {
        assert!(
            mps::cosmosWorldStep(test_env(), class, world, dt) > 0,
            "every step must be accepted"
        );
    }

    let mut p_locked = Vec3 {
        x: f64::NAN,
        y: f64::NAN,
        z: f64::NAN,
    };
    let mut p_free = Vec3 {
        x: f64::NAN,
        y: f64::NAN,
        z: f64::NAN,
    };
    let wrote_locked = mps::cosmosBodyTranslationOut(
        test_env(),
        class,
        world,
        h_locked,
        &mut p_locked as *mut Vec3 as i64,
    );
    let wrote_free = mps::cosmosBodyTranslationOut(
        test_env(),
        class,
        world,
        h_free,
        &mut p_free as *mut Vec3 as i64,
    );
    assert_eq!(wrote_locked, 1, "locked body translation must be readable");
    assert_eq!(wrote_free, 1, "free body translation must be readable");

    // These bodies are the *same* builder configuration, so they must agree bit for
    // bit: the point of the test is that the handle survived the lock call at all.
    //
    // Deliberately NOT asserted: that the locked body stays put. `CosmosWorld::step`
    // advances dynamic bodies itself and never reads rapier's `locks`, so
    // `lock_translations` is a stored-but-unenforced flag on both ABI surfaces. That
    // behaviour is a separate defect; pinning it here would enshrine it.
    assert!(
        p_locked.x.is_finite() && p_free.x.is_finite(),
        "both trajectories must stay finite: locked = {}, free = {}",
        p_locked.x,
        p_free.x
    );
    assert_eq!(
        p_locked.x.to_bits(),
        p_free.x.to_bits(),
        "an unenforced lock must not change the integration result"
    );

    mps::cosmosWorldDestroy(test_env(), class, world);
}
