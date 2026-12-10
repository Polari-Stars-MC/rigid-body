//! JNI surface: the anvilkit bridge, the pure Tyndall calculators and the
//! neural-bounds builder.
//!
//! The bridge entries exist only when `mps-jni` is built with `anvilkit-bridge`,
//! which the `jni` feature of this crate now turns on. The tests pin:
//!
//! - the dense-id contract of a soft body spawned through the bridge (id 0 is
//!   success, a missing entity is -1);
//! - the constraint create/remove round trip, which is the path that used to
//!   free the joint builder twice;
//! - a second `anvilKitAppDestroy` reporting failure instead of freeing twice;
//! - the material calculators rejecting a null buffer;
//! - one pure Tyndall calculator and one neural-bounds builder, both reached
//!   through the Java names.

use mps_core::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, last_error_clear, last_error_code,
};
use mps_core::rapier::ffi::{HertzContactReport, MaterialProperties, StressStrainReport};

fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: the value is only passed to bodies that ignore `_env`.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn class() -> ljni::sys::jclass {
    std::ptr::null_mut()
}

fn material() -> MaterialProperties {
    MaterialProperties {
        density: 2.0,
        friction: 0.6,
        restitution: 0.3,
        youngs_modulus: 2.0e11,
        poisson_ratio: 0.3,
        thermal_expansion: 1.2e-5,
    }
}

fn spawn(app: i64, x: f64, y: f64, z: f64) -> i64 {
    mps::anvilKitAppSpawnBody(test_env(), class(), app, x, y, z, 0.0, 0.0, 0.0, 1.0, 0)
}

#[test]
fn anvilkit_jni_soft_body_uses_dense_ids() {
    let app = mps::anvilKitAppCreate(test_env(), class());
    assert_ne!(app, -1);
    let world = mps::worldCreate(test_env(), class(), 0.0, -9.81, 0.0);
    assert_ne!(world, 0);

    let entity = spawn(app, 1.0, 2.0, 3.0);
    assert_ne!(entity, -1, "the entity bits are a handle");

    let soft =
        mps::anvilKitAppSpawnSoftBody(test_env(), class(), app, world, entity, 1.0, 80.0, 1.0, 0);
    assert_eq!(soft, 0, "the first soft body of a world is dense id 0");
    assert_eq!(
        mps::anvilKitAppEntityToSoftBody(test_env(), class(), app, entity),
        soft
    );

    last_error_clear();
    assert_eq!(
        mps::anvilKitAppEntityToSoftBody(test_env(), class(), app, -1),
        -1,
        "a bogus entity is the failure sentinel, not id 0"
    );

    mps::anvilKitAppDestroy(test_env(), class(), app);
    mps::worldDestroy(test_env(), class(), world);
}

#[test]
fn anvilkit_jni_constraint_round_trip_and_second_destroy() {
    let app = mps::anvilKitAppCreate(test_env(), class());
    let world = mps::worldCreate(test_env(), class(), 0.0, -9.81, 0.0);
    let a = spawn(app, 0.0, 5.0, 0.0);
    let b = spawn(app, 0.0, 4.0, 0.0);
    assert_eq!(
        mps::anvilKitAppSyncToWorld(test_env(), class(), app, world),
        2
    );

    for _ in 0..4 {
        let constraint = mps::anvilKitAppCreateConstraint(
            test_env(),
            class(),
            app,
            world,
            a,
            b,
            0,
            0.0,
            1.0,
            0.0,
            0.0,
            0.0,
            1,
        );
        assert_ne!(constraint, -1);
        assert_ne!(
            mps::anvilKitAppConstraintToJoint(test_env(), class(), app, constraint),
            -1
        );
        assert_eq!(
            mps::anvilKitAppRemoveConstraint(test_env(), class(), app, world, constraint, 1),
            1
        );
        assert_eq!(
            mps::anvilKitAppConstraintToJoint(test_env(), class(), app, constraint),
            -1,
            "a removed constraint no longer resolves"
        );
    }

    mps::anvilKitAppDestroy(test_env(), class(), app);
    last_error_clear();
    mps::anvilKitAppDestroy(test_env(), class(), app);
    assert_eq!(
        last_error_code(),
        ERR_INVALID_ARGUMENT,
        "a second destroy must be reported, not a double free"
    );
    mps::worldDestroy(test_env(), class(), world);
}

#[test]
fn anvilkit_material_entries_reject_a_null_buffer() {
    last_error_clear();
    assert_eq!(
        mps::materialStressStrainLinear(test_env(), class(), 0, 0.001, 10.0, 0),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    let value = material();
    let mut report = StressStrainReport::default();
    assert_eq!(
        mps::materialStressStrainLinear(
            test_env(),
            class(),
            &value as *const MaterialProperties as i64,
            0.001,
            10.0,
            &mut report as *mut StressStrainReport as i64,
        ),
        1
    );
    assert!(report.stress > 0.0);

    last_error_clear();
    assert_eq!(
        mps::materialHertzContactForce(test_env(), class(), 0, 0, 0.5, 0.5, 0.001, 0.2, 10.0, 0,),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    let mut hertz = HertzContactReport::default();
    assert_eq!(
        mps::materialHertzContactForce(
            test_env(),
            class(),
            &value as *const MaterialProperties as i64,
            &value as *const MaterialProperties as i64,
            0.5,
            0.5,
            0.001,
            0.2,
            10.0,
            &mut hertz as *mut HertzContactReport as i64,
        ),
        1
    );
    assert!(hertz.normal_force > 0.0);

    let rebound =
        mps::materialElasticCollisionRelativeSpeed(test_env(), class(), -5.0, value.restitution);
    assert!(rebound > 0.0);
}

#[test]
fn tyndall_size_parameter_and_neural_builder_round_trip() {
    let mut out = 0.0f64;
    assert_eq!(
        mps::tyndallSizeParameter(
            test_env(),
            class(),
            1.0e-6,
            5.5e-7,
            &mut out as *mut f64 as i64,
        ),
        1
    );
    assert!(out.is_finite() && out > 0.0);

    last_error_clear();
    assert_eq!(
        mps::tyndallSizeParameter(test_env(), class(), 1.0e-6, 5.5e-7, 0),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    let weights = [0.0f64; 4];
    let builder = mps::colliderBuilderCreateNeuralBounds(
        test_env(),
        class(),
        0.0,
        0.0,
        0.0,
        1.0,
        0.5,
        1.5,
        0.0,
        0.0,
        0.0,
        1.0,
        8,
        0,
        0,
        0,
        0.1,
        0.02,
        weights.as_ptr() as i64,
        weights.len() as i32,
    );
    assert_ne!(builder, -1, "a zero-layer network builds a collider");
    mps::colliderBuilderDestroy(test_env(), class(), builder);
}

#[test]
fn acoustic_propagation_factor_zero_density_is_silent() {
    let mut out = 0.0f64;
    assert_eq!(
        mps::acousticPropagationFactor(
            test_env(),
            class(),
            0.0,
            343.0,
            &mut out as *mut f64 as i64
        ),
        0,
        "density 0 does not propagate sound"
    );

    let mut factor = 0.0f64;
    assert_eq!(
        mps::acousticPropagationFactor(
            test_env(),
            class(),
            1.2,
            343.0,
            &mut factor as *mut f64 as i64,
        ),
        1
    );
    assert!(factor.is_finite() && factor > 0.0);
}
