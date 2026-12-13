//! JNI surface: the flight-controller lifecycle and the principal-inertia override it exposes.
//!
//! `cosmosFlightControllerCreate` is the Java half of `cosmos_flight_controller_create`, a C
//! entry that takes the published `CosmosFlightConfig` **by pointer**. The JNI entry cannot hand
//! Java a pointer into a struct whose layout the host would have to reproduce, so it takes the
//! struct field for field (two rotors of eight fields plus the seven controller scalars, in
//! `include/cosmos.h`'s declaration order) and rebuilds it on the stack. Before that entry
//! existed, a Java host could not attach a controller at all, so the principal-inertia entries
//! could only ever answer their "no controller" failures.
//!
//! What the tests below pin:
//!
//! - a valid configuration really attaches a controller (`exists` answers true), and a second
//!   create **replaces** it — the C entry's documented contract, observable because a replace-
//!   ment starts without the principal-inertia override the previous controller held;
//! - a refused configuration and an unknown body are refused with the C status codes and store
//!   nothing (a later `exists` still answers false);
//! - the two counts (`n_blades`, `stations`) are `u32` on the C side, so a negative Java `int` is
//!   refused instead of wrapping;
//! - destroy is not idempotent (a second destroy is `ERR_NOT_FOUND`) and a null / forged world
//!   never reaches a dereference.

use mps_core::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK, last_error_clear,
    last_error_code,
};

/// The mass `cosmosSatelliteBuilder` gives the body in these tests (kg). The thin-disc estimate a
/// controller without an override reports is built from this and the configured main-rotor radius.
const MASS: f64 = 1000.0;

/// A valid airframe in the C struct's order, so one `create` call reads as one configuration.
///
/// Both rotors start as `rotor_fixtures::rotor()` (5.4 m, two blades, 0.20 m chord), the same
/// uniform-pitch symmetric rotor the native flight suite flies.
#[derive(Clone, Copy)]
struct Airframe {
    main_radius: f64,
    main_blades: i32,
    main_chord: f64,
    main_hinge_offset: f64,
    main_lift_slope: f64,
    main_zero_lift_alpha: f64,
    main_profile_cd0: f64,
    main_cd_k: f64,
    tail_radius: f64,
    tail_blades: i32,
    tail_chord: f64,
    tail_hinge_offset: f64,
    tail_lift_slope: f64,
    tail_zero_lift_alpha: f64,
    tail_profile_cd0: f64,
    tail_cd_k: f64,
    rotor_omega: f64,
    flat_plate_area: f64,
    tail_boom: f64,
    dt: f64,
    stations: i32,
    air_density: f64,
    gravity: f64,
}

impl Airframe {
    /// The fixture rotor on both shafts, 40 rad/s, 0.5 m^2 flat plate, 5 m boom, 1.225 kg/m^3 at
    /// 9.81 m/s^2 — every field inside `FlightConfig::valid`'s domain.
    fn helicopter() -> Self {
        let rotor = crate::rotor_fixtures::rotor();
        Self {
            main_radius: rotor.radius,
            main_blades: rotor.n_blades as i32,
            main_chord: rotor.chord,
            main_hinge_offset: rotor.hinge_offset,
            main_lift_slope: rotor.lift_slope,
            main_zero_lift_alpha: rotor.zero_lift_alpha,
            main_profile_cd0: rotor.profile_cd0,
            main_cd_k: rotor.cd_k,
            tail_radius: rotor.radius,
            tail_blades: rotor.n_blades as i32,
            tail_chord: rotor.chord,
            tail_hinge_offset: rotor.hinge_offset,
            tail_lift_slope: rotor.lift_slope,
            tail_zero_lift_alpha: rotor.zero_lift_alpha,
            tail_profile_cd0: rotor.profile_cd0,
            tail_cd_k: rotor.cd_k,
            rotor_omega: 40.0,
            flat_plate_area: 0.5,
            tail_boom: 5.0,
            dt: 1.0e-2,
            stations: 8,
            air_density: 1.225,
            gravity: 9.81,
        }
    }

    /// The same airframe with a different main-rotor radius: the thin-disc estimate scales with
    /// `R^2`, which makes the replacement visible through the inertia read-back.
    fn with_main_radius(radius: f64) -> Self {
        Self {
            main_radius: radius,
            ..Self::helicopter()
        }
    }
}

/// A dangling (never dereferenced) `JNIEnv`; every entry exercised here ignores `_env`.
fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: only passed through to bodies that ignore `_env`.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn class() -> ljni::sys::jclass {
    std::ptr::null_mut()
}

/// One cosmos world with one 1000 kg body inserted, returned as `(world, body)`.
fn world_with_body() -> (i64, i64) {
    let world = mps::cosmosWorldCreate(test_env(), class(), 1.0, 4, 0, 1, 1, 0.0);
    assert_ne!(world, 0, "cosmosWorldCreate must succeed");
    let builder =
        mps::cosmosSatelliteBuilder(test_env(), class(), MASS, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5);
    assert!(builder > 0, "the satellite builder must allocate");
    let body = mps::cosmosWorldInsertBody(test_env(), class(), world, builder);
    assert!(body > 0, "the body must insert into the world");
    (world, body)
}

/// Forward one airframe to the JNI create entry.
fn create(world: i64, body: i64, airframe: &Airframe) -> i32 {
    mps::cosmosFlightControllerCreate(
        test_env(),
        class(),
        world,
        body,
        airframe.main_radius,
        airframe.main_blades,
        airframe.main_chord,
        airframe.main_hinge_offset,
        airframe.main_lift_slope,
        airframe.main_zero_lift_alpha,
        airframe.main_profile_cd0,
        airframe.main_cd_k,
        airframe.tail_radius,
        airframe.tail_blades,
        airframe.tail_chord,
        airframe.tail_hinge_offset,
        airframe.tail_lift_slope,
        airframe.tail_zero_lift_alpha,
        airframe.tail_profile_cd0,
        airframe.tail_cd_k,
        airframe.rotor_omega,
        airframe.flat_plate_area,
        airframe.tail_boom,
        airframe.dt,
        airframe.stations,
        airframe.air_density,
        airframe.gravity,
    )
}

fn exists(world: i64, body: i64) -> bool {
    mps::cosmosFlightControllerExists(test_env(), class(), world, body) != 0
}

/// The inertia in effect, or `None` when the entry refused to write three values.
fn inertia_in_effect(world: i64, body: i64) -> Option<[f64; 3]> {
    let mut out = [f64::NAN; 3];
    match mps::cosmosFlightPrincipalInertiaOut(
        test_env(),
        class(),
        world,
        body,
        out.as_mut_ptr() as i64,
    ) {
        3 => Some(out),
        _ => None,
    }
}

/// The thin-disc estimate a controller without an override reports: `m*R^2/4` transverse on both
/// body axes and `m*R^2/2` axial (same expression order as `airframe_principal_inertia`).
fn thin_disc_estimate(radius: f64) -> [f64; 3] {
    let r2 = radius * radius;
    let transverse = MASS * r2 / 4.0;
    let axial = MASS * r2 / 2.0;
    [transverse, transverse, axial]
}

#[test]
fn flight_controller_lifecycle_attaches_replaces_and_destroys() {
    let (world, body) = world_with_body();

    assert_eq!(
        create(world, body, &Airframe::helicopter()),
        0,
        "a valid configuration must attach a controller"
    );
    assert!(exists(world, body), "the body must now have a controller");
    assert_eq!(
        last_error_code(),
        ERR_OK,
        "attaching must leave the error slot clean"
    );

    // The override is what the trim solver consumes, so prove it survives the round trip bit for
    // bit before using it to observe the replacement below.
    assert_eq!(
        mps::cosmosFlightSetPrincipalInertia(test_env(), class(), world, body, 4.0e5, 4.0e5, 8.0e5),
        0,
        "a controller with a positive tensor must accept the override"
    );
    assert_eq!(
        inertia_in_effect(world, body),
        Some([4.0e5, 4.0e5, 8.0e5]),
        "the read-back must be the stored override"
    );

    // A second create *replaces* the controller (the C entry's documented contract), and the
    // replacement starts with zeroed pilot inputs and no inertia override. That is what makes the
    // replacement observable: the estimate of the new 2 m rotor is reported instead of 4e5/8e5.
    assert_eq!(
        create(world, body, &Airframe::with_main_radius(2.0)),
        0,
        "a second create must replace the controller, not be refused"
    );
    assert!(exists(world, body), "a replacement keeps the body flown");
    assert_eq!(
        inertia_in_effect(world, body),
        Some(thin_disc_estimate(2.0)),
        "a replacement must start without the previous override"
    );

    assert_eq!(
        mps::cosmosFlightControllerDestroy(test_env(), class(), world, body),
        0,
        "destroying an attached controller must succeed"
    );
    assert!(!exists(world, body), "the controller must be gone");

    let mut untouched = [f64::NAN; 3];
    assert_eq!(
        mps::cosmosFlightPrincipalInertiaOut(
            test_env(),
            class(),
            world,
            body,
            untouched.as_mut_ptr() as i64,
        ),
        0,
        "a body without a controller has no inertia in effect"
    );
    assert_eq!(
        last_error_code(),
        ERR_NOT_FOUND,
        "the read must name the missing controller"
    );
    assert!(
        untouched.iter().all(|value| value.is_nan()),
        "a failed read must leave the out buffer untouched"
    );

    assert_eq!(
        mps::cosmosFlightControllerDestroy(test_env(), class(), world, body),
        ERR_NOT_FOUND as i32,
        "a second destroy must report that there is nothing to dispose"
    );

    mps::cosmosWorldDestroy(test_env(), class(), world);
}

#[test]
fn flight_controller_create_refuses_an_invalid_body_and_config() {
    let (world, body) = world_with_body();

    // A handle that names no live body: the C entry answers ERR_NOT_FOUND and stores nothing.
    assert_eq!(
        create(world, 0, &Airframe::helicopter()),
        ERR_NOT_FOUND as i32,
        "an unknown body must be refused"
    );
    assert!(!exists(world, 0), "no controller may exist for it");

    // One station has no spanwise integral, so the flight model refuses the configuration.
    let mut one_station = Airframe::helicopter();
    one_station.stations = 1;
    assert_eq!(
        create(world, body, &one_station),
        ERR_INVALID_ARGUMENT as i32,
        "stations = 1 is outside the blade-element model's domain"
    );
    assert!(
        !exists(world, body),
        "a refused configuration must store nothing"
    );

    // The C side spells `stations` as `u32`; a negative Java `int` is refused at the JNI boundary
    // instead of wrapping to 4294967295 stations.
    last_error_clear();
    let mut negative_stations = Airframe::helicopter();
    negative_stations.stations = -5;
    assert_eq!(
        create(world, body, &negative_stations),
        ERR_INVALID_ARGUMENT as i32,
        "a negative station count must be refused"
    );
    assert_eq!(
        last_error_code(),
        ERR_INVALID_ARGUMENT,
        "the negative count must be named as an invalid argument"
    );

    // A non-finite rotor field is outside the domain too (the C entry checks the whole struct).
    let mut non_finite = Airframe::helicopter();
    non_finite.main_radius = f64::NAN;
    assert_eq!(
        create(world, body, &non_finite),
        ERR_INVALID_ARGUMENT as i32,
        "a NaN radius must be refused"
    );
    assert!(!exists(world, body), "nothing may have been stored");

    // None of the refusals damaged the world: the same body still accepts a valid configuration.
    assert_eq!(
        create(world, body, &Airframe::helicopter()),
        0,
        "a valid configuration must still attach after the refusals"
    );
    assert!(exists(world, body));

    assert_eq!(
        mps::cosmosFlightControllerDestroy(test_env(), class(), world, 0),
        ERR_NOT_FOUND as i32,
        "destroying the controller of an unknown body must be refused"
    );

    mps::cosmosWorldDestroy(test_env(), class(), world);
}

#[test]
fn flight_controller_entries_reject_null_and_forged_worlds() {
    let forged: i64 = 0x0001_0000;

    last_error_clear();
    assert_eq!(
        create(0, 0, &Airframe::helicopter()),
        ERR_NULL_POINTER as i32,
        "a null world must be refused"
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // A forged handle is blanked by the `cw` guard and reported once; the C entry then names the
    // null it received, so the final code is the C null path's.
    last_error_clear();
    assert_eq!(
        create(forged, 0, &Airframe::helicopter()),
        ERR_NULL_POINTER as i32,
        "a forged world must never be dereferenced"
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    last_error_clear();
    assert_eq!(
        mps::cosmosFlightControllerDestroy(test_env(), class(), forged, 1),
        ERR_NULL_POINTER as i32,
        "a forged world must never be written through"
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // `exists` documents absence as the answer, not an error: a null world leaves the slot alone.
    last_error_clear();
    assert!(!exists(0, 1), "a null world has no controller to report");
    assert_eq!(
        last_error_code(),
        ERR_OK,
        "absence must not be reported as an error"
    );

    // A forged handle is still reported by the guard even though the answer stays `false`.
    last_error_clear();
    assert!(!exists(forged, 1), "a forged world has no controllers");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
}

/// Counts the C side spells as `u32` must never be produced from a negative Java `int`.
///
/// `cosmosRecordingFrameCount` turns its `items` argument into a `&[f64]` of exactly that length
/// (`slice::from_raw_parts`), so an `as u32` cast of `-1` would build a four-billion-slot slice
/// over the caller's blob: an out-of-bounds read the `catch_unwind` panic barrier cannot catch.
/// `cosmosWorldRegisterStellarGravity` is the other shape of the same bug: `0` is a *meaningful*
/// value there ("all stars"), so substituting 0 for a negative would quietly register every
/// source instead of refusing the call.
#[test]
fn jni_counts_reject_negative_values() {
    let (world, _body) = world_with_body();

    // A live two-slot blob: a valid count would read it, so a refused count must answer 0 *and*
    // name the reason instead of reaching the pointer at all.
    let blob = [0.0f64, 0.0];
    last_error_clear();
    assert_eq!(
        mps::cosmosRecordingFrameCount(test_env(), class(), blob.as_ptr() as i64, -1),
        0,
        "a negative item count must not answer a frame count"
    );
    assert_eq!(
        last_error_code(),
        ERR_INVALID_ARGUMENT,
        "a negative item count must be named as an invalid argument"
    );

    last_error_clear();
    assert_eq!(
        mps::cosmosWorldRegisterStellarGravity(test_env(), class(), world, -1),
        ERR_INVALID_ARGUMENT as i32,
        "a negative star count must be refused with the status code"
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // Zero still means "all stars", and the refusal above must not have changed that: with no
    // nearby-star frames built this registers none, which is a success answer, not a failure.
    last_error_clear();
    assert_eq!(
        mps::cosmosWorldRegisterStellarGravity(test_env(), class(), world, 0),
        0,
        "n = 0 must still mean all stars, not invalid"
    );
    assert_eq!(
        last_error_code(),
        ERR_OK,
        "a zero star count is a request, not an error"
    );

    mps::cosmosWorldDestroy(test_env(), class(), world);
}
