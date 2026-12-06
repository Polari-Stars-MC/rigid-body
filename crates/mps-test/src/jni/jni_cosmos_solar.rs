//! JNI surface: the two solar-system demos the README teaches.
//!
//! The README's worked lessons need three primitives that had no JNI mirror:
//! registering a natural satellite as a gravity source (`cosmosWorldAddMoon`)
//! and asking for the Hill radius of a given orbit (`cosmosHillRadiusFor`).
//! These tests pin both, and then replay each lesson in miniature so the code a
//! reader copies out of the README is the code the gate runs:
//!
//! - a heliocentric pair whose inner planet must sweep a larger angle per day
//!   than the outer one (the `v = sqrt(mu / r)` relation, observed);
//! - an Earth-Moon pair that must stay bound over a day, with the Hill radius
//!   growing as the satellite gets heavier.
//!
//! Units are SI throughout: metres, seconds, kilograms.

use mps_core::rapier::error::last_error_code;

/// Sun's gravitational parameter (m^3/s^2).
const SUN_GM: f64 = 1.327_124_400_18e20;

fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: the value is only passed to bodies that ignore `_env`.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn class() -> ljni::sys::jclass {
    std::ptr::null_mut()
}

/// A cosmos world with no central body: `dt = 10 s`, Yoshida4, one Verlet
/// substep, no n-body softening.
fn empty_world() -> i64 {
    let world = mps::cosmosWorldCreate(test_env(), class(), 10.0, 8, 1, 2, 1, 0.0);
    assert_ne!(world, 0, "cosmosWorldCreate failed");
    world
}

fn insert(mass: f64, pos: [f64; 3], vel: [f64; 3], radius: f64, world: i64) -> i64 {
    let builder = mps::cosmosSatelliteBuilder(
        test_env(),
        class(),
        mass,
        pos[0],
        pos[1],
        pos[2],
        vel[0],
        vel[1],
        vel[2],
        radius,
    );
    let body = mps::cosmosWorldInsertBody(test_env(), class(), world, builder);
    assert!(body > 0, "cosmosWorldInsertBody returned {body}");
    body
}

fn translation(world: i64, body: i64) -> [f64; 3] {
    let mut out = [f64::NAN; 3];
    assert_ne!(
        mps::cosmosBodyTranslationOut(test_env(), class(), world, body, out.as_mut_ptr() as i64),
        0
    );
    out
}

#[test]
fn add_moon_registers_the_lunar_gravity_source() {
    let world = empty_world();

    // Index 0 is the Moon in `mps_formula`'s MOON table.
    let moon = mps::cosmosWorldAddMoon(test_env(), class(), world, 0);
    assert!(moon >= 0, "the Moon must register as a gravity source");

    // An index past the table is refused, not clamped to the last entry.
    assert_eq!(
        mps::cosmosWorldAddMoon(test_env(), class(), world, 9999),
        -1
    );
    let _ = last_error_code();

    // A null world is refused too.
    assert_eq!(mps::cosmosWorldAddMoon(test_env(), class(), 0, 0), -1);

    mps::cosmosWorldDestroy(test_env(), class(), world);
}

#[test]
fn hill_radius_needs_a_central_body_and_grows_with_the_satellite_mass() {
    let world = empty_world();

    // No central body yet: the entry answers NaN instead of inventing a radius.
    let unset = mps::cosmosHillRadiusFor(test_env(), class(), world, 1, 3.844e8, 0.0549);
    assert!(
        unset.is_nan(),
        "without a central body the Hill radius must be NaN"
    );

    // Earth at the origin, then two satellites at the same orbit but different
    // masses: the heavier one must dominate a larger sphere.
    assert_ne!(
        mps::cosmosWorldSetCentralBody(test_env(), class(), world, 3),
        0,
        "Earth must become the central body"
    );
    let light = insert(
        1.0e20,
        [3.844e8, 0.0, 0.0],
        [0.0, 1022.0, 0.0],
        1.0e6,
        world,
    );
    let heavy = insert(
        1.0e23,
        [3.844e8, 0.0, 0.0],
        [0.0, 1022.0, 0.0],
        1.0e6,
        world,
    );

    let r_light = mps::cosmosHillRadiusFor(test_env(), class(), world, light, 3.844e8, 0.0549);
    let r_heavy = mps::cosmosHillRadiusFor(test_env(), class(), world, heavy, 3.844e8, 0.0549);
    assert!(r_light.is_finite() && r_light > 0.0, "r_light = {r_light}");
    assert!(r_heavy.is_finite() && r_heavy > 0.0, "r_heavy = {r_heavy}");
    assert!(
        r_heavy > r_light,
        "a heavier satellite must dominate a larger Hill sphere: {r_heavy} <= {r_light}"
    );

    // Eccentricity is clamped to 0..=1, so e = 2 collapses the sphere to zero
    // rather than being guessed at, and an unknown body is answered with NaN.
    assert_eq!(
        mps::cosmosHillRadiusFor(test_env(), class(), world, light, 3.844e8, 2.0),
        0.0,
        "e is clamped to 1, which collapses the Hill radius"
    );
    assert!(mps::cosmosHillRadiusFor(test_env(), class(), world, 999_999, 3.844e8, 0.0).is_nan());

    mps::cosmosWorldDestroy(test_env(), class(), world);
}

#[test]
fn heliocentric_demo_inner_planet_sweeps_more_angle() {
    let world = empty_world();
    assert_ne!(
        mps::cosmosWorldSetCentralBody(test_env(), class(), world, 0),
        0,
        "the Sun must become the central body"
    );

    // Two circular orbits: Mercury-like and Earth-like.
    let (r_inner, r_outer) = (5.7909e10, 1.495_98e11);
    let v_inner = (SUN_GM / r_inner).sqrt();
    let v_outer = (SUN_GM / r_outer).sqrt();
    let inner = insert(
        3.301e23,
        [r_inner, 0.0, 0.0],
        [0.0, v_inner, 0.0],
        2.44e6,
        world,
    );
    let outer = insert(
        5.972e24,
        [r_outer, 0.0, 0.0],
        [0.0, v_outer, 0.0],
        6.37e6,
        world,
    );

    // One day at the 10 s step cap: the demo's unit of work. A successful step
    // returns the advanced dt in milliseconds (10 000 here), not 0.
    for _ in 0..8640 {
        assert_eq!(
            mps::cosmosWorldStep(test_env(), class(), world, 10.0),
            10_000,
            "a 10 s step reports 10 000 ms"
        );
    }

    let p_inner = translation(world, inner);
    let p_outer = translation(world, outer);
    let a_inner = p_inner[1].atan2(p_inner[0]).abs();
    let a_outer = p_outer[1].atan2(p_outer[0]).abs();

    // Circular motion: the swept angle is v * t / r, so the inner planet must be
    // ahead. Mercury's day is ~4.1 deg, Earth's ~1.0 deg.
    assert!(
        a_inner > a_outer * 3.0,
        "inner {a_inner} rad should dwarf outer {a_outer} rad"
    );
    assert!(
        a_inner > 0.05 && a_inner < 0.09,
        "inner swept {a_inner} rad"
    );
    assert!(
        a_outer > 0.01 && a_outer < 0.03,
        "outer swept {a_outer} rad"
    );

    // And the radius must be broadly preserved: one day at the 10 s step cap
    // accumulates a small integration error, not a secular drift.
    let r_inner_now = (p_inner[0] * p_inner[0] + p_inner[1] * p_inner[1]).sqrt();
    assert!(
        (r_inner_now - r_inner).abs() / r_inner < 0.01,
        "radius drifted to {r_inner_now}"
    );

    mps::cosmosWorldDestroy(test_env(), class(), world);
}

#[test]
fn earth_moon_demo_stays_bound_over_a_day() {
    let world = empty_world();
    assert_ne!(
        mps::cosmosWorldSetCentralBody(test_env(), class(), world, 3),
        0,
        "Earth must become the central body"
    );
    assert!(mps::cosmosWorldAddMoon(test_env(), class(), world, 0) >= 0);
    assert_ne!(
        mps::cosmosWorldAddCelestial(test_env(), class(), world, 3, 4),
        -1,
        "Earth's spherical-harmonic field must register"
    );

    // The Moon: 384 400 km, 1.022 km/s, 27.3 day period.
    let moon = insert(
        7.342e22,
        [3.844e8, 0.0, 0.0],
        [0.0, 1022.0, 0.0],
        1.7374e6,
        world,
    );
    // GEO satellite for contrast: 42 164 km, 3.075 km/s.
    let geo = insert(
        1000.0,
        [4.2164e7, 0.0, 0.0],
        [0.0, 3074.7, 0.0],
        10.0,
        world,
    );

    for _ in 0..8640 {
        assert_eq!(
            mps::cosmosWorldStep(test_env(), class(), world, 10.0),
            10_000,
            "a 10 s step reports 10 000 ms"
        );
    }

    let p_moon = translation(world, moon);
    let p_geo = translation(world, geo);
    let r_moon = (p_moon[0] * p_moon[0] + p_moon[1] * p_moon[1] + p_moon[2] * p_moon[2]).sqrt();
    let r_geo = (p_geo[0] * p_geo[0] + p_geo[1] * p_geo[1] + p_geo[2] * p_geo[2]).sqrt();

    assert!(
        (r_moon - 3.844e8).abs() / 3.844e8 < 0.05,
        "the Moon escaped or fell: r = {r_moon}"
    );
    assert!(
        r_geo.is_finite() && r_geo > 0.0,
        "GEO position is not finite: {r_geo}"
    );

    // The Moon's Hill sphere around Earth is ~6.2e7 m (a(1-e)(m/3M)^(1/3)), about
    // a sixth of its orbital radius — which is why the Moon stays bound. Earth's
    // own Hill sphere around the Sun is the familiar ~1.5e9 m; the two differ by
    // exactly the cube root of the mass ratio.
    let hill = mps::cosmosHillRadiusFor(test_env(), class(), world, moon, 3.844e8, 0.0549);
    assert!(
        hill.is_finite() && hill > 5.0e7 && hill < 8.0e7,
        "Hill = {hill}"
    );

    mps::cosmosWorldDestroy(test_env(), class(), world);
}
