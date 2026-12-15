//! `mps_cosmos::orbit_diagnostics` tests -- formula checks for the read-only orbit diagnostics.

#[cfg(test)]
use mps_cosmos::ffi::{
    cosmos_eccentricity_vector, cosmos_kozai_period, cosmos_mean_motion, cosmos_mean_motion_ratio,
};
#[cfg(test)]
use mps_cosmos::orbit_diagnostics::{
    eccentricity_vector, kozai_period, mean_motion, mean_motion_ratio,
};
#[cfg(test)]
use mps_formula::celestial_data::{CelestialBodyId, G, SUN_GM, get_celestial_body};
#[cfg(test)]
use mps_formula::error::{ERR_INVALID_ARGUMENT, ERR_OK, clear_error, error_code};
#[cfg(test)]
use mps_formula::ffi::Vec3;
#[cfg(test)]
use rapier3d::prelude::Vector;

#[test]
fn mean_motion_earth_like_matches_one_year() {
    let earth = get_celestial_body(CelestialBodyId::Earth);
    let a = 1.0 * mps_formula::celestial_data::AU; // 1 AU
    let n = mean_motion(SUN_GM, a);
    let period = 2.0 * std::f64::consts::PI / n;
    // Earth's orbit is ~365.25 days = 3.15576e7 s; allow 1%.
    let year = 365.25 * 86400.0;
    assert!(
        (period / year - 1.0).abs() < 0.01,
        "period={period} year={year}"
    );
    // Reference earth so it is not unused (a side check on GM consistency).
    assert!(earth.gm > 0.0);
}

#[test]
fn mean_motion_ratio_two_to_one_for_a_scaling() {
    // n is proportional to a^{-3/2}; with a2 = a1 * 2^{+2/3} (a2 > a1 -> n2 < n1) the ratio n1/n2 = 2.
    let a1 = 1.0e11;
    let a2 = a1 * 2.0f64.powf(2.0 / 3.0);
    let r = mean_motion_ratio(SUN_GM, a1, SUN_GM, a2);
    assert!((r - 2.0).abs() < 1e-9, "MMR 2:1 ratio={r}");
    // Same a and same GM -> 1.
    assert!((mean_motion_ratio(SUN_GM, a1, SUN_GM, a1) - 1.0).abs() < 1e-12);
}

#[test]
fn eccentricity_vector_zero_for_circular() {
    // Circular orbit: for any r with tangential v = sqrt(GM/r) the e_vec magnitude should be 0.
    let gm = 1.0e14_f64;
    let r_mag = 5.0e6_f64;
    let v = (gm / r_mag).sqrt(); // circular-orbit speed
    let pos = Vector::new(r_mag, 0.0, 0.0);
    let vel = Vector::new(0.0, v, 0.0);
    let e = eccentricity_vector(pos, vel, gm);
    let e_mag = (e.x * e.x + e.y * e.y + e.z * e.z).sqrt();
    assert!(e_mag < 1e-9, "circular e={e_mag}");
}

#[test]
fn eccentricity_vector_magnitude_equals_e_at_periapsis() {
    // Ellipse with a=1e7 and e=0.5: at periapsis r=a(1-e)=5e6 and v points along +y (counter-clockwise).
    let gm = 1.0e14_f64;
    let a = 1.0e7_f64;
    let e_tgt = 0.5_f64;
    let r_mag = a * (1.0 - e_tgt);
    let v = ((gm * (1.0 + e_tgt)) / (a * (1.0 - e_tgt))).sqrt();
    let pos = Vector::new(r_mag, 0.0, 0.0);
    let vel = Vector::new(0.0, v, 0.0);
    let e_vec = eccentricity_vector(pos, vel, gm);
    let e_mag = (e_vec.x * e_vec.x + e_vec.y * e_vec.y + e_vec.z * e_vec.z).sqrt();
    assert!(
        (e_mag - e_tgt).abs() < 1e-9,
        "e_vec.mag={e_mag} want {e_tgt}"
    );
    // The periapsis direction should be +x.
    assert!(e_vec.x > 0.99 * e_tgt && e_vec.y.abs() < 1e-6 && e_vec.z.abs() < 1e-6);
}

#[test]
fn kozai_period_positive_and_scales_with_geometry() {
    let m_primary = 5.972e24_f64; // Earth
    let m_tertiary = 1.989e30_f64; // Sun
    let a_in = 3.84e8_f64; // Moon-Earth distance
    let a_out = 1.496e11_f64; // Sun-Earth distance
    let e_out = 0.0167_f64;
    let p1 = kozai_period(a_in, a_out, e_out, m_primary, m_tertiary);
    assert!(p1 > 0.0 && p1.is_finite(), "kozai p={p1}");
    // Geometric scaling: doubling a_out gives P_out proportional to a_out^1.5 and a_term to a_out^3 -> the total to a_out^4.5.
    let p2 = kozai_period(a_in, 2.0 * a_out, e_out, m_primary, m_tertiary);
    let expected_ratio = 2.0f64.powf(4.5);
    assert!(
        (p2 / p1 - expected_ratio).abs() < 1e-6,
        "kozai scaling p2/p1={} want {expected_ratio}",
        p2 / p1
    );
    // Invalid input returns 0.
    assert_eq!(kozai_period(0.0, a_out, e_out, m_primary, m_tertiary), 0.0);
    assert_eq!(kozai_period(a_in, a_out, e_out, m_primary, 0.0), 0.0);
}

#[test]
fn g_constant_sanity() {
    // Reference G so the import is used and the magnitude is right.
    const { assert!(G > 6.0e-11 && G < 7.0e-11) };
}

#[test]
fn diagnostics_bound_finite_extreme_and_degenerate_inputs() {
    assert!((mean_motion(1e300, 1e200) / 1e-150 - 1.0).abs() < 1e-12);
    assert_eq!(mean_motion(f64::MAX, f64::MIN_POSITIVE), 0.0);
    assert_eq!(
        mean_motion_ratio(f64::MAX, f64::MIN_POSITIVE, f64::MAX, f64::MIN_POSITIVE),
        1.0
    );
    assert_eq!(
        mean_motion_ratio(f64::MAX, f64::MIN_POSITIVE, f64::MIN_POSITIVE, f64::MAX),
        0.0
    );
    for r in [
        Vector::ZERO,
        Vector::new(f64::NAN, 1.0, 0.0),
        Vector::splat(1e200),
    ] {
        assert_eq!(
            eccentricity_vector(r, Vector::new(0.0, 1e200, 0.0), 1.0),
            Vector::ZERO
        );
    }
    assert_eq!(kozai_period(1e-100, 1e100, 0.0, 1e30, 1e30), 0.0);
    assert_eq!(kozai_period(1.0, 1.0, f64::NAN, 1.0, 1.0), 0.0);
}

#[test]
fn ffi_diagnostics_reject_unrepresentable_results_without_writing() {
    let mut scalar = -42.0;
    assert_eq!(
        cosmos_mean_motion(f64::MAX, f64::MIN_POSITIVE, &mut scalar),
        ERR_INVALID_ARGUMENT
    );
    assert_eq!(scalar, -42.0);
    assert_eq!(
        cosmos_mean_motion(f64::MAX, f64::MIN_POSITIVE, std::ptr::null_mut()),
        ERR_INVALID_ARGUMENT
    );
    assert_eq!(
        cosmos_mean_motion_ratio(
            f64::MAX,
            f64::MIN_POSITIVE,
            f64::MIN_POSITIVE,
            f64::MAX,
            &mut scalar
        ),
        ERR_INVALID_ARGUMENT
    );
    assert_eq!(scalar, -42.0);
    assert_eq!(
        cosmos_kozai_period(1e-100, 1e100, 0.0, 1e30, 1e30, &mut scalar),
        ERR_INVALID_ARGUMENT
    );
    assert_eq!(scalar, -42.0);
    let mut vector = Vec3 {
        x: -1.0,
        y: -2.0,
        z: -3.0,
    };
    assert_eq!(
        cosmos_eccentricity_vector(1e200, 0.0, 0.0, 0.0, 1e200, 0.0, 1.0, &mut vector),
        ERR_INVALID_ARGUMENT
    );
    assert_eq!((vector.x, vector.y, vector.z), (-1.0, -2.0, -3.0));
    let mut storage = [0u64; 4];
    let misaligned = unsafe { storage.as_mut_ptr().cast::<u8>().add(1).cast::<f64>() };
    assert_eq!(
        cosmos_mean_motion(1.0, 1.0, misaligned),
        ERR_INVALID_ARGUMENT
    );
    assert_eq!(storage, [0; 4]);
}

// ---------------------------------------------------------------------------
// The FFI exits (POA s212): each one hands back exactly what the internal
// function returns, and reports rejected input through ERR_INVALID_ARGUMENT
// instead of the internal `0` sentinel, so "0 because the input was illegal"
// can no longer be mistaken for a measurable zero. A null out pointer means
// "status only" and is not an error.
// ---------------------------------------------------------------------------

/// `cosmos_mean_motion` == `mean_motion` bit for bit; invalid input answers
/// `ERR_INVALID_ARGUMENT` (the internal function would have answered `0`).
#[test]
fn ffi_mean_motion_matches_internal_and_rejects_invalid() {
    let a = 1.0 * mps_formula::celestial_data::AU; // 1 AU

    let mut out = f64::NAN;
    clear_error();
    assert_eq!(cosmos_mean_motion(SUN_GM, a, &mut out), ERR_OK);
    assert_eq!(
        out,
        mean_motion(SUN_GM, a),
        "the FFI exit must return the internal value bit for bit"
    );
    assert_eq!(error_code(), ERR_OK, "success clears the error slot");

    // Null out = the caller only wants the status: still a success.
    assert_eq!(cosmos_mean_motion(SUN_GM, a, std::ptr::null_mut()), ERR_OK);

    // Rejected input: a code, not the internal 0. `out` is left untouched.
    let mut untouched = -1.0_f64;
    assert_eq!(
        cosmos_mean_motion(0.0, a, &mut untouched),
        ERR_INVALID_ARGUMENT,
        "gm = 0"
    );
    assert_eq!(
        cosmos_mean_motion(SUN_GM, -1.0, &mut untouched),
        ERR_INVALID_ARGUMENT,
        "negative semi-major axis"
    );
    assert_eq!(
        cosmos_mean_motion(f64::NAN, a, &mut untouched),
        ERR_INVALID_ARGUMENT,
        "NaN gm"
    );
    assert_eq!(
        cosmos_mean_motion(SUN_GM, f64::INFINITY, &mut untouched),
        ERR_INVALID_ARGUMENT,
        "infinite semi-major axis"
    );
    assert_eq!(untouched, -1.0, "failure must leave out untouched");
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
}

/// `cosmos_mean_motion_ratio` == `mean_motion_ratio`; the 2:1 MMR case lands
/// on 2 and a non-positive axis is rejected with a code instead of `0`.
#[test]
fn ffi_mean_motion_ratio_matches_internal_and_rejects_invalid() {
    let a1 = 1.0e11_f64;
    // n scales as a^(-3/2): a2 = a1 · 2^(2/3) gives n1/n2 = 2 exactly.
    let a2 = a1 * 2.0f64.powf(2.0 / 3.0);

    let mut out = 0.0_f64;
    clear_error();
    assert_eq!(
        cosmos_mean_motion_ratio(SUN_GM, a1, SUN_GM, a2, &mut out),
        ERR_OK
    );
    assert_eq!(out, mean_motion_ratio(SUN_GM, a1, SUN_GM, a2));
    assert!((out - 2.0).abs() < 1e-9, "MMR 2:1 ratio = {out}");

    // Same orbit -> 1.
    assert_eq!(
        cosmos_mean_motion_ratio(SUN_GM, a1, SUN_GM, a1, &mut out),
        ERR_OK
    );
    assert!((out - 1.0).abs() < 1e-12);

    assert_eq!(
        cosmos_mean_motion_ratio(SUN_GM, a1, SUN_GM, 0.0, &mut out),
        ERR_INVALID_ARGUMENT,
        "a zero inner axis cannot name an orbit"
    );
    assert_eq!(
        cosmos_mean_motion_ratio(SUN_GM, a1, 0.0, a2, &mut out),
        ERR_INVALID_ARGUMENT,
        "a zero gm has no mean motion to divide by"
    );
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
}

/// `cosmos_eccentricity_vector` writes the internal vector component for
/// component; a radial (zero-angular-momentum) state answers the zero vector
/// the internal function defines, while a non-positive gm or a non-finite
/// component is rejected with a code.
#[test]
fn ffi_eccentricity_vector_matches_internal_and_rejects_invalid() {
    // Ellipse with a = 1e7 m and e = 0.5, sampled at periapsis.
    let gm = 1.0e14_f64;
    let a = 1.0e7_f64;
    let e_tgt = 0.5_f64;
    let r_mag = a * (1.0 - e_tgt);
    let v = ((gm * (1.0 + e_tgt)) / (a * (1.0 - e_tgt))).sqrt();
    let pos = Vector::new(r_mag, 0.0, 0.0);
    let vel = Vector::new(0.0, v, 0.0);
    let expected = eccentricity_vector(pos, vel, gm);

    let mut out = Vec3 {
        x: f64::NAN,
        y: f64::NAN,
        z: f64::NAN,
    };
    clear_error();
    assert_eq!(
        cosmos_eccentricity_vector(r_mag, 0.0, 0.0, 0.0, v, 0.0, gm, &mut out),
        ERR_OK
    );
    assert_eq!(out.x, expected.x, "component x");
    assert_eq!(out.y, expected.y, "component y");
    assert_eq!(out.z, expected.z, "component z");
    let e_mag = (out.x * out.x + out.y * out.y + out.z * out.z).sqrt();
    assert!(
        (e_mag - e_tgt).abs() < 1e-9,
        "e_vec magnitude must equal e: {e_mag}"
    );
    assert_eq!(error_code(), ERR_OK);

    // Radial state (h = 0): the diagnostic's own answer is the zero vector.
    let mut zero = Vec3 {
        x: -1.0,
        y: -1.0,
        z: -1.0,
    };
    assert_eq!(
        cosmos_eccentricity_vector(1.0e6, 0.0, 0.0, 0.0, 0.0, 0.0, gm, &mut zero),
        ERR_OK,
        "a radial state is a state, not an error"
    );
    assert_eq!((zero.x, zero.y, zero.z), (0.0, 0.0, 0.0));

    // Rejected input.
    assert_eq!(
        cosmos_eccentricity_vector(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, &mut zero),
        ERR_INVALID_ARGUMENT,
        "gm = 0"
    );
    assert_eq!(
        cosmos_eccentricity_vector(f64::NAN, 0.0, 0.0, 0.0, 1.0, 0.0, gm, &mut zero),
        ERR_INVALID_ARGUMENT,
        "NaN position component"
    );
    assert_eq!(
        cosmos_eccentricity_vector(1.0, 0.0, 0.0, 0.0, f64::INFINITY, 0.0, gm, &mut zero),
        ERR_INVALID_ARGUMENT,
        "infinite velocity component"
    );
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);
}

/// `cosmos_kozai_period` == `kozai_period`; the geometric scaling law
/// (`a_out^4.5`) holds through the FFI and an out-of-domain eccentricity is
/// rejected with a code rather than the internal `0`.
#[test]
fn ffi_kozai_period_matches_internal_and_rejects_invalid() {
    let a_in = 3.84e8_f64; // Moon-Earth distance
    let a_out = 1.496e11_f64; // Sun-Earth distance
    let e_out = 0.0167_f64;
    let m_primary = 5.972e24_f64; // Earth
    let m_tertiary = 1.989e30_f64; // Sun

    let mut out = 0.0_f64;
    clear_error();
    assert_eq!(
        cosmos_kozai_period(a_in, a_out, e_out, m_primary, m_tertiary, &mut out),
        ERR_OK
    );
    assert_eq!(out, kozai_period(a_in, a_out, e_out, m_primary, m_tertiary));
    assert!(out > 0.0 && out.is_finite(), "kozai period = {out}");

    // Doubling a_out scales the period by 2^4.5 (a_out^1.5 from P_out and
    // a_out^3 from the geometry) — through the FFI as well.
    let mut doubled = 0.0_f64;
    assert_eq!(
        cosmos_kozai_period(
            a_in,
            2.0 * a_out,
            e_out,
            m_primary,
            m_tertiary,
            &mut doubled
        ),
        ERR_OK
    );
    let expected_ratio = 2.0f64.powf(4.5);
    assert!(
        (doubled / out - expected_ratio).abs() < 1e-6,
        "scaling p2/p1 = {} want {expected_ratio}",
        doubled / out
    );

    // Out-of-domain eccentricity and non-positive axes/masses: codes, not zeros.
    assert_eq!(
        cosmos_kozai_period(a_in, a_out, 1.0, m_primary, m_tertiary, &mut out),
        ERR_INVALID_ARGUMENT,
        "e_out = 1 is outside [0, 1)"
    );
    assert_eq!(
        cosmos_kozai_period(a_in, a_out, -0.1, m_primary, m_tertiary, &mut out),
        ERR_INVALID_ARGUMENT,
        "negative e_out"
    );
    assert_eq!(
        cosmos_kozai_period(0.0, a_out, e_out, m_primary, m_tertiary, &mut out),
        ERR_INVALID_ARGUMENT,
        "zero inner axis"
    );
    assert_eq!(
        cosmos_kozai_period(a_in, a_out, e_out, m_primary, 0.0, &mut out),
        ERR_INVALID_ARGUMENT,
        "zero tertiary mass"
    );
    assert_eq!(error_code(), ERR_INVALID_ARGUMENT);

    // Null out = status only.
    assert_eq!(
        cosmos_kozai_period(
            a_in,
            a_out,
            e_out,
            m_primary,
            m_tertiary,
            std::ptr::null_mut()
        ),
        ERR_OK
    );
}
