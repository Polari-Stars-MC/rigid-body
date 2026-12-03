//! `mps_cosmos::orbit_diagnostics` tests -- formula checks for the read-only orbit diagnostics.

#[cfg(test)]
use mps_cosmos::orbit_diagnostics::{
    eccentricity_vector, kozai_period, mean_motion, mean_motion_ratio,
};
#[cfg(test)]
use mps_formula::celestial_data::{CelestialBodyId, G, SUN_GM, get_celestial_body};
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
