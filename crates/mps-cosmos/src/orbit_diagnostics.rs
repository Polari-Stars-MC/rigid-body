//! Read-only orbital-dynamics diagnostics (mean-motion resonance / eccentricity vector / Kozai-Lidov period).
//!
//! Everything here is a **pure function** reusing the physical primitives of `mps_formula` (GM, gravitational constant) to compute instantaneous (osculating) diagnostics
//! for a given state (position / velocity / semi-major axis / mass). They **change no integration
//! path and write nothing back to the world state** - so they do not affect existing simulation output (satisfying the "original method unchanged" iron rule)
//! and exist purely as observability exports.

use mps_formula::celestial_data::G;
use rapier3d::prelude::Vector;

fn positive_or_zero(value: f64) -> f64 {
    if value.is_finite() && value > 0.0 {
        value
    } else {
        0.0
    }
}

/// Keplerian mean motion `n = sqrt(GM / a³)` (rad/s). Invalid inputs and
/// unrepresentable results use zero as a failure sentinel.
#[inline]
pub fn mean_motion(gm: f64, a: f64) -> f64 {
    if gm <= 0.0 || a <= 0.0 || !gm.is_finite() || !a.is_finite() {
        return 0.0;
    }
    // The logarithmic form avoids overflowing a^3 or an intermediate ratio.
    positive_or_zero((0.5 * gm.ln() - 1.5 * a.ln()).exp())
}

/// Ratio of the mean motions of two orbits, `n1/n2 = (gm1/a1³)^½ / (gm2/a2³)^½`.
///
/// A small integer ratio suggests a candidate commensurability. Confirming
/// resonance also requires dynamical evidence such as resonant-angle libration. Invalid
/// inputs or an unrepresentable ratio return zero.
#[inline]
pub fn mean_motion_ratio(gm1: f64, a1: f64, gm2: f64, a2: f64) -> f64 {
    let n1 = mean_motion(gm1, a1);
    let n2 = mean_motion(gm2, a2);
    if n1.is_normal() && n2.is_normal() {
        return positive_or_zero(n1 / n2);
    }
    if ![gm1, gm2, a1, a2].iter().all(|&x| x.is_finite() && x > 0.0) {
        return 0.0;
    }
    // The ratio may still be representable when either frequency is not.
    positive_or_zero((0.5 * (gm1.ln() - gm2.ln()) + 1.5 * (a2.ln() - a1.ln())).exp())
}

/// Laplace-Runge-Lenz (eccentricity) vector `e_vec = (v × h)/GM − r̂`, where
/// `h = r × v` is the specific angular momentum.
///
/// Use relative position and velocity in one inertial basis. The vector points
/// towards periapsis. Invalid, unrepresentable and degenerate states return
/// zero for compatibility; the checked variant distinguishes numerical failure.
#[inline]
pub fn eccentricity_vector(position: Vector, velocity: Vector, gm: f64) -> Vector {
    checked_eccentricity_vector(position, velocity, gm).unwrap_or(Vector::ZERO)
}

pub(crate) fn checked_eccentricity_vector(r: Vector, velocity: Vector, gm: f64) -> Option<Vector> {
    if !r.is_finite() || !velocity.is_finite() || gm <= 0.0 || !gm.is_finite() {
        return None;
    }
    let r_mag = r.x.hypot(r.y).hypot(r.z);
    if !r_mag.is_finite() {
        return None;
    }
    let h = r.cross(velocity);
    if !h.is_finite() {
        return None;
    }
    if r_mag < 1e-12 || h.x.hypot(h.y).hypot(h.z) < 1e-20 {
        return Some(Vector::ZERO);
    }
    let e = velocity.cross(h) / gm - r / r_mag;
    e.is_finite().then_some(e)
}

/// Legacy Kozai-Lidov timescale diagnostic (seconds), retained for compatibility.
///
/// `P_KL = (2/(3π)) · ((M1+M3)/M3) · (a_out/a_in)³ · (1−e_out²)^{3/2} · P_out`
///
/// `P_out = 2π·sqrt(a_out³ / (G·M3))` assumes a dominant tertiary and ignores
/// the inner companion mass. The caller supplies a hierarchical configuration.
/// The legacy `a_out^4.5` scaling differs from the quadrupole secular timescale
/// `P_out²/P_in` scaling. No stability, inclination or cycle test is performed.
/// do not use this proxy to evolve a triple. Invalid or out-of-range results return zero.
#[inline]
pub fn kozai_period(a_in: f64, a_out: f64, e_out: f64, m_primary: f64, m_tertiary: f64) -> f64 {
    if a_in <= 0.0
        || a_out <= 0.0
        || m_primary <= 0.0
        || m_tertiary <= 0.0
        || !a_in.is_finite()
        || !a_out.is_finite()
        || !m_primary.is_finite()
        || !m_tertiary.is_finite()
        || !e_out.is_finite()
        || !(0.0..1.0).contains(&e_out)
    {
        return 0.0;
    }
    let p_out = 2.0 * std::f64::consts::PI * (a_out.powi(3) / (G * m_tertiary)).sqrt();
    let ratio = (m_primary + m_tertiary) / m_tertiary;
    let a_term = (a_out / a_in).powi(3);
    let e_term = (1.0 - e_out * e_out).powf(1.5);
    positive_or_zero((2.0 / (3.0 * std::f64::consts::PI)) * ratio * a_term * e_term * p_out)
}
