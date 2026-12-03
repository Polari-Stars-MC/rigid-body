//! Read-only orbital-dynamics diagnostics (mean-motion resonance / eccentricity vector / Kozai-Lidov period).
//!
//! Everything here is a **pure function** reusing the physical primitives of `mps_formula` (GM, gravitational constant) to compute instantaneous (osculating) diagnostics
//! for a given state (position / velocity / semi-major axis / mass). They **change no integration
//! path and write nothing back to the world state** - so they do not affect existing simulation output (satisfying the "original method unchanged" iron rule)
//! and exist purely as observability exports.

use mps_formula::celestial_data::G;
use rapier3d::prelude::Vector;

/// Mean motion `n = sqrt(GM / a³)` (rad/s). Meaningful only when `a>0` and `gm>0`, otherwise returns 0.
#[inline]
pub fn mean_motion(gm: f64, a: f64) -> f64 {
    if gm <= 0.0 || a <= 0.0 || !gm.is_finite() || !a.is_finite() {
        return 0.0;
    }
    (gm / a.powi(3)).sqrt()
}

/// Ratio of the mean motions of two orbits, `n1/n2 = (gm1/a1³)^½ / (gm2/a2³)^½`.
///
/// Used to detect **mean-motion resonance (MMR)**: if the ratio is close to a small integer ratio `p:q` (such as 2:1, 3:2,
/// 4:3) the system sits in the resonance zone and the long-period perturbations become significant. Returns 0 if any parameter is invalid.
#[inline]
pub fn mean_motion_ratio(gm1: f64, a1: f64, gm2: f64, a2: f64) -> f64 {
    let n1 = mean_motion(gm1, a1);
    let n2 = mean_motion(gm2, a2);
    if n2 <= 0.0 || !n2.is_finite() {
        return 0.0;
    }
    n1 / n2
}

/// Laplace-Runge-Lenz (eccentricity) vector `e_vec = (v × h)/GM − r̂`, where
/// `h = r × v` is the specific angular momentum.
///
/// Its magnitude is the eccentricity `e` and it points towards periapsis. Read-only diagnostic, it does not change the integration. Invalid input
/// (`r=0` / `h=0` / `gm≤0`) returns the zero vector.
#[inline]
pub fn eccentricity_vector(position: Vector, velocity: Vector, gm: f64) -> Vector {
    let r = position;
    let r_mag = (r.x * r.x + r.y * r.y + r.z * r.z).sqrt();
    if r_mag < 1e-12_f64 || gm <= 0.0 || !gm.is_finite() {
        return Vector::ZERO;
    }
    let h = r.cross(velocity); // specific angular momentum
    let h_mag = (h.x * h.x + h.y * h.y + h.z * h.z).sqrt();
    if h_mag < 1e-20_f64 {
        return Vector::ZERO;
    }
    let v_cross_h = velocity.cross(h);
    let r_hat = r / r_mag;
    v_cross_h / gm - r_hat
}

/// Kozai-Lidov period (the characteristic timescale of the eccentricity oscillation, seconds). The standard formula:
///
/// `P_KL = (2/(3π)) · ((M1+M3)/M3) · (a_out/a_in)³ · (1−e_out²)^{3/2} · P_out`
///
/// where `P_out = 2π·sqrt(a_out³ / (G·M3))` is the period of the third body about the inner binary's barycentre
/// (the vis-viva period). Inputs: inner semi-major axis `a_in`, outer semi-major axis `a_out`, outer eccentricity
/// `e_out` (must be in [0, 1)), inner primary mass `M1` (must be finite and positive) and third-body mass `M3`.
/// Returns 0 if any parameter is invalid (a documented failure value).
/// Read-only diagnostic, it does not change the integration.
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
    (2.0 / (3.0 * std::f64::consts::PI)) * ratio * a_term * e_term * p_out
}
