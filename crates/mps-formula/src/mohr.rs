//! Mohr's circle, Mohr-Coulomb failure and the Mohr area-moment theorems.
//!
//! The module collects the two-dimensional stress transformation (Mohr's
//! circle), the Mohr-Coulomb shear-strength envelope, and the two area-moment
//! theorems used to obtain beam slopes and deflections from an `M/EI` diagram.
//! Compression is positive for the Mohr-Coulomb functions; angles are radians
//! unless the function name says otherwise.
//!
//! References:
//! - C. O. Mohr, "Über die Darstellung des Spannungszustandes und des
//!   Deformationszustandes eines Körperelementes und über die Anwendung
//!   derselben in der Festigkeitslehre", Der Civilingenieur 28, 113 (1882).
//! - C. O. Mohr, Abhandlungen aus dem Gebiete der Technischen Mechanik (1906).
//! - C. A. Coulomb, Essai sur une application des règles de maximis et minimis
//!   à quelques problèmes de statique (1776).
//! - J. M. Gere and B. J. Goodno, Mechanics of Materials, 9th ed. (2018).

use std::f64::consts::FRAC_PI_2;

/// Centre of Mohr's circle, `(sigma_x + sigma_y) / 2`.
pub fn mohr_circle_center(sigma_x: f64, sigma_y: f64) -> Option<f64> {
    if !sigma_x.is_finite() || !sigma_y.is_finite() {
        return None;
    }
    let value = 0.5 * (sigma_x + sigma_y);
    value.is_finite().then_some(value)
}

/// Radius of Mohr's circle,
/// `sqrt(((sigma_x - sigma_y)/2)^2 + tau_xy^2)`.
pub fn mohr_circle_radius(sigma_x: f64, sigma_y: f64, tau_xy: f64) -> Option<f64> {
    if !sigma_x.is_finite() || !sigma_y.is_finite() || !tau_xy.is_finite() {
        return None;
    }
    let half_difference = 0.5 * (sigma_x - sigma_y);
    let value = (half_difference * half_difference + tau_xy * tau_xy).sqrt();
    value.is_finite().then_some(value)
}

/// In-plane principal stresses returned as `(sigma_max, sigma_min)`.
pub fn mohr_principal_stresses(sigma_x: f64, sigma_y: f64, tau_xy: f64) -> Option<(f64, f64)> {
    let center = mohr_circle_center(sigma_x, sigma_y)?;
    let radius = mohr_circle_radius(sigma_x, sigma_y, tau_xy)?;
    let major = center + radius;
    let minor = center - radius;
    (major.is_finite() && minor.is_finite()).then_some((major, minor))
}

/// Maximum in-plane shear stress, equal to the Mohr-circle radius.
pub fn mohr_max_in_plane_shear(sigma_x: f64, sigma_y: f64, tau_xy: f64) -> Option<f64> {
    mohr_circle_radius(sigma_x, sigma_y, tau_xy)
}

/// Stress components `(sigma_n, tau_n)` on a plane rotated by `angle` from x.
///
/// `angle` is in radians. The shear component uses the standard
/// counter-clockwise rotation convention:
/// `tau_n = -(sigma_x - sigma_y)/2 sin(2 theta) + tau_xy cos(2 theta)`.
pub fn mohr_stress_state(
    sigma_x: f64,
    sigma_y: f64,
    tau_xy: f64,
    angle: f64,
) -> Option<(f64, f64)> {
    if !sigma_x.is_finite() || !sigma_y.is_finite() || !tau_xy.is_finite() || !angle.is_finite() {
        return None;
    }
    let mean = 0.5 * (sigma_x + sigma_y);
    let half_difference = 0.5 * (sigma_x - sigma_y);
    let cosine = (2.0 * angle).cos();
    let sine = (2.0 * angle).sin();
    let normal = mean + half_difference * cosine + tau_xy * sine;
    let shear = -half_difference * sine + tau_xy * cosine;
    (normal.is_finite() && shear.is_finite()).then_some((normal, shear))
}

/// Principal-plane angle `theta_p = 1/2 atan2(2 tau_xy, sigma_x - sigma_y)`.
pub fn mohr_principal_angle(sigma_x: f64, sigma_y: f64, tau_xy: f64) -> Option<f64> {
    if !sigma_x.is_finite() || !sigma_y.is_finite() || !tau_xy.is_finite() {
        return None;
    }
    let value = 0.5 * (2.0 * tau_xy).atan2(sigma_x - sigma_y);
    value.is_finite().then_some(value)
}

/// Mohr-Coulomb shear strength `tau = c + sigma_n tan(phi)`.
///
/// `cohesion` is `c`, `friction_angle` is `phi` in `[0, pi/2)`, and
/// `normal_stress` is compression-positive. The function evaluates the
/// strength envelope; it does not decide whether a stress state has failed.
pub fn mohr_coulomb_shear_strength(
    cohesion: f64,
    friction_angle: f64,
    normal_stress: f64,
) -> Option<f64> {
    if !cohesion.is_finite()
        || cohesion < 0.0
        || !friction_angle.is_finite()
        || !(0.0..FRAC_PI_2).contains(&friction_angle)
        || !normal_stress.is_finite()
    {
        return None;
    }
    let value = cohesion + normal_stress * friction_angle.tan();
    value.is_finite().then_some(value)
}

/// Unconfined compressive strength `2 c cos(phi) / (1 - sin(phi))`.
pub fn mohr_coulomb_unconfined_compressive_strength(
    cohesion: f64,
    friction_angle: f64,
) -> Option<f64> {
    if !cohesion.is_finite()
        || cohesion < 0.0
        || !friction_angle.is_finite()
        || !(0.0..FRAC_PI_2).contains(&friction_angle)
    {
        return None;
    }
    let denominator = 1.0 - friction_angle.sin();
    if denominator <= 0.0 {
        return None;
    }
    let value = 2.0 * cohesion * friction_angle.cos() / denominator;
    value.is_finite().then_some(value)
}

/// Major principal stress at failure for a given minor principal stress.
///
/// `sigma_1 = sigma_3 (1 + sin phi)/(1 - sin phi)
///            + 2 c cos phi/(1 - sin phi)`.
pub fn mohr_coulomb_major_principal(
    sigma_3: f64,
    cohesion: f64,
    friction_angle: f64,
) -> Option<f64> {
    if !sigma_3.is_finite()
        || !cohesion.is_finite()
        || cohesion < 0.0
        || !friction_angle.is_finite()
        || !(0.0..FRAC_PI_2).contains(&friction_angle)
    {
        return None;
    }
    let sine = friction_angle.sin();
    let denominator = 1.0 - sine;
    if denominator <= 0.0 {
        return None;
    }
    let value =
        sigma_3 * (1.0 + sine) / denominator + 2.0 * cohesion * friction_angle.cos() / denominator;
    value.is_finite().then_some(value)
}

/// First Mohr area-moment theorem: slope change `delta theta = integral M/EI dx`.
///
/// `moment_values` are uniform samples of the bending-moment diagram, at
/// `segment_length` spacing, from A to B. The integral is evaluated with the
/// trapezoidal rule; `ei` is the flexural rigidity.
pub fn mohr_slope_change(moment_values: &[f64], segment_length: f64, ei: f64) -> Option<f64> {
    if moment_values.len() < 2
        || !segment_length.is_finite()
        || segment_length <= 0.0
        || !ei.is_finite()
        || ei <= 0.0
        || moment_values.iter().any(|value| !value.is_finite())
    {
        return None;
    }
    let mut integral = 0.5 * moment_values[0];
    for value in &moment_values[1..moment_values.len() - 1] {
        integral += value;
    }
    integral += 0.5 * moment_values[moment_values.len() - 1];
    let value = segment_length * integral / ei;
    value.is_finite().then_some(value)
}

/// Second Mohr area-moment theorem: tangential deviation of B from the tangent
/// at A, `t_B/A = integral_A^B (x_B - x) M/EI dx`.
///
/// `moment_values` are uniform samples from A (first) to B (last). The result
/// is the first moment of the `M/EI` area between A and B about B.
pub fn mohr_tangential_deviation(
    moment_values: &[f64],
    segment_length: f64,
    ei: f64,
) -> Option<f64> {
    let count = moment_values.len();
    if count < 2
        || !segment_length.is_finite()
        || segment_length <= 0.0
        || !ei.is_finite()
        || ei <= 0.0
        || moment_values.iter().any(|value| !value.is_finite())
    {
        return None;
    }
    let x_b = segment_length * (count - 1) as f64;
    let mut integral = 0.5 * (x_b - 0.0) * moment_values[0];
    for (index, value) in moment_values.iter().enumerate().take(count - 1).skip(1) {
        let x = segment_length * index as f64;
        integral += (x_b - x) * value;
    }
    integral += 0.5 * 0.0 * moment_values[count - 1];
    let value = segment_length * integral / ei;
    value.is_finite().then_some(value)
}
