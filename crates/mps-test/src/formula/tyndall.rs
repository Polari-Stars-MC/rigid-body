//! Tests for the Tyndall-effect data layer.
//!
//! These tests pin **physical correctness**, not "the function runs". The key ones:
//!
//! * Mie scattering has a **weak wavelength dependence** (Tyndall is a white shaft), Rayleigh is 1/λ⁴ (blue sky)
//! * the phase function is forward-peaked (with `g > 0` the shaft looks like a bright line)
//! * Beer-Lambert monotonicity and optical depth
//! * along the view ray "closer to the light source is brighter"
//! * visibility peaks near optical depth ≈ 1

use mps_formula::tyndall::{
    beer_lambert_transmittance, henyey_greenstein_phase, inscatter_along_ray,
    mie_scattering_efficiency, optical_thickness, rayleigh_phase, single_scattering_albedo,
    size_parameter, tyndall_visibility,
};

const EPS: f64 = 1e-12;

#[test]
fn size_parameter_is_pi_d_over_lambda() {
    // For d = λ, x = π.
    let x = size_parameter(1.0, 1.0).unwrap();
    assert!((x - std::f64::consts::PI).abs() < EPS);
    // The size parameter grows linearly with diameter and falls inversely with wavelength.
    assert!(size_parameter(2.0, 1.0).unwrap() > size_parameter(1.0, 1.0).unwrap());
    assert!(size_parameter(1.0, 2.0).unwrap() < size_parameter(1.0, 1.0).unwrap());
}

#[test]
fn size_parameter_rejects_degenerate_input() {
    assert!(size_parameter(0.0, 1.0).is_none());
    assert!(size_parameter(1.0, 0.0).is_none());
    assert!(size_parameter(-1.0, 1.0).is_none());
    assert!(size_parameter(f64::NAN, 1.0).is_none());
    assert!(size_parameter(1.0, f64::INFINITY).is_none());
}

/// The Rayleigh phase function is symmetric front-to-back - the fundamental difference from Tyndall (forward-peaked).
#[test]
fn rayleigh_phase_is_symmetric() {
    for c in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let fwd = rayleigh_phase(c).unwrap();
        let bwd = rayleigh_phase(-c).unwrap();
        assert!(
            (fwd - bwd).abs() < EPS,
            "rayleigh must be symmetric: p({c})={fwd} p(-{c})={bwd}"
        );
    }
    // The forward-to-side ratio is (1+1)/1 = 2.
    assert!((rayleigh_phase(1.0).unwrap() / rayleigh_phase(0.0).unwrap() - 2.0).abs() < EPS);
}

#[test]
fn rayleigh_phase_rejects_out_of_range_cosine() {
    assert!(rayleigh_phase(1.5).is_none());
    assert!(rayleigh_phase(-1.5).is_none());
    assert!(rayleigh_phase(f64::NAN).is_none());
}

/// The HG phase function must be **forward-peaked**: with `g > 0` the forward direction is far brighter than the backward one.
#[test]
fn henyey_greenstein_is_forward_peaked_for_positive_g() {
    let g = 0.8;
    let forward = henyey_greenstein_phase(1.0, g).unwrap();
    let side = henyey_greenstein_phase(0.0, g).unwrap();
    let backward = henyey_greenstein_phase(-1.0, g).unwrap();

    assert!(
        forward > side,
        "g={g}: forward {forward} must exceed side {side}"
    );
    assert!(
        side > backward,
        "g={g}: side {side} must exceed backward {backward}"
    );
    // At g = 0.8 forward/backward should reach about two orders of magnitude (the source of Tyndall's "bright line").
    assert!(
        forward / backward > 100.0,
        "g={g}: forward/backward = {} should be >> 1",
        forward / backward
    );
}

/// `g = 0` degenerates to isotropic (all directions equal).
#[test]
fn henyey_greenstein_degenerates_to_isotropic_at_zero_g() {
    for c in [-1.0, -0.5, 0.0, 0.5, 1.0] {
        let p = henyey_greenstein_phase(c, 0.0).unwrap();
        assert!(
            (p - 1.0).abs() < EPS,
            "g=0 must be isotropic, got {p} at {c}"
        );
    }
}

#[test]
fn henyey_greenstein_rejects_invalid_g() {
    // |g| >= 1 is singular/meaningless.
    assert!(henyey_greenstein_phase(0.0, 1.0).is_none());
    assert!(henyey_greenstein_phase(0.0, -1.0).is_none());
    assert!(henyey_greenstein_phase(0.0, 1.5).is_none());
    assert!(henyey_greenstein_phase(2.0, 0.5).is_none());
}

/// **The core physical assertion of Tyndall**: Mie scattering's wavelength dependence is far weaker than Rayleigh's 1/λ⁴.
///
/// Rayleigh makes the shaft blue (the blue-sky effect); Mie makes it nearly white (true Tyndall).
#[test]
fn mie_is_nearly_wavelength_independent_while_rayleigh_is_not() {
    // Take two wavelengths in the Mie regime (x ≈ 5); the efficiency ratio should be close to 1.
    let q1 = mie_scattering_efficiency(size_parameter(5.0, 1.0).unwrap(), 1.33).unwrap();
    let q2 = mie_scattering_efficiency(size_parameter(5.0, 2.0).unwrap(), 1.33).unwrap();
    let ratio = q1 / q2;
    assert!(
        (0.5..=2.0).contains(&ratio),
        "mie efficiency should be roughly wavelength-flat, got ratio {ratio}"
    );

    // Contrast: in the Rayleigh regime (x ≈ 0.1) doubling the wavelength should cut efficiency by 2⁴ = 16x.
    let r1 = mie_scattering_efficiency(size_parameter(0.05, 1.0).unwrap(), 1.33).unwrap();
    let r2 = mie_scattering_efficiency(size_parameter(0.05, 2.0).unwrap(), 1.33).unwrap();
    let r_ratio = r1 / r2;
    assert!(
        (r_ratio - 16.0).abs() < 1.0,
        "rayleigh regime must scale as 1/lambda^4 (16x), got {r_ratio}"
    );
}

#[test]
fn mie_efficiency_approaches_two_for_large_particles() {
    // Extinction paradox: Q_ext -> 2 for x >> 1. Our scattering efficiency also approaches a constant.
    let q_small = mie_scattering_efficiency(25.0, 1.33).unwrap();
    let q_large = mie_scattering_efficiency(250.0, 1.33).unwrap();
    assert!(
        (q_small - q_large).abs() < 0.1,
        "large-particle efficiency should plateau, got {q_small} vs {q_large}"
    );
    assert!(q_large > 0.0 && q_large <= 2.1, "got {q_large}");
}

#[test]
fn mie_efficiency_rejects_degenerate_input() {
    assert!(mie_scattering_efficiency(0.0, 1.33).is_none());
    assert!(mie_scattering_efficiency(-1.0, 1.33).is_none());
    assert!(mie_scattering_efficiency(1.0, 0.0).is_none());
    assert!(mie_scattering_efficiency(f64::NAN, 1.33).is_none());
}

#[test]
fn beer_lambert_is_monotonic_and_bounded() {
    // Full transmission with no medium.
    assert!((beer_lambert_transmittance(1.0, 0.0, 100.0).unwrap() - 1.0).abs() < EPS);
    // It is also 1 at optical depth 0.
    assert!((beer_lambert_transmittance(0.0, 1.0, 100.0).unwrap() - 1.0).abs() < EPS);
    // Monotonically decreasing.
    let t1 = beer_lambert_transmittance(1e-20, 1e18, 1.0).unwrap();
    let t2 = beer_lambert_transmittance(1e-20, 1e18, 2.0).unwrap();
    assert!(t1 > t2, "transmittance must decrease with path length");
    // Falls in (0, 1].
    assert!(t1 > 0.0 && t1 <= 1.0);
    assert!(t2 > 0.0 && t2 <= 1.0);
}

#[test]
fn optical_thickness_matches_the_transmittance_exponent() {
    let (sigma, n, l) = (2.5e-13, 1e14, 3.0);
    let tau = optical_thickness(sigma, n, l).unwrap();
    let t = beer_lambert_transmittance(sigma, n, l).unwrap();
    assert!(
        (t - (-tau).exp()).abs() < 1e-15,
        "T must equal exp(-tau), got {t} vs {}",
        (-tau).exp()
    );
}

#[test]
fn beer_lambert_rejects_negative_and_non_finite() {
    assert!(beer_lambert_transmittance(-1.0, 1.0, 1.0).is_none());
    assert!(beer_lambert_transmittance(1.0, -1.0, 1.0).is_none());
    assert!(beer_lambert_transmittance(1.0, 1.0, -1.0).is_none());
    assert!(beer_lambert_transmittance(f64::NAN, 1.0, 1.0).is_none());
}

#[test]
fn single_scattering_albedo_bounds() {
    // A purely scattering medium has albedo 1 (brightest shaft).
    assert!((single_scattering_albedo(1.0, 1.0).unwrap() - 1.0).abs() < EPS);
    // Half absorbing.
    assert!((single_scattering_albedo(0.5, 1.0).unwrap() - 0.5).abs() < EPS);
    // Scattering cannot exceed extinction - a physical constraint that must be rejected rather than truncated.
    assert!(single_scattering_albedo(2.0, 1.0).is_none());
    assert!(single_scattering_albedo(1.0, 0.0).is_none());
    assert!(single_scattering_albedo(-1.0, 1.0).is_none());
}

/// Integration along the view ray: **segments near the light source contribute more** (transmittance decays), so total brightness grows with length
/// but with decreasing marginal gains.
#[test]
fn inscatter_grows_but_saturates_with_ray_length() {
    let (ss, se, n, ph, li) = (1e-12, 1e-12, 1e12, 1.0, 1.0);
    let short = inscatter_along_ray(ss, se, n, ph, li, 1.0, 64).unwrap();
    let long = inscatter_along_ray(ss, se, n, ph, li, 4.0, 64).unwrap();
    let longer = inscatter_along_ray(ss, se, n, ph, li, 8.0, 64).unwrap();

    assert!(short > 0.0);
    assert!(long > short, "longer path must scatter more");
    assert!(longer > long);
    // Diminishing returns: the gain from 4 m to 8 m should be smaller than from 1 m to 4 m (relatively).
    let d1 = long - short;
    let d2 = longer - long;
    assert!(d2 / d1 < 2.0, "increment must saturate: {d1} then {d2}");
}

#[test]
fn inscatter_is_zero_without_medium() {
    // No scattering, zero number density and zero length should all give 0.
    assert_eq!(
        inscatter_along_ray(0.0, 1e-12, 1e12, 1.0, 1.0, 10.0, 16).unwrap(),
        0.0
    );
    assert_eq!(
        inscatter_along_ray(1e-12, 1e-12, 0.0, 1.0, 1.0, 10.0, 16).unwrap(),
        0.0
    );
    assert_eq!(
        inscatter_along_ray(1e-12, 1e-12, 1e12, 1.0, 1.0, 0.0, 16).unwrap(),
        0.0
    );
}

#[test]
fn inscatter_scales_linearly_with_phase_and_light() {
    let base = inscatter_along_ray(1e-12, 1e-12, 1e12, 1.0, 1.0, 5.0, 32).unwrap();
    let double_phase = inscatter_along_ray(1e-12, 1e-12, 1e12, 2.0, 1.0, 5.0, 32).unwrap();
    let double_light = inscatter_along_ray(1e-12, 1e-12, 1e12, 1.0, 2.0, 5.0, 32).unwrap();

    assert!((double_phase - 2.0 * base).abs() / base < 1e-9);
    assert!((double_light - 2.0 * base).abs() / base < 1e-9);
}

#[test]
fn inscatter_converges_as_steps_increase() {
    let coarse = inscatter_along_ray(1e-12, 1e-12, 1e12, 1.0, 1.0, 10.0, 16).unwrap();
    let fine = inscatter_along_ray(1e-12, 1e-12, 1e12, 1.0, 1.0, 10.0, 512).unwrap();
    let finer = inscatter_along_ray(1e-12, 1e-12, 1e12, 1.0, 1.0, 10.0, 4096).unwrap();

    // The midpoint rule converges at second order: refining should approach the limit.
    assert!((fine - coarse).abs() / fine < 0.05);
    assert!((finer - fine).abs() / finer < 0.01);
}

#[test]
fn inscatter_rejects_invalid_arguments() {
    // steps = 0
    assert!(inscatter_along_ray(1e-12, 1e-12, 1e12, 1.0, 1.0, 1.0, 0).is_none());
    // Scattering exceeds extinction
    assert!(inscatter_along_ray(2e-12, 1e-12, 1e12, 1.0, 1.0, 1.0, 8).is_none());
    // Negative parameters
    assert!(inscatter_along_ray(-1e-12, 1e-12, 1e12, 1.0, 1.0, 1.0, 8).is_none());
    assert!(inscatter_along_ray(1e-12, 1e-12, 1e12, -1.0, 1.0, 1.0, 8).is_none());
    // Non-finite
    assert!(inscatter_along_ray(f64::NAN, 1e-12, 1e12, 1.0, 1.0, 1.0, 8).is_none());
}

/// Visibility peaks near **optical depth ≈ 1** - too thin and nothing is visible (not enough scattering), too thick and nothing is visible either
/// (the scattered light cannot get out).
///
/// This term was once written wrongly: originally only `ω·(1-T)·front_bias` was used, so at τ=20 visibility came out
/// close to 1.0 (because `1-T → 1`), contradicting "you cannot see a shaft at all in smoke too thick to see through".
/// Adding `T_out = sqrt(T_in)` (outgoing-path attenuation) fixed it.
#[test]
fn visibility_peaks_at_intermediate_optical_thickness() {
    let (ss, se, g) = (1e-12, 1e-12, 0.8);
    let l = 1.0;
    // With tau = se * n * l, n_opt corresponds to tau = 1.
    let n_opt = 1.0 / (se * l);

    let thin = tyndall_visibility(ss, se, n_opt * 0.05, l, g).unwrap();
    let optimal = tyndall_visibility(ss, se, n_opt, l, g).unwrap();
    let thick = tyndall_visibility(ss, se, n_opt * 20.0, l, g).unwrap();

    assert!(
        optimal > thin,
        "too thin is less visible: optimal {optimal} vs thin {thin}"
    );
    assert!(
        optimal > thick,
        "too thick must be less visible: optimal {optimal} vs thick {thick}"
    );
    // At τ = 20 it should be nearly invisible - all outgoing light is blocked.
    assert!(
        thick < 0.01,
        "tau=20 should be nearly invisible, got {thick}"
    );
    // Falls in [0, 1].
    for v in [thin, optimal, thick] {
        assert!((0.0..=1.0).contains(&v), "visibility out of range: {v}");
    }
}

/// The more forward-peaked (the larger g), the higher the visibility under the same conditions.
#[test]
fn visibility_grows_with_forward_bias() {
    let (ss, se, n, l) = (1e-12, 1e-12, 1e12, 1.0);
    let v_iso = tyndall_visibility(ss, se, n, l, 0.0).unwrap();
    let v_mid = tyndall_visibility(ss, se, n, l, 0.5).unwrap();
    let v_high = tyndall_visibility(ss, se, n, l, 0.9).unwrap();
    assert!(v_mid > v_iso, "{v_mid} should exceed {v_iso}");
    assert!(v_high > v_mid, "{v_high} should exceed {v_mid}");
}

#[test]
fn visibility_rejects_invalid_albedo_or_g() {
    // Scattering > extinction
    assert!(tyndall_visibility(2e-12, 1e-12, 1e12, 1.0, 0.5).is_none());
    // Invalid g
    assert!(tyndall_visibility(1e-12, 1e-12, 1e12, 1.0, 1.0).is_none());
    assert!(tyndall_visibility(1e-12, 1e-12, 1e12, 1.0, f64::NAN).is_none());
    // Invalid extinction
    assert!(tyndall_visibility(1e-12, 0.0, 1e12, 1.0, 0.5).is_none());
}
