//! Tests for the Tyndall-effect data layer.
//!
//! These tests pin **physical correctness**, not "the function runs". The key ones:
//!
//! * Mie scattering has a **weak wavelength dependence** (Tyndall is a white shaft), Rayleigh is 1/λ⁴ (blue sky)
//! * the phase function is forward-peaked (with `g > 0` the shaft looks like a bright line)
//! * Beer-Lambert monotonicity and optical depth
//! * along the view ray "closer to the light source is brighter"
//! * visibility peaks near optical depth ≈ 1

use mps_formula::bessel::Complex;
use mps_formula::tyndall::{
    MAX_SCATTER_ORDERS, beer_lambert_transmittance, henyey_greenstein_phase, inscatter_along_ray,
    inscatter_along_ray_multiple, mie_efficiencies_complex, mie_extinction_efficiency_exact,
    mie_scattering_efficiency, mie_scattering_efficiency_best, mie_scattering_efficiency_exact,
    optical_thickness, rayleigh_phase, single_scattering_albedo, single_scattering_albedo_complex,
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

// ── C ABI layer (the wrapper in emag.rs)────────────────────────────────────────────────

use mps_core::rapier::emag::{
    tyndall_beer_lambert_transmittance, tyndall_henyey_greenstein_phase,
    tyndall_inscatter_along_ray, tyndall_mie_scattering_efficiency, tyndall_optical_thickness,
    tyndall_rayleigh_phase, tyndall_single_scattering_albedo, tyndall_size_parameter,
    tyndall_visibility_score,
};
use mps_core::rapier::error::{ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, last_error_code};
use mps_core::rapier::ffi::Bool;

#[test]
fn abi_writes_the_scalar_and_returns_true() {
    let mut out = 0.0f64;
    assert_eq!(tyndall_size_parameter(1.0, 1.0, &mut out), Bool::TRUE);
    assert!((out - std::f64::consts::PI).abs() < 1e-12);
    assert_eq!(last_error_code(), 0);
}

/// On failure **out is never touched**, and the error code is `ERR_INVALID_ARGUMENT`.
#[test]
fn abi_never_writes_out_on_failure() {
    let sentinel = -999.0f64;
    let mut out = sentinel;

    // Invalid size parameter.
    assert_eq!(tyndall_size_parameter(0.0, 1.0, &mut out), Bool::FALSE);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    assert_eq!(out, sentinel, "failed call must not touch out");

    // Invalid cos_theta.
    assert_eq!(tyndall_rayleigh_phase(2.0, &mut out), Bool::FALSE);
    assert_eq!(out, sentinel);

    // Invalid g.
    assert_eq!(
        tyndall_henyey_greenstein_phase(0.0, 1.0, &mut out),
        Bool::FALSE
    );
    assert_eq!(out, sentinel);

    // Scattering > extinction.
    assert_eq!(
        tyndall_single_scattering_albedo(2.0, 1.0, &mut out),
        Bool::FALSE
    );
    assert_eq!(out, sentinel);
}

#[test]
fn abi_rejects_null_out() {
    assert_eq!(
        tyndall_size_parameter(1.0, 1.0, std::ptr::null_mut()),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    assert_eq!(
        tyndall_visibility_score(1.0, 1.0, 1e12, 1.0, 0.5, std::ptr::null_mut()),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
}

/// `steps = 0` must be rejected (not silently returning 0).
#[test]
fn abi_rejects_zero_steps() {
    let mut out = 0.0f64;
    assert_eq!(
        tyndall_inscatter_along_ray(1e-12, 1e-12, 1e12, 1.0, 1.0, 1.0, 0, &mut out),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
}

/// End to end: compute visibility from particle diameter and wavelength, through the whole ABI chain.
#[test]
fn abi_end_to_end_visibility_pipeline() {
    // A 1 µm water droplet with 550 nm green light → Mie regime.
    let mut x = 0.0f64;
    assert_eq!(tyndall_size_parameter(1e-6, 550e-9, &mut x), Bool::TRUE);
    assert!((x - 5.712).abs() < 0.01, "size parameter = {x}");

    let mut q = 0.0f64;
    assert_eq!(
        tyndall_mie_scattering_efficiency(x, 1.33, &mut q),
        Bool::TRUE
    );
    assert!(q > 0.0, "mie efficiency must be positive, got {q}");

    // Phase function: straight ahead is much brighter than sideways.
    let mut p_fwd = 0.0f64;
    let mut p_side = 0.0f64;
    assert_eq!(
        tyndall_henyey_greenstein_phase(1.0, 0.8, &mut p_fwd),
        Bool::TRUE
    );
    assert_eq!(
        tyndall_henyey_greenstein_phase(0.0, 0.8, &mut p_side),
        Bool::TRUE
    );
    assert!(p_fwd > p_side * 10.0, "forward {p_fwd} vs side {p_side}");

    // Transmittance is consistent with optical depth.
    let (sigma, n, l) = (1e-12, 1e12, 1.0);
    let mut tau = 0.0f64;
    let mut t = 0.0f64;
    assert_eq!(tyndall_optical_thickness(sigma, n, l, &mut tau), Bool::TRUE);
    assert_eq!(
        tyndall_beer_lambert_transmittance(sigma, n, l, &mut t),
        Bool::TRUE
    );
    assert!((t - (-tau).exp()).abs() < 1e-15);

    // Final visibility falls in [0, 1].
    let mut vis = 0.0f64;
    assert_eq!(
        tyndall_visibility_score(sigma, sigma, n, l, 0.8, &mut vis),
        Bool::TRUE
    );
    assert!((0.0..=1.0).contains(&vis), "visibility = {vis}");
    assert!(vis > 0.0, "a light beam should be visible here, got {vis}");
}
// ── Multiple scattering─────────────────────────────────────────────────────

/// `orders = 1` must be **bit-identical** to single scattering - the base term of the recurrence.
#[test]
fn single_order_matches_the_one_scatter_function() {
    let (ss, se, n, ph, li, l) = (1e-12, 2e-12, 1e12, 1.0, 1.0, 5.0);
    let single = inscatter_along_ray(ss, se, n, ph, li, l, 64).unwrap();
    let multi = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 1, 0.5).unwrap();
    assert!(
        (multi - single).abs() <= single * 1e-15,
        "orders=1 must equal the single-scatter result: {multi} vs {single}"
    );
}

/// Multiple scattering must **only increase**, never decrease, and converge with order.
#[test]
fn multiple_scattering_increases_and_converges() {
    let (ss, se, n, ph, li, l) = (1e-12, 2e-12, 1e12, 1.0, 1.0, 5.0);
    let l1 = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 1, 0.5).unwrap();
    let l2 = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 2, 0.5).unwrap();
    let l4 = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 4, 0.5).unwrap();
    let l16 = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 16, 0.5).unwrap();

    assert!(l2 > l1, "order 2 must exceed order 1");
    assert!(l4 > l2, "order 4 must exceed order 2");
    assert!(l16 > l4, "order 16 must exceed order 4");
    // Convergence: the increment from 8 to 16 orders should be small (r = ω·g = 0.25).
    let l8 = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 8, 0.5).unwrap();
    assert!(
        (l16 - l8) / l16 < 1e-4,
        "series must converge: l8={l8} l16={l16}"
    );
}

/// In a thick medium the multiple-scattering **correction factor** should be well above 1 - exactly why it exists.
#[test]
fn multiple_scattering_corrects_thick_media_underestimation() {
    // A high albedo (pure scattering) makes high orders matter.
    let (ss, se, n, ph, li, l) = (1e-12, 1e-12, 1e13, 1.0, 1.0, 10.0);
    let single = inscatter_along_ray(ss, se, n, ph, li, l, 128).unwrap();
    let multi = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 128, 16, 0.5).unwrap();
    let ratio = multi / single;
    assert!(
        ratio > 1.5,
        "multiple scattering must add significantly in thick media, got ratio {ratio}"
    );
    // But it must not be unbounded: for pure scattering with g=0.5 the limit is 1/(1-0.5) = 2.
    assert!(
        ratio < 2.1,
        "ratio must stay bounded for g=0.5, got {ratio}"
    );
}

/// With a low albedo (strong absorption) the high-order contribution should be small.
#[test]
fn low_albedo_suppresses_higher_orders() {
    // Scattering is only 10% of extinction.
    let (ss, se, n, ph, li, l) = (1e-13, 1e-12, 1e13, 1.0, 1.0, 10.0);
    let single = inscatter_along_ray(ss, se, n, ph, li, l, 128).unwrap();
    let multi = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 128, 16, 0.5).unwrap();
    let ratio = multi / single;
    assert!(
        ratio < 1.1,
        "strong absorption must keep higher orders negligible, got {ratio}"
    );
    assert!(
        ratio >= 1.0,
        "multiple scattering can never reduce brightness"
    );
}

/// The smaller `geometric_factor`, the smaller the high-order contribution.
#[test]
fn geometric_factor_controls_the_series() {
    let (ss, se, n, ph, li, l) = (1e-12, 1e-12, 1e13, 1.0, 1.0, 10.0);
    let small = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 128, 16, 0.1).unwrap();
    let large = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 128, 16, 0.9).unwrap();
    assert!(
        large > small,
        "larger geometric factor must collect more: {large} vs {small}"
    );
}

#[test]
fn multiple_scattering_rejects_invalid_arguments() {
    let (ss, se, n, ph, li, l) = (1e-12, 1e-12, 1e12, 1.0, 1.0, 5.0);
    // orders = 0
    assert!(inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 0, 0.5).is_none());
    // orders above the cap
    assert!(
        inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, MAX_SCATTER_ORDERS + 1, 0.5)
            .is_none()
    );
    // geometric_factor = 0 / negative / >1
    assert!(inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 2, 0.0).is_none());
    assert!(inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 2, -0.1).is_none());
    assert!(inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 2, 1.5).is_none());
    // Underlying parameters invalid (scattering > extinction)
    assert!(inscatter_along_ray_multiple(2e-12, 1e-12, n, ph, li, l, 64, 2, 0.5).is_none());
}

/// The degenerate case of pure scattering with `g = 1` must not loop forever or divide by zero.
#[test]
fn pure_scattering_with_unit_geometric_factor_stays_finite() {
    let (ss, se, n, ph, li, l) = (1e-12, 1e-12, 1e12, 1.0, 1.0, 5.0);
    let v = inscatter_along_ray_multiple(ss, se, n, ph, li, l, 64, 8, 1.0).unwrap();
    assert!(v.is_finite(), "degenerate r=1 case must stay finite: {v}");
    assert!(v > 0.0);
}
// ── Wiring in the exact Mie solution──────────────────────────────────────────────

/// The exact solution must satisfy the optical theorem: `Q_ext == Q_sca` without absorption.
#[test]
fn exact_mie_satisfies_optical_theorem() {
    for x in [0.5, 2.0, 5.0, 10.0, 20.0] {
        let q_sca = mie_scattering_efficiency_exact(x, 1.33).unwrap();
        let q_ext = mie_extinction_efficiency_exact(x, 1.33).unwrap();
        assert!(
            (q_ext - q_sca).abs() <= q_ext.abs() * 1e-10,
            "x={x}: Q_ext {q_ext} != Q_sca {q_sca}"
        );
    }
}

/// The exact solution matches literature magnitudes at medium size parameters.
#[test]
fn exact_mie_matches_literature_at_medium_size() {
    // For m=1.33, x=10 the literature Q_ext is about 2.2.
    let q = mie_extinction_efficiency_exact(10.0, 1.33).unwrap();
    assert!(
        (q - 2.2).abs() / 2.2 < 0.05,
        "Q_ext(1.33, 10) = {q}, expected ≈2.2"
    );
}

/// At large size parameters extinction approaches 2 (the extinction paradox).
#[test]
fn exact_mie_approaches_extinction_paradox() {
    for x in [30.0, 50.0] {
        let q = mie_extinction_efficiency_exact(x, 1.33).unwrap();
        assert!((q - 2.0).abs() < 0.8, "Q_ext({x}) = {q}, expected near 2");
    }
}

/// The exact solution's scattering efficiency must rise monotonically with the size parameter (Rayleigh → Mie regime).
#[test]
fn exact_mie_grows_from_rayleigh_to_mie() {
    let mut prev = 0.0;
    for x in [0.5, 1.0, 2.0, 4.0] {
        let q = mie_scattering_efficiency_exact(x, 1.33).unwrap();
        assert!(q > prev, "Q_sca must grow: x={x} gave {q}, prev {prev}");
        prev = q;
    }
}

/// `best` uses the asymptotic form for `x < 0.3` and the exact solution for `x >= 0.3`.
///
/// On both sides of the switch point it must agree with the corresponding algorithm.
#[test]
fn best_dispatches_at_the_threshold() {
    // Rayleigh regime: should equal the asymptotic form.
    let x_small = 0.1;
    let best = mie_scattering_efficiency_best(x_small, 1.33).unwrap();
    let asym = mie_scattering_efficiency(x_small, 1.33).unwrap();
    assert!(
        (best - asym).abs() <= asym * 1e-12,
        "x={x_small} must use the asymptotic form: {best} vs {asym}"
    );

    // Mie regime: should equal the exact solution.
    let x_large = 5.0;
    let best = mie_scattering_efficiency_best(x_large, 1.33).unwrap();
    let exact = mie_scattering_efficiency_exact(x_large, 1.33).unwrap();
    assert!(
        (best - exact).abs() <= exact * 1e-12,
        "x={x_large} must use the exact solution: {best} vs {exact}"
    );
}

/// In the Rayleigh regime both must scale as `∝ x⁴` (absolute values may differ by a constant factor; see ).
#[test]
fn rayleigh_regime_scales_as_x_fourth() {
    let x1 = 0.01;
    let x2 = 0.1;
    for f in [
        mie_scattering_efficiency as fn(f64, f64) -> Option<f64>,
        mie_scattering_efficiency_exact,
    ] {
        let q1 = f(x1, 1.33).unwrap();
        let q2 = f(x2, 1.33).unwrap();
        let ratio = q2 / q1;
        // 10x the x => 10⁴x the Q.
        assert!(
            (ratio - 1e4).abs() / 1e4 < 0.02,
            "must scale as x⁴: ratio {ratio}"
        );
    }
}

#[test]
fn exact_mie_rejects_invalid() {
    assert!(mie_scattering_efficiency_exact(0.0, 1.33).is_none());
    assert!(mie_scattering_efficiency_exact(-1.0, 1.33).is_none());
    assert!(mie_scattering_efficiency_exact(1.0, 0.0).is_none());
    assert!(mie_scattering_efficiency_exact(f64::NAN, 1.33).is_none());
    assert!(mie_extinction_efficiency_exact(0.0, 1.33).is_none());
    assert!(mie_scattering_efficiency_best(0.0, 1.33).is_none());
}

/// End to end: convert the Q_sca from the exact solution into a cross-section, then compute the shaft brightness.
#[test]
fn exact_mie_feeds_the_scattering_pipeline() {
    // A 1 µm water droplet, 550 nm green light.
    let x = size_parameter(1e-6, 550e-9).unwrap();
    let q_sca = mie_scattering_efficiency_best(x, 1.33).unwrap();
    assert!(q_sca > 0.0);

    // Cross-section = Q_sca · geometric cross-section πr²
    let radius = 0.5e-6;
    let sigma = q_sca * std::f64::consts::PI * radius * radius;
    assert!(sigma > 0.0);

    // Brightness along 60 m of smoke with number density 12.7.
    let lum = inscatter_along_ray(sigma, sigma, 12.7, 1.0, 1.0, 60.0, 128).unwrap();
    assert!(lum > 0.0, "the beam must scatter, got {lum}");
}
// ── Complex refractive index and absorption──────────────────────────────────────────────

/// With `κ = 0` (transparent particles) `Q_abs` must be 0 and the optical theorem must hold.
#[test]
fn zero_imaginary_part_means_no_absorption() {
    for x in [1.0, 5.0, 10.0] {
        let (q_ext, q_sca, q_abs) = mie_efficiencies_complex(x, 1.33, 0.0).unwrap();
        // A tolerance rather than exact equality: `Q_abs = max(Q_ext - Q_sca, 0)`, and subtracting two nearly equal
        // numbers leaves a floating-point residual of order 1e-17. That is documented as floating-point error.
        assert!(
            q_abs <= 1e-12,
            "x={x}: transparent particles absorb nothing, got {q_abs}"
        );
        assert!(
            (q_ext - q_sca).abs() <= q_ext * 1e-10,
            "x={x}: optical theorem must hold, {q_ext} vs {q_sca}"
        );
    }
}

/// `Q_abs` grows monotonically with `κ` - the stronger the absorption, the more energy becomes heat.
#[test]
fn absorption_grows_with_imaginary_part() {
    let x = 5.0;
    let mut prev = -1.0;
    for kappa in [0.0, 0.001, 0.01, 0.1, 0.5] {
        let (_, _, q_abs) = mie_efficiencies_complex(x, 1.33, kappa).unwrap();
        assert!(
            q_abs > prev,
            "Q_abs must grow with kappa: kappa={kappa} gave {q_abs}, prev {prev}"
        );
        prev = q_abs;
    }
}

/// `Q_sca` **decreases** as `κ` grows - absorption takes the energy that would have been scattered.
///
/// Counter-intuitive but correct: absorption and scattering compete for the same incident energy.
#[test]
fn scattering_decreases_with_absorption() {
    let x = 5.0;
    let (_, sca_clear, _) = mie_efficiencies_complex(x, 1.33, 0.0).unwrap();
    let (_, sca_absorbing, _) = mie_efficiencies_complex(x, 1.33, 0.1).unwrap();
    assert!(
        sca_absorbing < sca_clear,
        "absorption must reduce scattering: {sca_absorbing} vs {sca_clear}"
    );
}

/// Three inequalities that always hold.
#[test]
fn efficiency_inequalities_hold() {
    for (x, kappa) in [(1.0, 0.01), (5.0, 0.1), (10.0, 0.5)] {
        let (q_ext, q_sca, q_abs) = mie_efficiencies_complex(x, 1.33, kappa).unwrap();
        assert!(q_abs >= 0.0, "Q_abs must be non-negative");
        assert!(q_ext >= q_sca, "Q_ext >= Q_sca at x={x}, k={kappa}");
        assert!(
            (q_ext - q_sca - q_abs).abs() < 1e-12,
            "Q_abs must equal Q_ext - Q_sca"
        );
        assert!(q_sca <= q_ext * 1.0000001);
    }
}

/// Single-scattering albedo: 1 when transparent, → 0 with strong absorption.
#[test]
fn albedo_reflects_absorption_strength() {
    let x = 5.0;
    let clear = single_scattering_albedo_complex(x, 1.33, 0.0).unwrap();
    assert!(
        (clear - 1.0).abs() < 1e-10,
        "transparent albedo = 1, got {clear}"
    );

    let weak = single_scattering_albedo_complex(x, 1.33, 0.01).unwrap();
    let strong = single_scattering_albedo_complex(x, 1.33, 0.5).unwrap();

    assert!(weak < clear, "absorption lowers albedo: {weak} vs {clear}");
    assert!(
        strong < weak,
        "stronger absorption lowers it further: {strong} vs {weak}"
    );
    assert!((0.0..=1.0).contains(&strong));
}

/// The complex-index version and the real-index version must agree at `κ = 0`.
#[test]
fn complex_matches_real_when_kappa_is_zero() {
    for x in [1.0, 5.0, 10.0] {
        let (q_ext, q_sca, _) = mie_efficiencies_complex(x, 1.33, 0.0).unwrap();
        let sca_exact = mie_scattering_efficiency_exact(x, 1.33).unwrap();
        let ext_exact = mie_extinction_efficiency_exact(x, 1.33).unwrap();
        assert!((q_sca - sca_exact).abs() <= sca_exact * 1e-12);
        assert!((q_ext - ext_exact).abs() <= ext_exact * 1e-12);
    }
}

#[test]
fn complex_rejects_invalid() {
    assert!(mie_efficiencies_complex(0.0, 1.33, 0.01).is_none());
    assert!(mie_efficiencies_complex(1.0, 0.0, 0.01).is_none());
    // The imaginary part must be non-negative.
    assert!(mie_efficiencies_complex(1.0, 1.33, -0.01).is_none());
    assert!(mie_efficiencies_complex(f64::NAN, 1.33, 0.01).is_none());
    assert!(single_scattering_albedo_complex(1.0, 1.33, -0.1).is_none());
}

/// End to end: the shaft through soot (strong absorption) should be much darker than through water droplets (transparent).
#[test]
fn soot_beam_is_dimmer_than_water_beam() {
    let x = size_parameter(1e-6, 550e-9).unwrap();
    let radius = 0.5e-6;
    let geom = std::f64::consts::PI * radius * radius;

    let water = single_scattering_albedo_complex(x, 1.33, 0.0).unwrap();
    let soot = single_scattering_albedo_complex(x, 1.33, 0.5).unwrap();
    assert!(
        water > soot,
        "water albedo {water} should exceed soot {soot}"
    );

    // Scale the brightness by each albedo and verify the ordering.
    let (_, sca_w, _) = mie_efficiencies_complex(x, 1.33, 0.0).unwrap();
    let (_, sca_s, _) = mie_efficiencies_complex(x, 1.33, 0.5).unwrap();
    let l_w = inscatter_along_ray(sca_w * geom, sca_w * geom, 12.7, 1.0, 1.0, 60.0, 128).unwrap();
    let l_s = inscatter_along_ray(sca_s * geom, sca_s * geom, 12.7, 1.0, 1.0, 60.0, 128).unwrap();
    assert!(
        l_w > l_s,
        "water beam {l_w} should be brighter than soot {l_s}"
    );
}
/// **Analytic comparison for `Q_abs`**: for small `x` it must equal `4x·|Im[(m²−1)/(m²+2)]|`.
///
/// This is the Rayleigh-limit absorption formula (a basic electromagnetism result), independent of the Mie series.
/// It pins two things at once:
///
/// * the **absolute scale** of `Q_abs` (previously only structural criteria existed: `>= 0`, `= Q_ext − Q_sca`)
/// * `Q_abs ∝ x` (linear), in contrast to `Q_sca ∝ x⁴`
#[test]
fn rayleigh_qabs_matches_the_analytic_formula() {
    let n = 1.33f64;
    for kappa in [0.001, 0.01] {
        let m = Complex::new(n, kappa);
        let m2 = m * m;
        let ratio = (m2 - Complex::ONE) / (m2 + Complex::new(2.0, 0.0));
        let imag = ratio.im.abs();

        for x in [1e-3, 1e-4] {
            let (_, _, q_abs) = mie_efficiencies_complex(x, n, kappa).unwrap();
            let expect = 4.0 * x * imag;
            assert!(
                (q_abs - expect).abs() / expect < 1e-4,
                "Q_abs at x={x}, kappa={kappa}: {q_abs} expected {expect}"
            );
        }
    }
}

/// `Q_abs` grows **linearly** with `x` while `Q_sca` grows with `x⁴` - the two scalings must separate.
#[test]
fn absorption_scales_linearly_while_scattering_is_quartic() {
    let x1 = 1e-3;
    let x2 = 1e-4;
    let (_, sca1, abs1) = mie_efficiencies_complex(x1, 1.33, 0.01).unwrap();
    let (_, sca2, abs2) = mie_efficiencies_complex(x2, 1.33, 0.01).unwrap();

    // 10x smaller x: absorption 10x smaller, scattering 10⁴x smaller.
    let abs_ratio = abs1 / abs2;
    let sca_ratio = sca1 / sca2;
    assert!(
        (abs_ratio - 10.0).abs() < 0.01,
        "Q_abs must scale linearly, ratio {abs_ratio}"
    );
    assert!(
        (sca_ratio - 1e4).abs() / 1e4 < 0.01,
        "Q_sca must scale as x^4, ratio {sca_ratio}"
    );
}
/// **Large size parameters**: even at `x` = 1000 the extinction efficiency still converges to 2 (the extinction paradox).
///
/// This test pins two things:
///
/// 1. `MAX_MIE_ORDER` raised from 200 to 2000, usable up to `x ≤ ~1900`
/// 2. the batched solve cuts complexity from `O(nmax²)` to `O(nmax)` - otherwise `x = 1000` takes seconds
#[test]
fn extinction_paradox_holds_up_to_x_1000() {
    let mut prev = f64::INFINITY;
    for x in [200.0, 500.0, 1000.0] {
        let (q_ext, q_sca, q_abs) = mie_efficiencies_complex(x, 1.33, 0.001).unwrap();
        assert!(q_ext.is_finite() && q_ext > 0.0);
        assert!(
            (q_ext - 2.0).abs() < 0.1,
            "Q_ext at x={x} = {q_ext}, expected ≈2"
        );
        assert!(q_sca >= 0.0 && q_abs >= 0.0);
        assert!((q_sca + q_abs - q_ext).abs() < 1e-9);
        // Convergence trend: the larger x, the closer to 2.
        assert!(q_ext < prev, "Q_ext must approach 2 from above at x={x}");
        prev = q_ext;
    }
}

/// The batched solve and the per-order solve must give **identical** results (same algorithm, only the series cached).
#[test]
fn series_solver_matches_single_order_calls() {
    use mps_formula::bessel::mie_coefficients_series;
    use mps_formula::bessel::{Complex, mie_coefficient_a, mie_coefficient_b};

    for x in [0.5, 5.0, 30.0] {
        let m = Complex::new(1.33, 0.01);
        let nmax = mps_formula::bessel::mie_max_order(x).unwrap();
        let (a, b) = mie_coefficients_series(m, x, nmax).unwrap();
        for n in 1..=nmax.min(8) as usize {
            let sa = mie_coefficient_a(m, x, n as u32).unwrap();
            let sb = mie_coefficient_b(m, x, n as u32).unwrap();
            assert!(
                (a[n].re - sa.re).abs() < 1e-12 && (a[n].im - sa.im).abs() < 1e-12,
                "a_{n} at x={x}: {:?} vs {:?}",
                a[n],
                sa
            );
            assert!(
                (b[n].re - sb.re).abs() < 1e-12 && (b[n].im - sb.im).abs() < 1e-12,
                "b_{n} at x={x}: {:?} vs {:?}",
                b[n],
                sb
            );
        }
    }
}

/// The batched solve **must be fast** for large `x`: the practical precondition for raising the cap.
///
/// The threshold is 50 ms (generous). An `O(nmax²)` implementation would take seconds.
#[test]
fn series_solver_is_fast_at_large_size_parameter() {
    let t0 = std::time::Instant::now();
    let _ = mie_efficiencies_complex(1000.0, 1.33, 0.001).unwrap();
    let dt = t0.elapsed();
    assert!(
        dt.as_millis() < 50,
        "x=1000 took {dt:?}, batch solver should be sub-50ms"
    );
}
// ── Per-step analytic integration────────────────────────────────────────────────

/// Optically thin medium: `L → σ_sca·n·p·I·length` (closed form).
#[test]
fn thin_medium_matches_the_analytic_formula() {
    let (ss, se, n, len) = (1e-3, 2e-3, 1.0, 10.0);
    let l = inscatter_along_ray(ss, se, n, 1.0, 1.0, len, 64).unwrap();
    let expect = ss * n * len; // τ ≈ 0.02, almost no attenuation
    assert!(
        (l - expect).abs() / expect < 0.02,
        "thin medium L = {l}, expected ≈{expect}"
    );
}

/// A very thick medium must **saturate at the albedo**, not drop to zero.
///
/// This is a regression test: the old midpoint rule underflowed `exp(−τ_step)` for `τ_step > 700`,
/// so `sqrt(0) = 0` and the whole view ray's brightness was silently computed as 0.
#[test]
fn extremely_thick_medium_saturates_at_albedo() {
    // τ = σ_ext·n·L = 2e-3 · 1e13 · 10 = 2e11 - far beyond what any midpoint step can represent.
    let (ss, se) = (1e-3, 2e-3);
    let l = inscatter_along_ray(ss, se, 1e13, 1.0, 1.0, 10.0, 64).unwrap();
    let albedo = ss / se; // = 0.5
    assert!(
        (l - albedo).abs() / albedo < 0.01,
        "thick medium must saturate at albedo {albedo}, got {l}"
    );
    assert!(l > 0.0, "must never silently collapse to zero");
}

/// Brightness is **non-decreasing** in optical depth and transitions continuously from the thin regime to saturation.
#[test]
fn brightness_grows_monotonically_with_thickness() {
    let (ss, se) = (1e-3, 2e-3);
    let mut prev = -1.0;
    for n in [1e0f64, 1e2, 1e4, 1e6, 1e8, 1e10, 1e12] {
        let l = inscatter_along_ray(ss, se, n, 1.0, 1.0, 10.0, 256).unwrap();
        assert!(
            l >= prev - 1e-12,
            "brightness must not decrease: n={n} gave {l}, previous {prev}"
        );
        prev = l;
    }
    // It finally saturates near the albedo.
    assert!((prev - 0.5).abs() < 0.02, "saturated value {prev}");
}

/// A purely absorbing medium (`σ_sca = 0`) has no scattered brightness.
#[test]
fn pure_absorber_has_no_scattered_light() {
    let l = inscatter_along_ray(0.0, 1e-3, 1e10, 1.0, 1.0, 10.0, 64).unwrap();
    assert_eq!(l, 0.0);
}

/// The per-step analytic integration is insensitive to the scalar `steps` (same physics, only the sampling density).
///
/// The per-step analytic integration is exact for **piecewise-uniform** density, so with enough `steps` the result should converge;
/// only spatial variation in density needs more steps.
#[test]
fn result_is_insensitive_to_step_count_for_uniform_media() {
    let (ss, se, n) = (1e-3, 2e-3, 1e1);
    let coarse = inscatter_along_ray(ss, se, n, 1.0, 1.0, 10.0, 8).unwrap();
    let fine = inscatter_along_ray(ss, se, n, 1.0, 1.0, 10.0, 512).unwrap();
    assert!(
        (coarse - fine).abs() / fine < 1e-9,
        "uniform medium should be step-count independent: {coarse} vs {fine}"
    );
}
