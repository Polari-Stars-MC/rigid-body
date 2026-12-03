//! Tests for the **spectral** version of the Tyndall effect.
//!
//! The core assertion is that physical law: **in a thick medium blue light is scattered away first, so the shaft turns red**.
//! This has the same origin as a sunset, and is the only visual payoff of the per-channel version over the scalar one.

use mps_formula::tyndall_spectral::{
    BLUE_NM, RED_NM, SpectralLuminance, SpectralOptics, cie_color_matching,
    inscatter_rgb_from_particles, inscatter_rgb_uniform, inscatter_spectral,
    inscatter_spectral_full, inscatter_spectral_through_particles, mie_spectral_samples,
    spectral_albedo, spectral_samples_to_rgb, spectral_transmittance, wavelength_to_rgb,
    xyz_to_linear_srgb,
};

const EPS: f64 = 1e-12;

#[test]
fn wavelength_to_rgb_covers_the_visible_spectrum() {
    // Non-zero output across the visible band.
    for nm in [400.0, 450.0, 500.0, 550.0, 600.0, 650.0, 700.0] {
        let (r, g, b) = wavelength_to_rgb(nm * 1e-9).unwrap();
        assert!(
            r > 0.0 || g > 0.0 || b > 0.0,
            "{nm} nm should produce some colour, got ({r}, {g}, {b})"
        );
    }
    // All zero outside the visible band (not an error).
    assert_eq!(wavelength_to_rgb(300e-9).unwrap(), (0.0, 0.0, 0.0));
    assert_eq!(wavelength_to_rgb(900e-9).unwrap(), (0.0, 0.0, 0.0));
    // Only non-finite values are an error.
    assert!(wavelength_to_rgb(f64::NAN).is_none());
}

#[test]
fn wavelength_to_rgb_gives_expected_primaries() {
    // 450 nm should be blue-dominant.
    let (r, _, b) = wavelength_to_rgb(450e-9).unwrap();
    assert!(b > r, "450nm should be blue-dominant: r={r} b={b}");

    // 550 nm should be green-dominant.
    let (r, g, b) = wavelength_to_rgb(550e-9).unwrap();
    assert!(
        g > r && g > b,
        "550nm should be green-dominant: {r},{g},{b}"
    );

    // 650 nm should be red-dominant.
    let (r, g, b) = wavelength_to_rgb(650e-9).unwrap();
    assert!(r > g && r > b, "650nm should be red-dominant: {r},{g},{b}");
}

#[test]
fn wavelength_to_rgb_stays_in_unit_range() {
    let mut nm = 380.0;
    while nm <= 780.0 {
        let (r, g, b) = wavelength_to_rgb(nm * 1e-9).unwrap();
        for (name, v) in [("r", r), ("g", g), ("b", b)] {
            assert!(
                (0.0..=1.0).contains(&v),
                "{nm}nm channel {name} = {v} out of range"
            );
        }
        nm += 10.0;
    }
}

/// Scaling relation of `from_monochrome`: `σ ∝ λ^(-n)`.
#[test]
fn monochrome_expansion_follows_the_wavelength_law() {
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 1.0).unwrap();
    assert!(o.is_valid());

    // n = 1: the blue (450 nm) cross-section should be 650/450 times the red (650 nm) one.
    let ratio = o.sigma_sca_b / o.sigma_sca_r;
    let expect = RED_NM / BLUE_NM;
    assert!(
        (ratio - expect).abs() / expect < 1e-9,
        "n=1 should give ratio {expect}, got {ratio}"
    );
    // Green sits in between.
    assert!(o.sigma_sca_b > o.sigma_sca_g && o.sigma_sca_g > o.sigma_sca_r);
}

/// `n = 0` degenerates to no wavelength dependence (all three channels equal).
#[test]
fn zero_exponent_is_channel_flat() {
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 0.0).unwrap();
    assert!((o.sigma_sca_r - o.sigma_sca_g).abs() / o.sigma_sca_g < EPS);
    assert!((o.sigma_sca_g - o.sigma_sca_b).abs() / o.sigma_sca_b < EPS);
}

/// `n = 4` is the Rayleigh limit: the blue/red ratio should be (650/450)⁴ ≈ 4.35.
#[test]
fn rayleigh_exponent_gives_strong_blue_bias() {
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 4.0).unwrap();
    let ratio = o.sigma_sca_b / o.sigma_sca_r;
    let expect = (RED_NM / BLUE_NM).powi(4);
    assert!(
        (ratio - expect).abs() / expect < 1e-9,
        "n=4 should give {expect}, got {ratio}"
    );
    assert!(ratio > 4.0, "rayleigh must be strongly blue-biased");
}

#[test]
fn monochrome_expansion_rejects_invalid() {
    // Scattering > extinction
    assert!(SpectralOptics::from_monochrome(2e-12, 1e-12, 1e-6, 550e-9, 1.0).is_none());
    // Non-positive mass
    assert!(SpectralOptics::from_monochrome(1e-12, 1e-12, 0.0, 550e-9, 1.0).is_none());
    // Non-positive reference wavelength
    assert!(SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 0.0, 1.0).is_none());
    // Non-finite
    assert!(SpectralOptics::from_monochrome(f64::NAN, 1e-12, 1e-6, 550e-9, 1.0).is_none());
}

/// **Core physical assertion**: after passing through a thick medium blue light attenuates faster than red → the transmitted light turns red.
#[test]
fn blue_is_attenuated_faster_than_red() {
    // Mie regime (n = 1): the blue cross-section is slightly larger.
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 1.0).unwrap();

    // Thin: all three channels are close to 1.
    let thin = spectral_transmittance(o, 1e10, 1.0).unwrap();
    assert!(thin.r > 0.9 && thin.b > 0.9);

    // Thick: everything attenuates, but blue attenuates more.
    let thick = spectral_transmittance(o, 1e13, 1.0).unwrap();
    assert!(
        thick.r > thick.b,
        "red must survive better than blue: r={} b={}",
        thick.r,
        thick.b
    );
    assert!(
        thick.g > thick.b,
        "green must also survive better than blue"
    );
}

/// Under the same conditions the **forward-scattered** shaft brightness also saturates first in blue (faster extinction).
#[test]
fn spectral_inscatter_shows_the_reddening() {
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 1.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };

    // Moderately high optical depth: the extinction difference becomes significant.
    let v = inscatter_spectral(o, 1e13, 1.0, white, 4.0, 256).unwrap();
    assert!(v.is_finite_non_negative());

    let (r, g, b) = v.normalized();
    assert!(
        r > b,
        "the beam must be warm (r > b) after travelling: normalized ({r}, {g}, {b})"
    );
}

/// With no wavelength dependence the three channels must be **exactly equal** (consistent with the scalar version).
#[test]
fn flat_optics_gives_identical_channels() {
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 0.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    let v = inscatter_spectral(o, 1e12, 1.0, white, 5.0, 128).unwrap();
    assert!((v.r - v.g).abs() / v.g.max(EPS) < 1e-12);
    assert!((v.g - v.b).abs() / v.b.max(EPS) < 1e-12);
}

/// Single-channel incident light lights up only its own channel.
#[test]
fn per_channel_light_isolates_channels() {
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 1.0).unwrap();
    let red_only = SpectralLuminance {
        r: 1.0,
        g: 0.0,
        b: 0.0,
    };
    let v = inscatter_spectral(o, 1e12, 1.0, red_only, 3.0, 64).unwrap();
    assert!(v.r > 0.0);
    assert_eq!(v.g, 0.0);
    assert_eq!(v.b, 0.0);
}

#[test]
fn spectral_inscatter_scales_with_density_and_length() {
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 1.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    let a = inscatter_spectral(o, 1e11, 1.0, white, 2.0, 128).unwrap();
    let b = inscatter_spectral(o, 1e12, 1.0, white, 2.0, 128).unwrap();
    let c = inscatter_spectral(o, 1e11, 1.0, white, 6.0, 128).unwrap();
    // 10x the number density → brightness at least rises (extinction grows too, so not strictly 10x).
    assert!(b.luminance() > a.luminance());
    // 3x the length → brightness rises.
    assert!(c.luminance() > a.luminance());
}

#[test]
fn spectral_inscatter_rejects_invalid() {
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 1.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    // steps = 0
    assert!(inscatter_spectral(o, 1e12, 1.0, white, 1.0, 0).is_none());
    // Negative length
    assert!(inscatter_spectral(o, 1e12, 1.0, white, -1.0, 8).is_none());
    // Negative incident light
    let neg = SpectralLuminance {
        r: -1.0,
        g: 0.0,
        b: 0.0,
    };
    assert!(inscatter_spectral(o, 1e12, 1.0, neg, 1.0, 8).is_none());
    // Invalid optical parameters
    let bad = SpectralOptics {
        sigma_sca_r: 2e-12,
        sigma_sca_g: 1e-12,
        sigma_sca_b: 1e-12,
        sigma_ext_r: 1e-12,
        sigma_ext_g: 1e-12,
        sigma_ext_b: 1e-12,
        mass: 1e-6,
    };
    assert!(inscatter_spectral(bad, 1e12, 1.0, white, 1.0, 8).is_none());
}

/// The channel difference in albedo comes from **different scattering and absorption exponents**; the direction needs care.
///
/// Setup: `σ_sca = 1e-12`, `σ_ext = 2e-12` (i.e. half absorbed), scattering exponent 1,
/// absorption exponent 0 (grey body). Then:
///
/// ```text
/// blue scatters more strongly (λ⁻¹) while its absorption part is unchanged → blue has the higher albedo
/// ```
///
/// This looks like a contradiction with "the shaft turns red", but it is not: **reddening comes from faster extinction, not from a lower
/// albedo**. Blue has the larger σ_ext → attenuates faster → what is left at a distance is red. Albedo describes
/// "how much of the extinguished light is scattered out", which is a different quantity.
///
/// Only if absorption is also strongly blue-biased (`absorption_exponent > 0`) does blue's albedo drop.
#[test]
fn spectral_albedo_reflects_the_scattering_absorption_split() {
    // Grey-body absorption (n_abs = 0): blue scatters more → higher albedo.
    let gray = SpectralOptics::from_monochrome(1e-12, 2e-12, 1e-6, 550e-9, 1.0).unwrap();
    let a = spectral_albedo(gray).unwrap();
    assert!((0.0..=1.0).contains(&a.r));
    assert!((0.0..=1.0).contains(&a.b));
    assert!(
        a.b > a.r,
        "with grey absorption, blue keeps a higher albedo (stronger scattering): b={} r={}",
        a.b,
        a.r
    );

    // Absorption is strongly blue-biased too (n_abs = 1, same as scattering): the albedo flattens across channels.
    let absorbing =
        SpectralOptics::from_monochrome_split(1e-12, 2e-12, 1e-6, 550e-9, 1.0, 1.0).unwrap();
    let b = spectral_albedo(absorbing).unwrap();
    assert!(
        (b.b - b.r).abs() < 1e-9,
        "when both scale equally the albedo is channel-flat: b={} r={}",
        b.b,
        b.r
    );

    // Purely scattering medium (σ_sca == σ_ext): albedo is always 1, independent of the exponents.
    let pure = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 4.0).unwrap();
    let c = spectral_albedo(pure).unwrap();
    assert!((c.r - 1.0).abs() < 1e-12 && (c.b - 1.0).abs() < 1e-12);
}

#[test]
fn luminance_uses_rec709_weights() {
    // Pure green should be brighter than pure red (0.7152 > 0.2126).
    let green = SpectralLuminance {
        r: 0.0,
        g: 1.0,
        b: 0.0,
    };
    let red = SpectralLuminance {
        r: 1.0,
        g: 0.0,
        b: 0.0,
    };
    assert!(green.luminance() > red.luminance());
    // Pure white = 1.
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    assert!((white.luminance() - 1.0).abs() < 1e-12);
}

#[test]
fn normalized_handles_zero_safely() {
    // All zero must not produce NaN.
    assert_eq!(SpectralLuminance::ZERO.normalized(), (0.0, 0.0, 0.0));
    let v = SpectralLuminance {
        r: 2.0,
        g: 1.0,
        b: 0.5,
    };
    assert_eq!(v.normalized(), (1.0, 0.5, 0.25));
}

// ── Particle-driven spectral scattering───────────────────────────────────────────

/// The most critical implementation detail: **the three channels' transmittance must be accumulated independently**.
///
/// With a single scalar transmittance, blue would not attenuate faster than red and the "reddening" would disappear. This test
/// amplifies the difference with an excessive optical depth, so a degraded implementation fails immediately.
/// The three channels' transmittance must be **accumulated independently**, and the "reddening" appears only at **high optical depth**.
///
/// ## Two physical conclusions that are easy to get wrong
///
/// **1. Optically thin (τ ≪ 1): blue is always brighter.**
///
/// ```text
/// L(λ) ∝ σ_sca(λ) · (1 - exp(-τ(λ))) ≈ σ_sca(λ) · τ(λ) ∝ σ_sca(λ)
/// ```
///
/// Blue has the larger `σ_sca`, so it scatters more. Counter-intuitive but correct.
///
/// **2. Optically thick (τ ≫ 1): red wins.**
///
/// `1 - exp(-τ)` saturates at 1, so the only remaining channel difference comes from **absorption**: once blue is absorbed it is no longer
/// scattered out. So "thick smoke turns red" requires both `σ_ext > σ_sca` (absorption) and enough optical
/// depth.
///
/// ## Magnitudes matter
///
/// `sample_number_density` returns the **true number density** after Poly6 kernel normalization - for a
/// particle cloud with 0.1 m spacing and a 0.8 m kernel radius, `n ≈ 12.7`. To get `τ = σ·n·L ≈ 1`,
/// `σ` must be of order `1e-3`, not `1e-12` (the latter is a **single-molecule** cross-section, 9 orders of magnitude off).
#[test]
fn particle_spectral_keeps_per_channel_transmittance() {
    let positions: Vec<[f64; 3]> = (0..60).map(|i| [i as f64 * 0.1, 0.0, 0.0]).collect();
    // Scattering exponent 1 (Mie regime), absorption exponent 4 (strong blue-end absorption), sigma = 1e-2 so that tau ≫ 1.
    let o = SpectralOptics::from_monochrome_split(1e-2, 4e-2, 1e-6, 550e-9, 1.0, 4.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };

    let v = inscatter_spectral_through_particles(
        &positions,
        o,
        [-0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        60.0,
        0.8,
        1.0,
        white,
        256,
    )
    .unwrap();

    assert!(v.is_finite_non_negative());
    assert!(v.luminance() > 0.0, "the beam must scatter something");
    assert!(
        v.r > v.b,
        "optically thick + blue absorption must be warm: r={} b={}",
        v.r,
        v.b
    );
}

/// The same medium **optically thin** must be blue-stronger - a contrast with the above, pinning "thickness decides the direction
/// of the colour shift", a counter-intuitive conclusion.
#[test]
fn optically_thin_medium_stays_blue() {
    let positions: Vec<[f64; 3]> = (0..60).map(|i| [i as f64 * 0.1, 0.0, 0.0]).collect();
    // Same exponent relations but sigma 100x smaller => tau ≪ 1.
    let o = SpectralOptics::from_monochrome_split(1e-4, 4e-4, 1e-6, 550e-9, 1.0, 4.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    let v = inscatter_spectral_through_particles(
        &positions,
        o,
        [-0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        60.0,
        0.8,
        1.0,
        white,
        256,
    )
    .unwrap();
    assert!(
        v.b > v.r,
        "optically thin scattering is blue-dominant: r={} b={}",
        v.r,
        v.b
    );
}
/// Contrast: in a **purely scattering** medium blue is always brighter regardless of thickness - a direct verification
/// of the conclusion above, and a guard against someone "fixing" the implementation to match wrong intuition.
#[test]
fn pure_scattering_stays_blue_regardless_of_thickness() {
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 1.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    for count in [3usize, 10, 40, 120] {
        let positions: Vec<[f64; 3]> = (0..count).map(|i| [i as f64 * 0.15, 0.0, 0.0]).collect();
        let v = inscatter_spectral_through_particles(
            &positions,
            o,
            [-1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            8.0,
            0.8,
            1.0,
            white,
            128,
        )
        .unwrap();
        // Pure scattering: blue is stronger, and the ratio is always the σ_sca ratio.
        assert!(
            v.b > v.r,
            "pure scattering must stay blue at count={count}: r={} b={}",
            v.r,
            v.b
        );
    }
}

/// With no wavelength dependence the three channels must be equal (consistent with the scalar implementation).
#[test]
fn particle_spectral_flat_optics_match_scalar() {
    let positions: Vec<[f64; 3]> = (0..20).map(|i| [i as f64 * 0.25, 0.0, 0.0]).collect();
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 0.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };

    let v = inscatter_spectral_through_particles(
        &positions,
        o,
        [-1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        6.0,
        0.8,
        1.0,
        white,
        96,
    )
    .unwrap();

    // The three channels agree.
    assert!((v.r - v.g).abs() / v.g.max(1e-30) < 1e-12);
    assert!((v.g - v.b).abs() / v.b.max(1e-30) < 1e-12);

    // Compare with the scalar version: same particles, same parameters, brightness should agree.
    use mps_formula::tyndall_particles::{ParticleOptics, inscatter_through_particles};
    let scalar = inscatter_through_particles(
        &positions,
        ParticleOptics {
            sigma_sca: 1e-12,
            sigma_ext: 1e-12,
            mass: 1e-6,
        },
        [-1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        6.0,
        0.8,
        1.0,
        1.0,
        96,
    )
    .unwrap();
    assert!(
        (v.r - scalar).abs() / scalar.max(1e-30) < 1e-9,
        "flat spectral must equal the scalar result: {} vs {scalar}",
        v.r
    );
}

/// All zero when the view ray misses the particle cloud.
#[test]
fn particle_spectral_is_zero_when_ray_misses() {
    let positions = vec![[0.0, 0.0, 0.0], [0.2, 0.0, 0.0]];
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 1.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    let v = inscatter_spectral_through_particles(
        &positions,
        o,
        [-1.0, 50.0, 0.0],
        [1.0, 0.0, 0.0],
        4.0,
        0.5,
        1.0,
        white,
        32,
    )
    .unwrap();
    assert_eq!(v, SpectralLuminance::ZERO);
}

#[test]
fn particle_spectral_rejects_bad_arguments() {
    let positions = vec![[0.0, 0.0, 0.0]];
    let o = SpectralOptics::from_monochrome(1e-12, 1e-12, 1e-6, 550e-9, 1.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };

    // Non-normalized direction.
    assert!(
        inscatter_spectral_through_particles(
            &positions,
            o,
            [0.0; 3],
            [2.0, 0.0, 0.0],
            1.0,
            0.5,
            1.0,
            white,
            8
        )
        .is_none()
    );
    // steps = 0
    assert!(
        inscatter_spectral_through_particles(
            &positions,
            o,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            1.0,
            0.5,
            1.0,
            white,
            0
        )
        .is_none()
    );
    // Negative length
    assert!(
        inscatter_spectral_through_particles(
            &positions,
            o,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            -1.0,
            0.5,
            1.0,
            white,
            8
        )
        .is_none()
    );
    // Negative incident light
    let neg = SpectralLuminance {
        r: -1.0,
        g: 0.0,
        b: 0.0,
    };
    assert!(
        inscatter_spectral_through_particles(
            &positions,
            o,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            1.0,
            0.5,
            1.0,
            neg,
            8
        )
        .is_none()
    );
}
// ── Full version: particles + spectrum + multiple scattering + acceleration────────────────────────

/// `orders = 1` must be **bit-identical** to the single-scattering version.
#[test]
fn full_with_one_order_matches_single_scatter() {
    let positions: Vec<[f64; 3]> = (0..80).map(|i| [i as f64 * 0.05, 0.0, 0.0]).collect();
    let o = SpectralOptics::from_monochrome_split(1e-2, 4e-2, 1e-6, 550e-9, 1.0, 4.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    let args = ([-0.5, 0.0, 0.0], [1.0, 0.0, 0.0], 8.0, 0.8, 1.0);

    let single = inscatter_spectral_through_particles(
        &positions, o, args.0, args.1, args.2, args.3, args.4, white, 64,
    )
    .unwrap();
    let full = inscatter_spectral_full(
        &positions, o, args.0, args.1, args.2, args.3, args.4, white, 64, 1, 0.5,
    )
    .unwrap();

    assert!((full.r - single.r).abs() <= single.r.max(1e-30) * 1e-15);
    assert!((full.g - single.g).abs() <= single.g.max(1e-30) * 1e-15);
    assert!((full.b - single.b).abs() <= single.b.max(1e-30) * 1e-15);
}

/// **Each channel uses its own albedo** - the crux of per-channel multiple scattering.
///
/// If the three channels shared one `r = ω·g`, the correction factor would be identical and half the physics
/// ("high-order scattering is reddened too") would be lost. This test builds a medium with clearly different per-channel albedos and checks that the correction factors differ.
#[test]
fn full_uses_per_channel_albedo_for_the_series() {
    let positions: Vec<[f64; 3]> = (0..80).map(|i| [i as f64 * 0.05, 0.0, 0.0]).collect();
    // Red channel: nearly pure scattering (ω_r ≈ 1); blue channel: strong absorption (ω_b clearly < 1).
    let o = SpectralOptics {
        sigma_sca_r: 1e-2,
        sigma_sca_g: 5e-3,
        sigma_sca_b: 1e-3,
        sigma_ext_r: 1.01e-2, // ω_r ≈ 0.99
        sigma_ext_g: 2e-2,    // ω_g = 0.25
        sigma_ext_b: 5e-2,    // ω_b = 0.02
        mass: 1e-6,
    };
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    let args = ([-0.5, 0.0, 0.0], [1.0, 0.0, 0.0], 8.0, 0.8, 1.0);

    let single = inscatter_spectral_through_particles(
        &positions, o, args.0, args.1, args.2, args.3, args.4, white, 64,
    )
    .unwrap();
    let full = inscatter_spectral_full(
        &positions, o, args.0, args.1, args.2, args.3, args.4, white, 64, 12, 0.5,
    )
    .unwrap();

    let ratio_r = full.r / single.r;
    let ratio_g = full.g / single.g;
    let ratio_b = full.b / single.b;

    // The red channel has the highest albedo => the largest high-order contribution; the blue channel is almost fully absorbing => almost no gain.
    assert!(
        ratio_r > ratio_g,
        "red has the highest albedo, so its series gain must be largest: r={ratio_r} g={ratio_g}"
    );
    assert!(
        ratio_g > ratio_b,
        "blue is nearly absorbing, so its gain must be smallest: g={ratio_g} b={ratio_b}"
    );
    assert!(ratio_b >= 1.0, "gain can never be below 1");
    // Red channel ω≈0.99, g=0.5 => r≈0.495, 12-order limit about 1.98.
    assert!(
        ratio_r < 2.05,
        "red gain must stay bounded for g=0.5, got {ratio_r}"
    );
}

#[test]
fn full_rejects_invalid_orders_and_factor() {
    let positions = vec![[0.0; 3]];
    let o = SpectralOptics::from_monochrome(1e-2, 2e-2, 1e-6, 550e-9, 1.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    let args = ([0.0; 3], [1.0, 0.0, 0.0], 1.0, 0.8, 1.0);
    // orders = 0
    assert!(
        inscatter_spectral_full(
            &positions, o, args.0, args.1, args.2, args.3, args.4, white, 8, 0, 0.5
        )
        .is_none()
    );
    // orders above the cap
    assert!(
        inscatter_spectral_full(
            &positions, o, args.0, args.1, args.2, args.3, args.4, white, 8, 99, 0.5
        )
        .is_none()
    );
    // Invalid geometric_factor
    assert!(
        inscatter_spectral_full(
            &positions, o, args.0, args.1, args.2, args.3, args.4, white, 8, 2, 0.0
        )
        .is_none()
    );
    assert!(
        inscatter_spectral_full(
            &positions, o, args.0, args.1, args.2, args.3, args.4, white, 8, 2, 1.5
        )
        .is_none()
    );
}

/// The full version must increase monotonically with order.
#[test]
fn full_increases_with_order() {
    let positions: Vec<[f64; 3]> = (0..80).map(|i| [i as f64 * 0.05, 0.0, 0.0]).collect();
    let o = SpectralOptics::from_monochrome(1e-2, 2e-2, 1e-6, 550e-9, 1.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };
    let args = ([-0.5, 0.0, 0.0], [1.0, 0.0, 0.0], 8.0, 0.8, 1.0);
    let l1 = inscatter_spectral_full(
        &positions, o, args.0, args.1, args.2, args.3, args.4, white, 64, 1, 0.5,
    )
    .unwrap();
    let l4 = inscatter_spectral_full(
        &positions, o, args.0, args.1, args.2, args.3, args.4, white, 64, 4, 0.5,
    )
    .unwrap();
    assert!(l4.luminance() > l1.luminance());
}
// ── Spectrum from the exact Mie solution────────────────────────────────────────────

/// Small particles (Rayleigh regime) must be **strongly blue**: `σ_sca(blue) ≫ σ_sca(red)`.
///
/// A 10 nm water droplet: `x = πd/λ ≈ 0.057` (blue end) to `0.048` (red end), deep in the Rayleigh regime.
/// Theoretically `σ ∝ λ⁻⁴`, so the blue/red ratio should approach `(650/450)⁴ ≈ 4.35`.
#[test]
fn tiny_particles_scatter_blue_far_more_than_red() {
    let o = SpectralOptics::from_mie(10e-9, 1.33, 0.0, 1000.0).unwrap();
    assert!(o.is_valid());
    let ratio = o.sigma_sca_b / o.sigma_sca_r;
    let expect = (RED_NM / BLUE_NM).powi(4);
    assert!(
        (ratio - expect).abs() / expect < 0.15,
        "rayleigh ratio {ratio} should be near {expect}"
    );
    assert!(o.sigma_sca_b > o.sigma_sca_g && o.sigma_sca_g > o.sigma_sca_r);
}

/// For large particles (Mie/geometric regime) the channel difference must be **far smaller** than in the Rayleigh regime.
///
/// A 5 µm water droplet: `x ≈ 28` (blue end) to `24` (red end), already in the geometric-optics regime.
/// Here `Q → 2` and the three channels converge (colour nearly neutral).
#[test]
fn large_particles_are_nearly_colour_neutral() {
    let o = SpectralOptics::from_mie(5e-6, 1.33, 0.0, 1000.0).unwrap();
    let ratio = o.sigma_sca_b / o.sigma_sca_r;
    // Compared with 4.35 in the Rayleigh regime, this should be close to 1.
    assert!(
        (ratio - 1.0).abs() < 0.35,
        "large particles should be near-neutral, got {ratio}"
    );
}

/// Transparent particles have `σ_ext == σ_sca` (no absorption).
#[test]
fn transparent_particles_have_no_absorption() {
    let o = SpectralOptics::from_mie(1e-6, 1.33, 0.0, 1000.0).unwrap();
    for (s, e) in [
        (o.sigma_sca_r, o.sigma_ext_r),
        (o.sigma_sca_g, o.sigma_ext_g),
        (o.sigma_sca_b, o.sigma_ext_b),
    ] {
        assert!((e - s).abs() <= s * 1e-10, "sigma_ext {e} != sigma_sca {s}");
    }
}

/// Absorbing particles have `σ_ext > σ_sca`, with stronger absorption at the blue end (the signature of soot).
#[test]
fn absorbing_particles_lose_blue_light() {
    let clean = SpectralOptics::from_mie(1e-6, 1.5, 0.0, 1800.0).unwrap();
    let soot = SpectralOptics::from_mie(1e-6, 1.5, 0.3, 1800.0).unwrap();

    // Soot has larger extinction (the absorption contribution).
    assert!(soot.sigma_ext_b > clean.sigma_ext_b);

    // Soot's albedo is below that of transparent particles.
    let albedo = |o: &SpectralOptics| spectral_albedo(*o).unwrap();
    let a_clean = albedo(&clean);
    let a_soot = albedo(&soot);
    assert!(
        a_soot.g < a_clean.g,
        "soot albedo {} should be below clean {}",
        a_soot.g,
        a_clean.g
    );
}

/// Mass is consistent with the geometry: `ρ·πd³/6`.
#[test]
fn mass_follows_the_sphere_formula() {
    let d = 1e-6;
    let rho = 2650.0;
    let o = SpectralOptics::from_mie(d, 1.5, 0.0, rho).unwrap();
    let expect = rho * std::f64::consts::PI * d.powi(3) / 6.0;
    assert!((o.mass - expect).abs() / expect < 1e-12);
}

/// Cross-sections must be non-negative and `σ_ext >= σ_sca` (a structural constraint).
#[test]
fn from_mie_respects_the_structural_constraints() {
    for (d, kappa) in [(10e-9, 0.0), (1e-6, 0.0), (1e-6, 0.5), (10e-6, 0.1)] {
        let o = SpectralOptics::from_mie(d, 1.5, kappa, 2000.0).unwrap();
        assert!(o.sigma_sca_r >= 0.0 && o.sigma_sca_g >= 0.0 && o.sigma_sca_b >= 0.0);
        assert!(o.sigma_ext_r >= o.sigma_sca_r);
        assert!(o.sigma_ext_g >= o.sigma_sca_g);
        assert!(o.sigma_ext_b >= o.sigma_sca_b);
    }
}

/// Relation to the power-law fit: the exponent fitted in the Rayleigh regime should be close to 4.
///
/// Take three points from `from_mie` and invert the exponent of `σ ∝ λ^(-n)`.
#[test]
fn rayleigh_regime_recovers_the_power_law_exponent() {
    let o = SpectralOptics::from_mie(10e-9, 1.33, 0.0, 1000.0).unwrap();
    // n = ln(σ_r/σ_b) / ln(λ_b/λ_r)
    let n = (o.sigma_sca_r / o.sigma_sca_b).ln() / ((BLUE_NM * 1e-9) / (RED_NM * 1e-9)).ln();
    assert!(
        (n - 4.0).abs() < 0.5,
        "rayleigh exponent should be ≈4, got {n}"
    );
}

#[test]
fn from_mie_rejects_invalid() {
    assert!(SpectralOptics::from_mie(0.0, 1.33, 0.0, 1000.0).is_none());
    assert!(SpectralOptics::from_mie(-1e-6, 1.33, 0.0, 1000.0).is_none());
    assert!(SpectralOptics::from_mie(1e-6, 0.0, 0.0, 1000.0).is_none());
    assert!(SpectralOptics::from_mie(1e-6, 1.33, -0.1, 1000.0).is_none());
    assert!(SpectralOptics::from_mie(1e-6, 1.33, 0.0, 0.0).is_none());
    assert!(SpectralOptics::from_mie(f64::NAN, 1.33, 0.0, 1000.0).is_none());
}

/// End to end: the shaft through water-droplet smoke should be near neutral; the shaft through soot smoke should be darker and redder.
#[test]
fn water_and_soot_beams_differ_as_expected() {
    let water = SpectralOptics::from_mie(1e-6, 1.33, 0.0, 1000.0).unwrap();
    let soot = SpectralOptics::from_mie(60e-9, 1.75, 0.5, 1800.0).unwrap();
    let white = SpectralLuminance {
        r: 1.0,
        g: 1.0,
        b: 1.0,
    };

    let lw = inscatter_spectral_through_particles(
        &[[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [0.2, 0.0, 0.0]],
        water,
        [-0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        2.0,
        0.8,
        1.0,
        white,
        64,
    )
    .unwrap();
    let ls = inscatter_spectral_through_particles(
        &[[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [0.2, 0.0, 0.0]],
        soot,
        [-0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        2.0,
        0.8,
        1.0,
        white,
        64,
    )
    .unwrap();

    assert!(lw.luminance() > 0.0 && ls.luminance() > 0.0);
    // Soot scatters far less (lots of absorption).
    assert!(
        ls.luminance() < lw.luminance(),
        "soot beam {} should be dimmer than water {}",
        ls.luminance(),
        lw.luminance()
    );
}
// ── CIE weighted integration───────────────────────────────────────────────

/// The colour-matching functions must match the CIE 1931 table at its known peaks.
///
/// Three reference values (from the CIE 1931 2° standard observer table):
///
/// | λ (nm) | Table value | Note |
/// | ---: | ---: | --- |
/// | 600 | `x̄ = 1.0622` | near the `x̄` peak |
/// | 555 | `ȳ = 1.0000` | the `ȳ` peak (also the peak of the luminosity function `V(λ)`) |
/// | 445 | `z̄ = 1.7826` | the `z̄` peak |
///
/// The analytic fit is off by about 1% of the peak, so a 3% tolerance is used.
#[test]
fn cie_color_matching_matches_known_peaks() {
    let (x, _, _) = cie_color_matching(600.0).unwrap();
    assert!((x - 1.0622).abs() < 0.03, "x̄(600) = {x}");

    let (_, y, _) = cie_color_matching(555.0).unwrap();
    assert!((y - 1.0).abs() < 0.02, "ȳ(555) = {y}");

    let (_, _, z) = cie_color_matching(445.0).unwrap();
    assert!((z - 1.7826).abs() < 0.05, "z̄(445) = {z}");
}

/// Outside the visible band it should decay quickly to near zero.
#[test]
fn cie_color_matching_decays_outside_the_visible_range() {
    for nm in [320.0, 820.0] {
        let (x, y, z) = cie_color_matching(nm).unwrap();
        assert!(
            x.abs() < 0.01 && y < 0.01 && z < 0.01,
            "at {nm} nm: ({x}, {y}, {z}) should be near zero"
        );
    }
    assert!(cie_color_matching(f64::NAN).is_none());
}

/// The D65 white point's XYZ must map to `(1,1,1)` linear sRGB.
#[test]
fn xyz_to_linear_srgb_maps_d65_white_to_unity() {
    let (r, g, b) = xyz_to_linear_srgb(0.95047, 1.0, 1.08883).unwrap();
    assert!((r - 1.0).abs() < 0.01, "r = {r}");
    assert!((g - 1.0).abs() < 0.01, "g = {g}");
    assert!((b - 1.0).abs() < 0.01, "b = {b}");
    // The clamp is **per channel**: a negative X only clamps r to 0, while g/b still follow the matrix.
    // (`g = −0.9689·X`, so a negative X makes g positive, hence not all zero.)
    let (r2, g2, b2) = xyz_to_linear_srgb(-1.0, 0.0, 0.0).unwrap();
    assert_eq!(r2, 0.0, "negative X must clamp r");
    assert!((g2 - 0.9689).abs() < 1e-9, "g = {g2}");
    assert_eq!(b2, 0.0, "negative X must clamp b");
    // Every output must be non-negative.
    for (x, y, z) in [(-1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)] {
        let (r, g, b) = xyz_to_linear_srgb(x, y, z).unwrap();
        assert!(r >= 0.0 && g >= 0.0 && b >= 0.0);
    }
    assert!(xyz_to_linear_srgb(f64::NAN, 0.0, 0.0).is_none());
}

/// A flat spectrum (equal-energy white) must be normalized to luminance 1.
///
/// This pins the normalization convention of `spectral_samples_to_rgb`: callers need not care about absolute scale.
/// Equal-energy white's sRGB is slightly warm (because equal-energy white ≠ D65), so the three channels are not strictly equal.
#[test]
fn flat_spectrum_is_normalised_to_unit_luminance() {
    let samples: Vec<(f64, f64)> = (0..31)
        .map(|i| (380.0 + 400.0 * i as f64 / 30.0, 1.0))
        .collect();
    let rgb = spectral_samples_to_rgb(&samples).unwrap();
    assert!(
        (rgb.luminance() - 1.0).abs() < 0.05,
        "luminance = {}",
        rgb.luminance()
    );
    assert!(rgb.r > 0.0 && rgb.g > 0.0 && rgb.b > 0.0);
    // The three channels are close but not equal (equal-energy white is warm).
    let mx = rgb.r.max(rgb.g).max(rgb.b);
    let mn = rgb.r.min(rgb.g).min(rgb.b);
    assert!(mx / mn < 1.5, "channels too far apart: {:?}", rgb);
}

/// A narrow blue band's RGB must be blue-dominant; a narrow red band red-dominant.
#[test]
fn narrow_bands_produce_the_expected_dominant_channel() {
    let band = |lo: f64, hi: f64| -> Vec<(f64, f64)> {
        (0..5)
            .map(|i| (lo + (hi - lo) * i as f64 / 4.0, 1.0))
            .collect()
    };

    let blue = spectral_samples_to_rgb(&band(440.0, 480.0)).unwrap();
    assert!(blue.b > blue.r && blue.b > blue.g, "blue band: {:?}", blue);

    let red = spectral_samples_to_rgb(&band(620.0, 660.0)).unwrap();
    assert!(red.r > red.g && red.r > red.b, "red band: {:?}", red);

    let green = spectral_samples_to_rgb(&band(520.0, 560.0)).unwrap();
    assert!(
        green.g > green.r && green.g > green.b,
        "green band: {:?}",
        green
    );
}

#[test]
fn spectral_samples_to_rgb_rejects_invalid() {
    // Too few samples.
    assert!(spectral_samples_to_rgb(&[]).is_none());
    assert!(spectral_samples_to_rgb(&[(550.0, 1.0)]).is_none());
    // Descending wavelengths.
    assert!(spectral_samples_to_rgb(&[(600.0, 1.0), (500.0, 1.0)]).is_none());
    // Duplicate wavelengths.
    assert!(spectral_samples_to_rgb(&[(550.0, 1.0), (550.0, 1.0)]).is_none());
    // Negative radiance.
    assert!(spectral_samples_to_rgb(&[(400.0, -1.0), (500.0, 1.0)]).is_none());
    // Non-finite.
    assert!(spectral_samples_to_rgb(&[(400.0, f64::NAN), (500.0, 1.0)]).is_none());
}

/// The spectral samples must cover 380-780 nm in ascending order.
#[test]
fn mie_spectral_samples_covers_the_visible_range() {
    let s = mie_spectral_samples(1e-6, 1.33, 0.0, 15).unwrap();
    assert_eq!(s.len(), 15);
    assert!((s[0].0 - 380.0).abs() < 1e-6, "first = {}", s[0].0);
    assert!((s[14].0 - 780.0).abs() < 1e-6, "last = {}", s[14].0);
    for w in s.windows(2) {
        assert!(w[1].0 > w[0].0, "wavelengths must ascend");
    }
    // For every channel ext >= sca, and both are non-negative.
    for (nm, sca, ext) in &s {
        assert!(*sca >= 0.0 && *ext >= *sca, "bad channel at {nm} nm");
    }
}

#[test]
fn mie_spectral_samples_rejects_invalid() {
    assert!(mie_spectral_samples(0.0, 1.33, 0.0, 15).is_none());
    assert!(mie_spectral_samples(1e-6, 0.0, 0.0, 15).is_none());
    assert!(mie_spectral_samples(1e-6, 1.33, -0.1, 15).is_none());
    assert!(
        mie_spectral_samples(1e-6, 1.33, 0.0, 1).is_none(),
        "need >= 2 samples"
    );
    assert!(
        mie_spectral_samples(1e-6, 1.33, 0.0, 1000).is_none(),
        "too many"
    );
}

/// End to end: uniform smoke of small particles must give a **blue** shaft after the CIE integration.
///
/// When optically thin `L ∝ σ_sca ∝ λ⁻⁴`, so the blue end is markedly stronger.
#[test]
fn optically_thin_fine_smoke_is_blue() {
    let rgb = inscatter_rgb_uniform(10e-9, 1.33, 0.0, 1e18, 1.0, 1.0, 10.0, 64, 15).unwrap();
    assert!(rgb.luminance() > 0.0, "the beam must scatter something");
    assert!(
        rgb.b > rgb.r,
        "fine particles must give a blue beam: {:?}",
        rgb
    );
}

/// End to end: the shaft through large particles (geometric-optics regime) must be **near neutral**.
#[test]
fn large_particles_give_a_neutral_beam() {
    let rgb = inscatter_rgb_uniform(5e-6, 1.33, 0.0, 1e13, 1.0, 1.0, 10.0, 64, 15).unwrap();
    assert!(rgb.luminance() > 0.0);
    let mx = rgb.r.max(rgb.g).max(rgb.b);
    let mn = rgb.r.min(rgb.g).min(rgb.b);
    assert!(
        mx / mn < 1.6,
        "large particles should be near-neutral: {:?}",
        rgb
    );
}

#[test]
fn inscatter_rgb_uniform_rejects_invalid() {
    assert!(inscatter_rgb_uniform(0.0, 1.33, 0.0, 1e18, 1.0, 1.0, 10.0, 64, 15).is_none());
    assert!(inscatter_rgb_uniform(1e-6, 1.33, 0.0, -1.0, 1.0, 1.0, 10.0, 64, 15).is_none());
    assert!(inscatter_rgb_uniform(1e-6, 1.33, 0.0, 1e18, 1.0, 1.0, 0.0, 64, 15).is_none());
    assert!(inscatter_rgb_uniform(1e-6, 1.33, 0.0, 1e18, 1.0, 1.0, 10.0, 0, 15).is_none());
}
// ── Particle cloud + CIE──────────────────────────────────────────────

/// Lay out a column of particles along the X axis (spacing `0.02`) and return the position array.
fn cloud(count: usize, spacing: f64) -> Vec<[f64; 3]> {
    (0..count).map(|i| [i as f64 * spacing, 0.0, 0.0]).collect()
}

/// A cloud of fine particles (Rayleigh regime) must give a **blue** result after the CIE integration.
#[test]
fn particle_cie_rgb_fine_particles_are_blue() {
    let positions = cloud(200, 0.02);
    let rgb = inscatter_rgb_from_particles(
        &positions,
        10e-9, // 10 nm water droplet → x ≈ 0.06
        1.33,
        0.0,
        1e-21, // single-particle mass
        [-0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        6.0,
        0.5,
        1.0,
        1.0,
        64,
        15,
    )
    .unwrap();
    assert!(
        rgb.luminance() > 0.0,
        "the shaft must have brightness: {rgb:?}"
    );
    assert!(rgb.b > rgb.r, "fine particles must skew blue: {rgb:?}");
}

/// A cloud of large particles (geometric-optics regime) must be **near neutral**.
#[test]
fn particle_cie_rgb_large_particles_are_neutral() {
    let positions = cloud(200, 0.02);
    let rgb = inscatter_rgb_from_particles(
        &positions,
        5e-6, // 5 µm → x ≈ 28
        1.33,
        0.0,
        1e-10,
        [-0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        6.0,
        0.5,
        1.0,
        1.0,
        64,
        15,
    )
    .unwrap();
    assert!(rgb.luminance() > 0.0);
    let mx = rgb.r.max(rgb.g).max(rgb.b);
    let mn = rgb.r.min(rgb.g).min(rgb.b);
    assert!(
        mx / mn.max(1e-30) < 1.8,
        "large particles should be near neutral: {rgb:?}"
    );
}

/// Empty particle cloud → no scattering → fully black.
#[test]
fn particle_cie_rgb_is_black_without_particles() {
    let rgb = inscatter_rgb_from_particles(
        &[],
        1e-6,
        1.33,
        0.0,
        1e-15,
        [-0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        6.0,
        0.5,
        1.0,
        1.0,
        64,
        15,
    )
    .unwrap();
    assert_eq!(rgb, SpectralLuminance::ZERO);
}

/// The shaft through absorbing particles (soot) must be **darker** than through transparent ones.
#[test]
fn particle_cie_rgb_soot_is_dimmer_than_water() {
    let positions = cloud(200, 0.02);
    let args = (
        1e-6,
        1e-15,
        [-0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        6.0,
        0.5,
        1.0,
        1.0,
        64,
        15,
    );
    let water = inscatter_rgb_from_particles(
        &positions, args.0, 1.5, 0.0, args.1, args.2, args.3, args.4, args.5, args.6, args.7,
        args.8, args.9,
    )
    .unwrap();
    let soot = inscatter_rgb_from_particles(
        &positions, args.0, 1.5, 0.5, args.1, args.2, args.3, args.4, args.5, args.6, args.7,
        args.8, args.9,
    )
    .unwrap();
    assert!(
        soot.luminance() < water.luminance(),
        "soot must be darker than transparent particles: {} vs {}",
        soot.luminance(),
        water.luminance()
    );
}

#[test]
fn particle_cie_rgb_rejects_invalid() {
    let positions = cloud(50, 0.02);
    let base = (
        1e-6,
        1.33,
        0.0,
        1e-15,
        [-0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        6.0,
        0.5,
        1.0,
        1.0,
    );
    // Non-positive mass.
    let bad = (
        base.0, base.1, base.2, 0.0, base.4, base.5, base.6, base.7, base.8, base.9,
    );
    assert!(
        inscatter_rgb_from_particles(
            &positions, bad.0, bad.1, bad.2, bad.3, bad.4, bad.5, bad.6, bad.7, bad.8, bad.9, 64,
            15
        )
        .is_none()
    );
    // Non-normalized direction.
    let bad_dir = (
        base.0,
        base.1,
        base.2,
        base.3,
        base.4,
        [2.0, 0.0, 0.0],
        base.6,
        base.7,
        base.8,
        base.9,
    );
    assert!(
        inscatter_rgb_from_particles(
            &positions, bad_dir.0, bad_dir.1, bad_dir.2, bad_dir.3, bad_dir.4, bad_dir.5,
            bad_dir.6, bad_dir.7, bad_dir.8, bad_dir.9, 64, 15
        )
        .is_none()
    );
    // Non-positive diameter.
    assert!(
        inscatter_rgb_from_particles(
            &positions, 0.0, base.1, base.2, base.3, base.4, base.5, base.6, base.7, base.8,
            base.9, 64, 15
        )
        .is_none()
    );
    // Too few sample points.
    assert!(
        inscatter_rgb_from_particles(
            &positions, base.0, base.1, base.2, base.3, base.4, base.5, base.6, base.7, base.8,
            base.9, 64, 1
        )
        .is_none()
    );
}
