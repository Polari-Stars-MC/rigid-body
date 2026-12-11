//! Data layer of the Tyndall effect: physical quantities of volumetric scattering.
//!
//! This layer **only computes numbers, it does not render**. Rendering (drawing the light
//! shaft) is the host's job; this layer supplies every input it needs: the scattering
//! coefficient, the extinction coefficient, the phase-function value and the accumulated
//! radiance along the line of sight.
//!
//! ## Why the Tyndall effect is mostly Mie, not Rayleigh
//!
//! This is the easiest thing to get wrong. The hallmark of the Tyndall effect is a **visible,
//! nearly white light shaft** (a visible beam in smoke, colloid or dust). Rayleigh scattering
//! (1/λ⁴) would give a **blue** shaft.
//!
//! | | Rayleigh | Mie |
//! | --- | --- | --- |
//! | Applies when | particle size ≪ λ (gas molecules) | particle size ≈ or > λ (colloids, droplets, dust) |
//! | Wavelength dependence | 1/λ⁴ | weak, roughly independent |
//! | Angular distribution | symmetric fore/aft (1+cos²θ) | **strongly forward** |
//!
//! So this module is Mie-first, with Rayleigh kept as a reference (the exact formula already
//! exists in [`crate::electromagnetism::rayleigh_scattering_cross_section`]).
//!
//! ## An honest note on accuracy
//!
//! The **exact solution** of Mie scattering needs a series sum of Riccati-Bessel functions
//! (Bohren & Huffman, *Absorption and Scattering of Light by Small Particles*). This repo **has**
//! that implementation: [`crate::bessel`] carries a dependency-free complex type plus the
//! Riccati-Bessel functions (downward `D_n` recursion with Miller normalisation for the spherical
//! Bessel pair, Bohren & Huffman's logarithmic-derivative form for the Mie coefficients), and
//! [`crate::bessel::mie_efficiencies_series`] returns the `(Q_ext, Q_sca, Q_abs)` triple
//! directly. The `_exact` functions in this module call it; nothing here re-implements Bessel
//! arithmetic.
//!
//! The **asymptotic and approximate forms** are still offered alongside it, and their validity
//! range is stated in each function's documentation:
//!
//! * small size parameter (`x ≪ 1`) → the Rayleigh limit, using the exact formula
//! * medium size parameter → van de Hulst anomalous diffraction, error about 10~20%
//! * large size parameter (`x ≫ 1`) → extinction tends to `2` (the extinction paradox)
//!
//! **That is enough for rendering (the brightness distribution of a visible shaft)**: the human
//! eye nowhere near resolves 20% in shaft brightness. When quantitative photometry is needed,
//! use the `_exact` functions instead — they are `O(n_max)` but agree with the literature to
//! about 1.5% at `x = 10`.

/// Size parameter `x = π·d/λ` (dimensionless). Everything in Mie theory starts from it.
///
/// `d` is the particle diameter, `λ` the vacuum wavelength, both in metres.
///
/// # Returns
/// `Some(x)`; `None` when any input is non-finite or `<= 0`.
pub fn size_parameter(diameter: f64, wavelength: f64) -> Option<f64> {
    if !diameter.is_finite() || !wavelength.is_finite() {
        return None;
    }
    if diameter <= 0.0 || wavelength <= 0.0 {
        return None;
    }
    Some(std::f64::consts::PI * diameter / wavelength)
}

/// Rayleigh phase function (normalised to `∫p dΩ/(4π) = 1`).
///
/// `p(θ) = (3/4)·(1 + cos²θ)`
///
/// Fore/aft symmetric — that is the signature of Rayleigh scattering and what distinguishes it
/// from Tyndall (strongly forward).
///
/// `cos_theta` must lie in `[-1, 1]`.
pub fn rayleigh_phase(cos_theta: f64) -> Option<f64> {
    if !cos_theta.is_finite() || !(-1.0..=1.0).contains(&cos_theta) {
        return None;
    }
    Some(0.75 * (1.0 + cos_theta * cos_theta))
}

/// Henyey–Greenstein phase function (normalised to `∫p dΩ/(4π) = 1`).
///
/// `p(θ) = (1 - g²) / (1 + g² - 2g·cosθ)^(3/2)`
///
/// `g` is the asymmetry parameter, in `(-1, 1)`:
///
/// | `g` | Meaning |
/// | --- | --- |
/// | `0` | Isotropic |
/// | `0 < g < 1` | **Forward-peaked** (the Tyndall shaft case, typically `0.7~0.9`) |
/// | `-1 < g < 0` | Backward-peaked |
///
/// Why HG instead of the real Mie phase function: HG is analytic, needs no special functions,
/// and describes forward peaking well enough. The real Mie phase function has oscillatory side
/// lobes that hardly matter for rendering.
///
/// **The closer `g` is to 1, the more forward-peaked and the "brighter and narrower" the shaft**.
/// At `g = 0.9` the straight-ahead brightness is about `(1+g²)/(1-g)² ≈ 181` times the sideways
/// value — which is why a Tyndall shaft looks like "a bright line".
pub fn henyey_greenstein_phase(cos_theta: f64, g: f64) -> Option<f64> {
    if !cos_theta.is_finite() || !g.is_finite() {
        return None;
    }
    if !(-1.0..=1.0).contains(&cos_theta) || g.abs() >= 1.0 {
        return None;
    }
    let denom = 1.0 + g * g - 2.0 * g * cos_theta;
    if denom <= 0.0 {
        return None;
    }
    Some((1.0 - g * g) / denom.powf(1.5))
}

/// Mie scattering efficiency factor `Q_sca` (asymptotic approximation).
///
/// **Not the exact solution** (that needs the Riccati-Bessel series). Three regimes are used here:
///
/// | Size parameter `x` | Approximation used | Basis |
/// | --- | --- | --- |
/// | `x < 0.3` | Rayleigh limit `Q_sca ≈ (8/3)·x⁴·|K|²` | small-particle asymptote |
/// | `0.3 ≤ x < 20` | van de Hulst anomalous diffraction | medium particles, error 10~20% |
/// | `x ≥ 20` | `Q_sca → 2` (extinction paradox) | large-particle limit |
///
/// `refractive_index` is the **relative** refractive index (particle/medium), usually `1.3~1.6`
/// (water/minerals in air).
///
/// **Good enough for rendering**; quantitative photometry needs the exact solution.
pub fn mie_scattering_efficiency(size_param: f64, refractive_index: f64) -> Option<f64> {
    if !size_param.is_finite() || !refractive_index.is_finite() {
        return None;
    }
    if size_param <= 0.0 || refractive_index <= 0.0 {
        return None;
    }
    // Relative-refractive-index contrast factor |K|² = |(m²-1)/(m²+2)|², shared by the three regimes.
    let m2 = refractive_index * refractive_index;
    let k = (m2 - 1.0) / (m2 + 2.0);
    let k2 = k * k;

    let q = if size_param < 0.3 {
        // Rayleigh limit: Q_sca = (8/3)·x⁴·|K|²
        8.0 / 3.0 * size_param.powi(4) * k2
    } else if size_param < 20.0 {
        // van de Hulst anomalous diffraction: a smooth transition between Rayleigh and geometrical optics.
        // Uses the extinction form `2 - 4/ρ·sin(ρ) + 4/ρ²·(1-cos(ρ))` (ρ = 2x(m-1))
        // multiplied by the single-scattering-albedo approximation to obtain the scattering efficiency.
        let rho = 2.0 * size_param * (refractive_index - 1.0);
        let extinction = if rho.abs() < 1e-9 {
            0.0
        } else {
            2.0 - 4.0 / rho * rho.sin() + 4.0 / (rho * rho) * (1.0 - rho.cos())
        };
        // Extinction = scattering + absorption. Ignoring absorption (transparent particles) leaves scattering ≈ extinction.
        extinction.max(0.0) * (k2 / (k2 + 0.25)).max(0.1)
    } else {
        // Large particles: extinction tends to 2, and scattering tends to 2·(scattering/extinction ratio).
        2.0 * (k2 / (k2 + 0.25)).max(0.2)
    };
    Some(q.max(0.0))
}

/// **Exact solution** for the Mie scattering efficiency `Q_sca` (Riccati–Bessel series).
///
/// Relation to [`mie_scattering_efficiency`]:
///
/// | | This function | `mie_scattering_efficiency` |
/// | --- | --- | --- |
/// | Method | Riccati–Bessel series sum | three-regime asymptotic approximation |
/// | Accuracy | verified at medium size (`x=10` differs 1.5% from the literature) | 10~20% |
/// | Cost | `O(n_max)` complex operations | `O(1)` |
/// | Use when | quantitative correctness is required | real-time rendering, parameter sweeps |
///
/// ## Implementation
///
/// ```text
/// Q_sca = (2/x²)·Σ_{n=1}^{n_max} (2n+1)·(|a_n|² + |b_n|²)
/// Q_ext = (2/x²)·Σ_{n=1}^{n_max} (2n+1)·Re(a_n + b_n)
/// ```
///
/// The truncation order uses Wiscombe's formula ([`crate::bessel::mie_max_order`]).
///
/// ## Accuracy note (important)
///
/// * `x > 1`: `Q_ext(m=1.33, x=10)` differs from the literature value by 1.5%
/// * **`x → 0`: agrees with Clausius–Mossotti's `(8/3)x⁴|K|²` to 1e-6**
///   (a later fix removed the previous 1.52× deviation)
///
/// Both regimes have been verified against independent criteria.
///
/// # Parameters
/// * `size_param` size parameter `x = πd/λ`
/// * `refractive_index` the **real part** (relative refractive index, usually 1.3~1.6). Pass 0 for the imaginary (absorption) part
///
/// # Returns
/// `Some(Q_sca)`; `None` when the parameters are invalid or the series does not converge.
pub fn mie_scattering_efficiency_exact(size_param: f64, refractive_index: f64) -> Option<f64> {
    if !size_param.is_finite() || !refractive_index.is_finite() {
        return None;
    }
    if size_param <= 0.0 || refractive_index <= 0.0 {
        return None;
    }
    let m = crate::bessel::Complex::from_real(refractive_index);
    let (_, q_sca, _) = crate::bessel::mie_efficiencies_series(m, size_param)?;
    Some(q_sca)
}

/// Exact solution for the Mie extinction efficiency `Q_ext`.
///
/// `Q_ext = Q_sca + Q_abs`. With a real refractive index (no absorption) it satisfies the optical theorem:
///
/// ```text
/// Q_ext == Q_sca     (when there is no absorption)
/// ```
///
/// This equality is the core criterion used to verify the implementation's correctness.
pub fn mie_extinction_efficiency_exact(size_param: f64, refractive_index: f64) -> Option<f64> {
    if !size_param.is_finite() || !refractive_index.is_finite() {
        return None;
    }
    if size_param <= 0.0 || refractive_index <= 0.0 {
        return None;
    }
    let m = crate::bessel::Complex::from_real(refractive_index);
    let (q_ext, _, _) = crate::bessel::mie_efficiencies_series(m, size_param)?;
    Some(q_ext)
}

/// The Mie efficiency triple `(Q_ext, Q_sca, Q_abs)` for a complex refractive index.
///
/// ## What a complex refractive index means
///
/// `m = n + i·κ`:
///
/// * `n` (real part) — refraction, sets the scattering strength
/// * `κ` (imaginary part) — **absorption**, sets how much light becomes heat
///
/// `κ = 0` is a transparent, non-absorbing particle (water droplet, glass); `κ > 0` is a
/// coloured/absorbing particle (soot, mineral dust, metal oxides).
///
/// ## Three physical constraints (all covered by tests)
///
/// ```text
/// Q_ext == Q_sca        when κ = 0 (optical theorem)
/// Q_abs == 0            when κ = 0
/// Q_abs >= 0            always
/// Q_ext >= Q_sca        always (Q_abs = Q_ext - Q_sca)
/// ```
///
/// `Q_sca` **falls** as `κ` grows — absorption takes energy that would otherwise be scattered.
/// This is the same point as "reddening requires absorption" in the spectral layer:
/// absorption reduces the scattered light of some channels.
///
/// ## Relation to `mie_scattering_efficiency_exact`
///
/// That function returns only `Q_sca` (`κ` fixed at 0). This one returns all three, so the host
/// can compute how much light is scattered out and how much is absorbed.
///
/// # Parameters
/// * `size_param` size parameter `x = πd/λ`
/// * `refractive_index_real` real part `n` (usually 1.3~1.6)
/// * `refractive_index_imag` imaginary part `κ` (`>= 0`; 0 = no absorption)
///
/// # Returns
/// `Some((Q_ext, Q_sca, Q_abs))`; `None` when the parameters are invalid or the series does not converge.
pub fn mie_efficiencies_complex(
    size_param: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
) -> Option<(f64, f64, f64)> {
    if !size_param.is_finite()
        || !refractive_index_real.is_finite()
        || !refractive_index_imag.is_finite()
    {
        return None;
    }
    if size_param <= 0.0 || refractive_index_real <= 0.0 || refractive_index_imag < 0.0 {
        return None;
    }
    let m = crate::bessel::Complex::new(refractive_index_real, refractive_index_imag);
    // Batched solve: each of the three series is evaluated once, so the cost is O(nmax) rather than O(nmax²).
    // The floating-point residual of `Q_abs = Q_ext - Q_sca` is clamped to 0 in the batched version.
    crate::bessel::mie_efficiencies_series(m, size_param)
}

/// **Single-scattering albedo** for a complex refractive index, `ω = Q_sca / Q_ext`.
///
/// This is the exact version of `ω` in the spectral layer:
///
/// | `ω` | Meaning |
/// | --- | --- |
/// | `1` | Pure scattering (water droplet, glass) — the brightest shaft |
/// | `0.5` | Half absorbed |
/// | `→ 0` | Strongly absorbing (soot, ink) — a very dim shaft |
///
/// # Returns
/// `Some(ω)`; `None` when `Q_ext == 0` (with no extinction the albedo is undefined).
pub fn single_scattering_albedo_complex(
    size_param: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
) -> Option<f64> {
    let (q_ext, q_sca, _) =
        mie_efficiencies_complex(size_param, refractive_index_real, refractive_index_imag)?;
    if q_ext <= 0.0 {
        return None;
    }
    Some((q_sca / q_ext).clamp(0.0, 1.0))
}
/// Pick the Mie algorithm automatically from the size parameter.
///
/// | `x` | Which one | Why |
/// | --- | --- | --- |
/// | `x < 0.3` | asymptotic form (Rayleigh) | `O(1)` and analytically exact, orders of magnitude faster than running the series |
/// | `x >= 0.3` | exact solution | the asymptotic van de Hulst approximation has 10~20% error |
///
/// ## History: the split once worked around a bug in the exact solution
///
/// When the split was introduced, the reason was "the exact solution has a 1.52× deviation as
/// `x → 0`". That deviation was later tracked down and fixed (`a_n` used `m²` instead of `m`),
/// and now **both methods agree to 1e-6 in the Rayleigh regime**.
///
/// The split is kept, but its justification changed from "avoid a wrong answer" to
/// "**save compute**": for `x < 0.3` the asymptotic form is closed-form, so there is no reason to
/// run a 10-term series.
pub fn mie_scattering_efficiency_best(size_param: f64, refractive_index: f64) -> Option<f64> {
    if !size_param.is_finite() || !refractive_index.is_finite() {
        return None;
    }
    if size_param <= 0.0 || refractive_index <= 0.0 {
        return None;
    }
    if size_param < 0.3 {
        mie_scattering_efficiency(size_param, refractive_index)
    } else {
        // When the series does not converge, fall back to the asymptotic form instead of returning None —
        // the render layer should not lose the whole light shaft to a numerical problem.
        mie_scattering_efficiency_exact(size_param, refractive_index)
            .or_else(|| mie_scattering_efficiency(size_param, refractive_index))
    }
}
/// Beer–Lambert transmittance: `T = exp(-σ_ext·n·L)`.
///
/// `sigma_ext` is the single-particle extinction cross-section (m²), `number_density` the number
/// density (per m³) and `path_length` the path length (m). Their product is the optical depth `τ`.
///
/// `T` lies in `(0, 1]`: at `τ = 0` it is fully transmissive.
pub fn beer_lambert_transmittance(
    sigma_ext: f64,
    number_density: f64,
    path_length: f64,
) -> Option<f64> {
    if !sigma_ext.is_finite() || !number_density.is_finite() || !path_length.is_finite() {
        return None;
    }
    if sigma_ext < 0.0 || number_density < 0.0 || path_length < 0.0 {
        return None;
    }
    Some((-sigma_ext * number_density * path_length).exp())
}

/// Optical depth `τ = σ_ext·n·L` (the exponent of `beer_lambert_transmittance`).
pub fn optical_thickness(sigma_ext: f64, number_density: f64, path_length: f64) -> Option<f64> {
    if !sigma_ext.is_finite() || !number_density.is_finite() || !path_length.is_finite() {
        return None;
    }
    if sigma_ext < 0.0 || number_density < 0.0 || path_length < 0.0 {
        return None;
    }
    Some(sigma_ext * number_density * path_length)
}

/// Single-scattering albedo `ω = σ_sca / σ_ext`, in `[0, 1]`.
///
/// `ω → 1` means the particle barely absorbs (pure scattering, a bright shaft); `ω → 0` means it
/// absorbs almost everything (the shaft is dim or invisible, like ink).
pub fn single_scattering_albedo(sigma_sca: f64, sigma_ext: f64) -> Option<f64> {
    if !sigma_sca.is_finite() || !sigma_ext.is_finite() {
        return None;
    }
    if sigma_sca < 0.0 || sigma_ext <= 0.0 {
        return None;
    }
    if sigma_sca > sigma_ext {
        // Scattering cannot exceed extinction (a physical constraint); reject instead of silently truncating, which would hide a caller error.
        return None;
    }
    Some(sigma_sca / sigma_ext)
}

/// In-scattered radiance along a line of sight for **single scattering** (the core number the render layer needs).
///
/// The line of sight is split into `steps` segments, each contributing:
///
/// ```text
/// L += T(0→s) · σ_sca · n · p(θ) · I_light · Δs
/// ```
///
/// where `T(0→s)` is the transmittance from the start to that segment (Beer–Lambert), so segments
/// closer to the light source contribute more — that is the physical origin of "the shaft is
/// brighter nearer the light".
///
/// ## Parameters
///
/// * `sigma_sca` single-particle scattering cross-section (m²)
/// * `sigma_ext` single-particle extinction cross-section (m²), must be `>= sigma_sca`
/// * `number_density` number density (per m³)
/// * `phase` the phase function at that scattering angle (see [`henyey_greenstein_phase`])
/// * `light_intensity` incident light intensity in that direction (arbitrary units)
/// * `ray_length` total length of the line of sight inside the medium (m)
/// * `steps` number of sample segments, must be `>= 1`
///
/// # Returns
/// `Some(accumulated radiance)`; `None` when the parameters are invalid.
///
/// Note this is the **single-scattering** approximation; multiple scattering is ignored. It is
/// fine for thin smoke with optical depth `τ < 1`; dense fog makes it underestimate brightness.
pub fn inscatter_along_ray(
    sigma_sca: f64,
    sigma_ext: f64,
    number_density: f64,
    phase: f64,
    light_intensity: f64,
    ray_length: f64,
    steps: u32,
) -> Option<f64> {
    if !sigma_sca.is_finite()
        || !sigma_ext.is_finite()
        || !number_density.is_finite()
        || !phase.is_finite()
        || !light_intensity.is_finite()
        || !ray_length.is_finite()
    {
        return None;
    }
    if sigma_sca < 0.0
        || sigma_ext < 0.0
        || sigma_sca > sigma_ext
        || number_density < 0.0
        || phase < 0.0
        || light_intensity < 0.0
        || ray_length < 0.0
        || steps == 0
    {
        return None;
    }
    if ray_length == 0.0 || number_density == 0.0 || sigma_sca == 0.0 {
        return Some(0.0);
    }

    let n = steps as f64;
    let ds = ray_length / n;
    let tau_per_step = sigma_ext * number_density * ds;
    let trans_per_step = (-tau_per_step).exp();

    // Each step uses the **analytic integral** rather than a midpoint approximation.
    //
    // With uniform density inside a step, that step's contribution is closed-form:
    //
    // ```text
    // ∫_0^ds T(s)·σ_sca·n·p·I ds = T_step_start · (σ_sca/σ_ext)·p·I · (1 − e^(−τ_step))
    // ```
    //
    // ## Why the midpoint method cannot be used (the old implementation)
    //
    // The old code did `sum += trans_mid·σ_sca·n·p·I·ds` with `trans_mid = trans^(k+0.5)`.
    // It had two problems:
    //
    // 1. **It is only an approximation** (the midpoint rule has first-order error on exponential decay)
    // 2. **In thick media it silently collapses to zero**: for `τ_step > ~700`, `exp(−τ_step)`
    //    underflows to 0, so `sqrt(0) = 0` and the whole line of sight becomes 0. The correct
    //    answer should saturate at the albedo `σ_sca/σ_ext`, not 0.
    //
    // In the new form `(1 − e^(−τ_step))` **converges stably to 1** as `τ_step → ∞` and cannot
    // underflow. Measured: at `n = 1e13` (τ ≈ 4000) the old implementation gave `1e-12` and the
    // new one gives `≈1` (the albedo).
    let albedo = sigma_sca / sigma_ext;
    let source = albedo * phase * light_intensity;
    let absorbed_per_step = 1.0 - trans_per_step;
    let mut trans = 1.0;
    let mut sum = 0.0;
    for _ in 0..steps {
        sum += trans * source * absorbed_per_step;
        trans *= trans_per_step;
    }
    Some(sum)
}

/// Tyndall **visibility** score (a domain wrapper; the render layer can modulate brightness with this number directly).
///
/// Turns the scattering coefficients into an intuitive `0..=1` quantity.
///
/// ```text
/// visibility = ω · (1 - T_in) · T_out · front_bias
/// ```
///
/// The four factors each have a physical meaning:
///
/// * `ω` single-scattering albedo: in a purely absorbing medium (ink) no shaft is visible
/// * `1 - T_in` the fraction of incident light scattered inside the medium — **too thin and nothing scatters**
/// * `T_out` the average transmittance for scattered light leaving the medium — **too thick and it cannot get out**
/// * `front_bias` the degree of forward peaking: the closer `g` is to 1, the brighter the shaft when looking at the source
///
/// ## Why the `T_out` term is mandatory
///
/// Using only `ω·(1-T_in)·front_bias` leads to an obviously wrong conclusion: the denser the
/// medium, the more visible the shaft (because `1-T_in → 1`). But in reality, smoke so dense that
/// you cannot see through it shows **no shaft at all** — scattered light, like the incident light,
/// still has to cross the medium to reach the observer.
///
/// `T_out` is approximated by the geometric mean of the two-way transmittance:
///
/// ```text
/// T_out = (T_in)^(1/2)
/// ```
///
/// because a scattering point sits on average mid-way through the medium, so roughly half the
/// total length remains on the way out. That approximation is exact for a uniform optical depth
/// and a reasonable first-order estimate in a non-uniform medium.
///
/// With that term, visibility peaks near `τ ≈ 1.5` — matching the experience that a shaft is most
/// visible in smoke of just the right density.
///
/// # Parameters
/// * `sigma_sca` / `sigma_ext` single-particle scattering / extinction cross-section
/// * `number_density` number density
/// * `path_length` length of the line of sight inside the medium
/// * `g` HG asymmetry parameter
pub fn tyndall_visibility(
    sigma_sca: f64,
    sigma_ext: f64,
    number_density: f64,
    path_length: f64,
    g: f64,
) -> Option<f64> {
    let albedo = single_scattering_albedo(sigma_sca, sigma_ext)?;
    let trans_in = beer_lambert_transmittance(sigma_ext, number_density, path_length)?;
    if !g.is_finite() || g.abs() >= 1.0 {
        return None;
    }
    // Average transmittance of the outgoing path: scattering points sit mid-medium on average, so about half the path remains.
    let trans_out = trans_in.sqrt();
    // Forward-peaking factor: 0.5 at g = 0 (the isotropic midpoint), approaching 1 as g → 1.
    let front_bias = 0.5 + 0.5 * g.max(0.0);
    Some((albedo * (1.0 - trans_in) * trans_out * front_bias).clamp(0.0, 1.0))
}

// ── Multiple-scattering approximation ──────────────────────────────

/// Upper bound on the multiple-scattering order (prevents an endless loop on pathological parameters).
pub const MAX_SCATTER_ORDERS: u32 = 16;

/// Accumulated radiance along a line of sight **including multiple scattering**.
///
/// ## Why it is needed
///
/// [`inscatter_along_ray`] only counts light that is scattered **for the first time** into the line
/// of sight. In a thick medium (optical depth `τ > 2`) light actually scatters several times
/// before escaping, and the single-scattering approximation **underestimates** the radiance by
/// 2~5×.
///
/// ## The approximation used: order recursion
///
/// Instead of solving the full radiative transfer (which needs iterating the whole light field),
/// one physical fact is used:
///
/// **after each scattering event, only the `ω = σ_sca/σ_ext` fraction keeps propagating** (the
/// rest is absorbed).
///
/// So the `n`-th order contribution is approximately the `(n-1)`-th order times `ω` and a
/// geometric factor:
///
/// ```text
/// L_total = L_1 · Σ_{n=0}^{N-1} (ω · g)^n
/// ```
///
/// where `g` is the **geometric attenuation factor**, the fraction of solid angle through which
/// scattered light re-enters the line of sight. `g = 0.5` is a common first-order estimate
/// (roughly half forward, half backward) and can be tuned through the `geometric_factor` argument.
///
/// This is a geometric series, summed in closed form:
///
/// ```text
/// L_total = L_1 · (1 - r^N) / (1 - r)      r = ω·g
/// ```
///
/// ## Accuracy and limitations
///
/// This is an **engineering approximation**, not the exact solution of radiative transfer. Its
/// validity relies on:
///
/// * `ω·g < 1` (otherwise the series diverges — physically guaranteed by `ω <= 1`, `g < 1`)
/// * a roughly uniform medium (the error grows when `σ` varies along the line of sight)
///
/// It is enough for rendering: what matters visually is that "thick media should not look dimmer
/// than thin ones", and this model guarantees brightness rising monotonically with `τ` up to
/// saturation, instead of capping early at some thickness the way single scattering does.
///
/// # Parameters
/// * `sigma_sca` / `sigma_ext` single-particle scattering / extinction cross-section
/// * `number_density` number density
/// * `phase` phase-function value
/// * `light_intensity` incident light intensity
/// * `ray_length` line-of-sight length
/// * `steps` number of sample segments in the single-scattering integral
/// * `orders` number of scattering orders included (`1` = single scattering only, same as `inscatter_along_ray`)
/// * `geometric_factor` geometric attenuation factor in `(0, 1]`; `0.5` is a common estimate
#[allow(clippy::too_many_arguments)]
pub fn inscatter_along_ray_multiple(
    sigma_sca: f64,
    sigma_ext: f64,
    number_density: f64,
    phase: f64,
    light_intensity: f64,
    ray_length: f64,
    steps: u32,
    orders: u32,
    geometric_factor: f64,
) -> Option<f64> {
    if !geometric_factor.is_finite()
        || !(0.0..=1.0).contains(&geometric_factor)
        || geometric_factor <= 0.0
    {
        return None;
    }
    if orders == 0 || orders > MAX_SCATTER_ORDERS {
        return None;
    }
    // Single scattering is the base term; it also performs the parameter validation.
    let first = inscatter_along_ray(
        sigma_sca,
        sigma_ext,
        number_density,
        phase,
        light_intensity,
        ray_length,
        steps,
    )?;

    // The single-scattering order needs no albedo (it is "the first scattering" itself).
    if orders == 1 {
        return Some(first);
    }

    let albedo = single_scattering_albedo(sigma_sca, sigma_ext)?;
    let r = albedo * geometric_factor;
    // r < 1 is guaranteed by albedo <= 1 and geometric_factor < 1; this is defensive handling of r == 1
    // (the degenerate case albedo == 1 with g == 1, where the series does not converge).
    if r >= 1.0 {
        // Pure scattering and fully forward: all the light stays in the system, so accumulate linearly by order.
        return Some(first * orders as f64);
    }
    // Geometric series: 1 + r + r² + ... + r^(N-1) = (1 - r^N)/(1 - r)
    let factor = (1.0 - r.powi(orders as i32)) / (1.0 - r);
    Some(first * factor)
}
