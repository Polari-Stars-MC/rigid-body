//! The **spectral** version of the Tyndall effect: scattering computed as three RGB channels.
//!
//! ## Why per-channel at all
//!
//! The scalar version in [`crate::tyndall`] assumes every wavelength behaves the same. In reality:
//!
//! * the wavelength dependence of Mie scattering is **weak but non-zero** — blue is extinguished slightly more than red
//! * so **after passing through thick smoke the light shaft turns red** (blue is scattered away first)
//! * this is the same mechanism that reddens the sun at sunset
//!
//! The scalar version can only make a light shaft "dimmer"; the per-channel version can make it "warmer" — a large visual difference.
//!
//! ## Wavelength to RGB
//!
//! Uses Dan Bruton's classic approximation (`www.midnightkite.com/color.html`), which splits
//! the visible band (380~780 nm) into six linearly interpolated segments. It is not an exact
//! CIE standard-observer match, but it is good enough for rendering — the error shows mainly at
//! the deep violet and deep red ends, and those regions are not prominent in a light shaft anyway.
//!
//! **Chromaticity accuracy is not the goal**: real CIE 1931 matching needs three 471-entry
//! lookup tables, and the payoff would only be more accurate purples. That trade-off is an
//! engineering judgement, documented here to avoid misunderstanding.
//!
//! ## The energy-conservation constraint
//!
//! The scattering coefficient of each RGB channel must satisfy `σ_sca_channel <= σ_ext_channel`
//! (independently per channel). That constraint is checked in [`SpectralOptics::is_valid`].

/// Visible wavelength range (metres).
pub const VISIBLE_MIN_M: f64 = 380e-9;
/// Upper bound of the visible wavelength range (metres).
pub const VISIBLE_MAX_M: f64 = 780e-9;

/// Three-channel (RGB) optical parameters.
///
/// Each channel carries its own scattering/extinction cross-section, because **extinction depends on wavelength**.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpectralOptics {
    /// Red-channel scattering cross-section (m²).
    pub sigma_sca_r: f64,
    /// Green-channel scattering cross-section (m²).
    pub sigma_sca_g: f64,
    /// Blue-channel scattering cross-section (m²).
    pub sigma_sca_b: f64,
    /// Red-channel extinction cross-section (m²).
    pub sigma_ext_r: f64,
    /// Green-channel extinction cross-section (m²).
    pub sigma_ext_g: f64,
    /// Blue-channel extinction cross-section (m²).
    pub sigma_ext_b: f64,
    /// Single-particle mass (kg).
    pub mass: f64,
}

impl SpectralOptics {
    /// Validation: per channel `0 <= sigma_sca <= sigma_ext`, `mass > 0`, everything finite.
    pub fn is_valid(&self) -> bool {
        let ch_ok = |s: f64, e: f64| s.is_finite() && e.is_finite() && s >= 0.0 && e >= s;
        ch_ok(self.sigma_sca_r, self.sigma_ext_r)
            && ch_ok(self.sigma_sca_g, self.sigma_ext_g)
            && ch_ok(self.sigma_sca_b, self.sigma_ext_b)
            && self.mass.is_finite()
            && self.mass > 0.0
    }

    /// Build the three-channel version from single-wavelength parameters + a centre wavelength.
    ///
    /// The Mie wavelength-scaling relation `σ ∝ λ^(-n)` pushes the same particle's
    /// cross-sections onto the three channel wavelengths:
    ///
    /// ```text
    /// σ(λ) = σ_ref · (λ / λ_ref)^(-n)
    /// ```
    ///
    /// Choosing `n`:
    ///
    /// | `n` | Meaning |
    /// | --- | --- |
    /// | `4` | Rayleigh limit (strongly blue) |
    /// | `1~2` | Mie regime (weakly blue, **the actual Tyndall case**) |
    /// | `0` | No wavelength dependence |
    ///
    /// So for a Tyndall light shaft `n` should be `1.0~1.5`, not 4.
    ///
    /// ## Scattering and extinction use **different** exponents
    ///
    /// This is where this function is easy to get wrong. The first version used one
    /// `exponent` for both `sigma_sca` and `sigma_ext`, and the result was that the
    /// three channels had **exactly the same albedo** — yet the per-channel albedo
    /// difference is half of what makes a light shaft take on colour (the other half is
    /// the extinction difference).
    ///
    /// Physically: `σ_ext = σ_sca + σ_abs`. **Scattering** has a strong wavelength
    /// dependence (∝λ⁻ⁿ, n=4 in the Rayleigh limit), whereas the wavelength dependence of
    /// **absorption** is usually much weaker (grey-body / broadband absorption, n≈0). So the
    /// effective extinction exponent sits between the two and is supplied separately through
    /// `absorption_exponent`:
    ///
    /// ```text
    /// σ_sca(λ) = σ_sca_ref · (λ/λ_ref)^(-n_sca)
    /// σ_abs_ref = σ_ext_ref - σ_sca_ref
    /// σ_abs(λ) = σ_abs_ref · (λ/λ_ref)^(-n_abs)
    /// σ_ext(λ) = σ_sca(λ) + σ_abs(λ)
    /// ```
    ///
    /// With `absorption_exponent = 0` (grey-body absorption) a purely scattering medium
    /// (`σ_abs = 0`) degenerates to `σ_ext = σ_sca`, matching the first version's behaviour.
    pub fn from_monochrome(
        sigma_sca: f64,
        sigma_ext: f64,
        mass: f64,
        wavelength_ref: f64,
        exponent: f64,
    ) -> Option<Self> {
        // Grey-body absorption: the absorbing part has no wavelength dependence. A reasonable approximation for clear smoke / water droplets.
        Self::from_monochrome_split(sigma_sca, sigma_ext, mass, wavelength_ref, exponent, 0.0)
    }

    /// Same as [`Self::from_monochrome`], but letting scattering and absorption use different wavelength exponents.
    ///
    /// `absorption_exponent = 0` is grey-body absorption with no wavelength preference; larger
    /// values mean absorption biased towards the blue end. Requires `absorption_exponent >= 0`
    /// (absorption growing towards the blue is physically unusual but mathematically allowed; a
    /// negative value would make red absorb more, and is rejected to prevent misuse).
    pub fn from_monochrome_split(
        sigma_sca: f64,
        sigma_ext: f64,
        mass: f64,
        wavelength_ref: f64,
        scattering_exponent: f64,
        absorption_exponent: f64,
    ) -> Option<Self> {
        if !sigma_sca.is_finite()
            || !sigma_ext.is_finite()
            || !mass.is_finite()
            || !wavelength_ref.is_finite()
            || !scattering_exponent.is_finite()
            || !absorption_exponent.is_finite()
        {
            return None;
        }
        if sigma_sca < 0.0
            || sigma_ext < sigma_sca
            || mass <= 0.0
            || wavelength_ref <= 0.0
            || absorption_exponent < 0.0
        {
            return None;
        }
        let sigma_abs = sigma_ext - sigma_sca;
        let sca_scale = |lambda: f64| (lambda / wavelength_ref).powf(-scattering_exponent);
        let abs_scale = |lambda: f64| (lambda / wavelength_ref).powf(-absorption_exponent);
        let channel = |lambda_nm: f64| {
            let lambda = lambda_nm * 1e-9;
            let s = sigma_sca * sca_scale(lambda);
            let a = sigma_abs * abs_scale(lambda);
            (s, s + a)
        };
        let (sr, er) = channel(RED_NM);
        let (sg, eg) = channel(GREEN_NM);
        let (sb, eb) = channel(BLUE_NM);
        Some(Self {
            sigma_sca_r: sr,
            sigma_sca_g: sg,
            sigma_sca_b: sb,
            sigma_ext_r: er,
            sigma_ext_g: eg,
            sigma_ext_b: eb,
            mass,
        })
    }
}

/// Red-channel centre wavelength (nm).
pub const RED_NM: f64 = 650.0;
/// Green-channel centre wavelength (nm).
pub const GREEN_NM: f64 = 550.0;
/// Blue-channel centre wavelength (nm).
pub const BLUE_NM: f64 = 450.0;

impl SpectralOptics {
    /// Compute the three-channel cross-sections directly from **exact Mie scattering** + material parameters.
    ///
    /// This is the physical version of [`SpectralOptics::from_monochrome`]. Differences:
    ///
    /// | | `from_monochrome` | `from_mie` (this function) |
    /// | --- | --- | --- |
    /// | Wavelength dependence | power-law fit `σ ∝ λ^(-n)` | **exact Mie solution per channel** |
    /// | Inputs needed | hand-tuned `exponent` | particle diameter + complex refractive index + density |
    /// | Physical origin | none (a fit) | Clausius–Mossotti / Mie series |
    ///
    /// ## Computation chain
    ///
    /// ```text
    /// diameter d, refractive index (n, κ), density ρ
    ///   ↓ x = π·d/λ            size parameter of each channel
    ///   ↓ exact Mie            Q_sca(λ), Q_ext(λ)
    ///   ↓ × geometric cross-section πd²/4     σ_sca(λ), σ_ext(λ)
    ///   ↓ mass = ρ·πd³/6
    /// SpectralOptics
    /// ```
    ///
    /// ## Why this beats a power-law fit
    ///
    /// The power law `σ ∝ λ^(-n)` holds strictly only in the **Rayleigh regime** (`x ≪ 1`),
    /// where `n = 4`. In the Mie regime (`x ~ 1`) the wavelength dependence is not a power
    /// law — it oscillates (interference structure), and a single `n` can only approximate it.
    ///
    /// This function solves the Mie equation per channel and **includes the oscillatory
    /// structure automatically**.
    ///
    /// # Parameters
    /// * `diameter` particle diameter (m)
    /// * `refractive_index_real` real part `n` (water 1.33, minerals 1.5~1.6, soot 1.5~2.0)
    /// * `refractive_index_imag` imaginary part `κ` (0 = transparent, soot 0.1~0.8)
    /// * `density` particle density (kg/m³, water 1000, quartz 2650, soot ~1800)
    ///
    /// # Returns
    /// `Some(SpectralOptics)`; `None` when the parameters are invalid or the Mie series fails in any channel.
    pub fn from_mie(
        diameter: f64,
        refractive_index_real: f64,
        refractive_index_imag: f64,
        density: f64,
    ) -> Option<Self> {
        if !diameter.is_finite()
            || !refractive_index_real.is_finite()
            || !refractive_index_imag.is_finite()
            || !density.is_finite()
        {
            return None;
        }
        if diameter <= 0.0
            || refractive_index_real <= 0.0
            || refractive_index_imag < 0.0
            || density <= 0.0
        {
            return None;
        }
        let radius = diameter * 0.5;
        // Geometric cross-section πr².
        let geom = core::f64::consts::PI * radius * radius;

        let channel = |lambda_nm: f64| {
            let lambda = lambda_nm * 1e-9;
            let x = core::f64::consts::PI * diameter / lambda;
            let (q_ext, q_sca, _) = crate::tyndall::mie_efficiencies_complex(
                x,
                refractive_index_real,
                refractive_index_imag,
            )?;
            // Clamp `sigma_ext >= sigma_sca`: for a transparent particle the two are
            // mathematically equal, but the floating-point subtraction can make `q_sca`
            // slightly larger than `q_ext` (order 1e-17). Without the clamp, `is_valid()`
            // would randomly reject valid input.
            let sca = (q_sca * geom).max(0.0);
            let ext = (q_ext * geom).max(sca);
            Some((sca, ext))
        };
        let (sr, er) = channel(RED_NM)?;
        let (sg, eg) = channel(GREEN_NM)?;
        let (sb, eb) = channel(BLUE_NM)?;

        // mass = ρ·(4/3)πr³ = ρ·πd³/6
        let mass = density * core::f64::consts::PI * diameter.powi(3) / 6.0;
        if mass <= 0.0 || !mass.is_finite() {
            return None;
        }
        let optics = Self {
            sigma_sca_r: sr,
            sigma_sca_g: sg,
            sigma_sca_b: sb,
            sigma_ext_r: er,
            sigma_ext_g: eg,
            sigma_ext_b: eb,
            mass,
        };
        if optics.is_valid() {
            Some(optics)
        } else {
            None
        }
    }
}
/// RGB three-channel radiance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpectralLuminance {
    /// Red channel.
    pub r: f64,
    /// Green channel.
    pub g: f64,
    /// Blue channel.
    pub b: f64,
}

impl SpectralLuminance {
    /// All zero.
    pub const ZERO: Self = Self {
        r: 0.0,
        g: 0.0,
        b: 0.0,
    };

    /// All three channels are finite and non-negative.
    pub fn is_finite_non_negative(&self) -> bool {
        self.r.is_finite()
            && self.g.is_finite()
            && self.b.is_finite()
            && self.r >= 0.0
            && self.g >= 0.0
            && self.b >= 0.0
    }

    /// Perceptual brightness (Rec. 709 weights), for comparison with the scalar version.
    pub fn luminance(&self) -> f64 {
        0.2126 * self.r + 0.7152 * self.g + 0.0722 * self.b
    }

    /// Normalise so the largest channel is 1, returning `(r, g, b)`.
    ///
    /// Used for **hue analysis**: is the light shaft reddish or bluish? Returns all zeros rather than NaN when everything is zero.
    pub fn normalized(&self) -> (f64, f64, f64) {
        let max = self.r.max(self.g).max(self.b);
        if max <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        (self.r / max, self.g / max, self.b / max)
    }
}

/// Convert a wavelength (metres) to RGB, each channel in `0..=1`.
///
/// Outside the visible range it returns all zeros (not an error — ultraviolet produces no vision).
///
/// Algorithm: Dan Bruton's piecewise-linear approximation.
pub fn wavelength_to_rgb(wavelength_m: f64) -> Option<(f64, f64, f64)> {
    if !wavelength_m.is_finite() {
        return None;
    }
    let nm = wavelength_m * 1e9;
    if !(VISIBLE_MIN_M * 1e9..=VISIBLE_MAX_M * 1e9).contains(&nm) {
        return Some((0.0, 0.0, 0.0));
    }

    let (r, g, b) = if nm < 440.0 {
        (-(nm - 440.0) / 60.0, 0.0, 1.0)
    } else if nm < 490.0 {
        (0.0, (nm - 440.0) / 50.0, 1.0)
    } else if nm < 510.0 {
        (0.0, 1.0, -(nm - 510.0) / 20.0)
    } else if nm < 580.0 {
        ((nm - 510.0) / 70.0, 1.0, 0.0)
    } else if nm < 645.0 {
        (1.0, -(nm - 645.0) / 65.0, 0.0)
    } else {
        (1.0, 0.0, 0.0)
    };

    // Visual sensitivity is low at both ends (<420nm and >700nm), so the intensity is attenuated the way Bruton does it.
    let factor = if nm < 420.0 {
        0.3 + 0.7 * (nm - 380.0) / 40.0
    } else if nm > 700.0 {
        0.3 + 0.7 * (780.0 - nm) / 80.0
    } else {
        1.0
    };

    Some((
        (r * factor).clamp(0.0, 1.0),
        (g * factor).clamp(0.0, 1.0),
        (b * factor).clamp(0.0, 1.0),
    ))
}

/// Per-channel scattered radiance along a line of sight through a **uniform** medium.
///
/// The same model as [`crate::tyndall::inscatter_along_ray`], computed once per channel, each
/// channel using its own `σ_sca` / `σ_ext`.
///
/// That is what lets it show "the light shaft turns red in thick smoke": blue has the larger
/// `σ_ext` and therefore attenuates faster.
///
/// # Parameters
/// * `optics` three-channel optical parameters
/// * `number_density` number density (per m³)
/// * `phase` phase-function value (shared by the three channels — the wavelength dependence of the phase function is far weaker than that of the cross-sections)
/// * `light` three-channel incident light intensity
/// * `ray_length` line-of-sight length
/// * `steps` number of sample segments
#[allow(clippy::too_many_arguments)]
pub fn inscatter_spectral(
    optics: SpectralOptics,
    number_density: f64,
    phase: f64,
    light: SpectralLuminance,
    ray_length: f64,
    steps: u32,
) -> Option<SpectralLuminance> {
    if !optics.is_valid() || !light.is_finite_non_negative() {
        return None;
    }
    if !number_density.is_finite()
        || !phase.is_finite()
        || !ray_length.is_finite()
        || number_density < 0.0
        || phase < 0.0
        || ray_length < 0.0
        || steps == 0
    {
        return None;
    }
    if ray_length == 0.0 || number_density == 0.0 {
        return Some(SpectralLuminance::ZERO);
    }

    let n_steps = steps as f64;
    let ds = ray_length / n_steps;

    // Per channel: scattered = σ_sca·n·phase·light, tau_per_step = σ_ext·n·ds.
    // Midpoint method, same as the scalar version, so single-channel results are bit-comparable.
    let mut out = SpectralLuminance::ZERO;
    for (sca, ext, l_in, acc) in [
        (optics.sigma_sca_r, optics.sigma_ext_r, light.r, &mut out.r),
        (optics.sigma_sca_g, optics.sigma_ext_g, light.g, &mut out.g),
        (optics.sigma_sca_b, optics.sigma_ext_b, light.b, &mut out.b),
    ] {
        let scattered = sca * number_density * phase * l_in;
        let trans_per_step = (-ext * number_density * ds).exp();
        let mut trans = trans_per_step.sqrt();
        let mut sum = 0.0;
        for _ in 0..steps {
            sum += trans * scattered * ds;
            trans *= trans_per_step;
        }
        *acc = sum;
    }
    Some(out)
}

/// Per-channel single-scattering albedo (per channel `σ_sca/σ_ext`).
///
/// The normalised ratio shows directly which colour scattering prefers.
pub fn spectral_albedo(optics: SpectralOptics) -> Option<SpectralLuminance> {
    if !optics.is_valid() {
        return None;
    }
    Some(SpectralLuminance {
        r: optics.sigma_sca_r / optics.sigma_ext_r,
        g: optics.sigma_sca_g / optics.sigma_ext_g,
        b: optics.sigma_sca_b / optics.sigma_ext_b,
    })
}

/// Per-channel Beer–Lambert transmittance.
pub fn spectral_transmittance(
    optics: SpectralOptics,
    number_density: f64,
    path_length: f64,
) -> Option<SpectralLuminance> {
    if !optics.is_valid() {
        return None;
    }
    if !number_density.is_finite() || !path_length.is_finite() {
        return None;
    }
    if number_density < 0.0 || path_length < 0.0 {
        return None;
    }
    let tau = |e: f64| (-e * number_density * path_length).exp();
    Some(SpectralLuminance {
        r: tau(optics.sigma_ext_r),
        g: tau(optics.sigma_ext_g),
        b: tau(optics.sigma_ext_b),
    })
}

// ── Particle-driven spectral scattering ─────────────────────────────
//
// Combines `tyndall_particles`' particle-cloud sampling with `tyndall_spectral`'s
// per-channel accumulation: sample the number density along the line of sight from the
// particle distribution, then accumulate Beer–Lambert for **each of the three channels**.
//
// This is the complete implementation of "coloured light shafts in drifting smoke" — the
// two earlier modules each had half of it:
//
// * `tyndall_particles` is particle-driven but outputs a scalar
// * `tyndall_spectral` is per-channel but only supports a uniform medium

/// Per-channel scattered radiance along a line of sight through a **particle cloud**.
///
/// Same physical model as [`crate::tyndall_particles::inscatter_through_particles`], computed
/// once per R/G/B channel, each channel using its own `σ_sca` / `σ_ext`.
///
/// ## Key implementation detail: the three channels' transmittances must accumulate **independently**
///
/// The easy mistake is to accumulate all three channels with one shared transmittance scalar.
/// Then blue would not attenuate faster than red and the "reddening" disappears. Each channel
/// needs its own `trans_r` / `trans_g` / `trans_b`.
///
/// ## Reusing the sample points
///
/// All three channels sample the **same line of sight**, so the number density is computed once
/// and shared — the kernel-evaluation cost drops to a third compared with calling the
/// single-channel function three times.
#[allow(clippy::too_many_arguments)]
pub fn inscatter_spectral_through_particles(
    positions: &[[f64; 3]],
    optics: SpectralOptics,
    origin: [f64; 3],
    direction: [f64; 3],
    length: f64,
    smoothing_radius: f64,
    phase: f64,
    light: SpectralLuminance,
    steps: u32,
) -> Option<SpectralLuminance> {
    if !optics.is_valid() || !light.is_finite_non_negative() {
        return None;
    }
    if !origin.iter().all(|v| v.is_finite())
        || !direction.iter().all(|v| v.is_finite())
        || !length.is_finite()
        || !phase.is_finite()
    {
        return None;
    }
    if length < 0.0 || phase < 0.0 || steps == 0 {
        return None;
    }
    // The direction must already be normalised — the same constraint as the scalar version; see tyndall_particles for the reason.
    let norm =
        (direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2])
            .sqrt();
    if (norm - 1.0).abs() > 1e-6 {
        return None;
    }
    if length == 0.0 || positions.is_empty() {
        return Some(SpectralLuminance::ZERO);
    }

    let n_steps = steps as f64;
    let ds = length / n_steps;

    // Per-channel scattered source strength (the part independent of number density).
    let src_r = optics.sigma_sca_r * phase * light.r;
    let src_g = optics.sigma_sca_g * phase * light.g;
    let src_b = optics.sigma_sca_b * phase * light.b;

    // Three independent transmittances.
    let mut trans_r = 1.0f64;
    let mut trans_g = 1.0f64;
    let mut trans_b = 1.0f64;
    let mut sum_r = 0.0f64;
    let mut sum_g = 0.0f64;
    let mut sum_b = 0.0f64;

    // Build the uniform grid once to bring each step's density query from O(N) down to O(k).
    // All three channels share the sampling, so the grid pays off exactly as it does in the
    // scalar version.
    // With few particles, building the grid is not worth it, so the naive path is used.
    const GRID_THRESHOLD: usize = 64;
    let grid = if positions.len() >= GRID_THRESHOLD {
        Some(crate::tyndall_particles::UniformGrid::build(
            positions,
            smoothing_radius,
        )?)
    } else {
        None
    };

    for k in 0..steps {
        let t = (k as f64 + 0.5) * ds;
        let q = [
            origin[0] + direction[0] * t,
            origin[1] + direction[1] * t,
            origin[2] + direction[2] * t,
        ];
        // The number density is sampled once and shared by the three channels.
        let n = match &grid {
            Some(g) => g.number_density(q, smoothing_radius)?,
            None => {
                crate::tyndall_particles::sample_number_density(positions, q, smoothing_radius)?
            }
        };

        sum_r += trans_r * n * src_r * ds;
        sum_g += trans_g * n * src_g * ds;
        sum_b += trans_b * n * src_b * ds;

        trans_r *= (-optics.sigma_ext_r * n * ds).exp();
        trans_g *= (-optics.sigma_ext_g * n * ds).exp();
        trans_b *= (-optics.sigma_ext_b * n * ds).exp();

        // Exit early once all three channels have decayed to negligible.
        if trans_r < 1e-12 && trans_g < 1e-12 && trans_b < 1e-12 {
            break;
        }
    }

    Some(SpectralLuminance {
        r: sum_r,
        g: sum_g,
        b: sum_b,
    })
}
/// Complete version: particle-driven + per-channel + **multiple scattering** + **spatial acceleration**.
///
/// Combines four previously decided capabilities into one function:
///
/// | Capability | Source |
/// | --- | --- |
/// | Particle-cloud driven |  |
/// | RGB per-channel |  |
/// | Multiple scattering |  |
/// | Uniform-grid acceleration |  |
///
/// ## Multiple scattering in the per-channel case
///
/// Each channel has **its own albedo** `ω_ch = σ_sca_ch / σ_ext_ch`, so the series ratio
/// `r_ch` differs too:
///
/// ```text
/// L_ch = L1_ch · (1 - r_ch^N) / (1 - r_ch)      r_ch = ω_ch · g
/// ```
///
/// A single shared `r` cannot be used — it would give all three channels the same correction
/// factor and the higher-order part of "thick media turn red" would be lost.
///
/// ## Acceleration
///
/// The three channels share the number-density sampling along one line of sight, so the grid is
/// built once and each sample point is queried once.
#[allow(clippy::too_many_arguments)]
pub fn inscatter_spectral_full(
    positions: &[[f64; 3]],
    optics: SpectralOptics,
    origin: [f64; 3],
    direction: [f64; 3],
    length: f64,
    smoothing_radius: f64,
    phase: f64,
    light: SpectralLuminance,
    steps: u32,
    orders: u32,
    geometric_factor: f64,
) -> Option<SpectralLuminance> {
    if orders == 0 || orders > crate::tyndall::MAX_SCATTER_ORDERS {
        return None;
    }
    if !geometric_factor.is_finite() || geometric_factor <= 0.0 || geometric_factor > 1.0 {
        return None;
    }

    // Single scattering (with acceleration).
    let first = inscatter_spectral_through_particles(
        positions,
        optics,
        origin,
        direction,
        length,
        smoothing_radius,
        phase,
        light,
        steps,
    )?;
    if orders == 1 {
        return Some(first);
    }

    // Each channel's own albedo.
    let albedo = crate::tyndall_spectral::spectral_albedo(optics)?;
    let series = |l1: f64, alb: f64| {
        let r = alb * geometric_factor;
        if r >= 1.0 {
            // Degenerate case: pure scattering + g=1, all the light stays in the system.
            return l1 * orders as f64;
        }
        l1 * (1.0 - r.powi(orders as i32)) / (1.0 - r)
    };
    Some(SpectralLuminance {
        r: series(first.r, albedo.r),
        g: series(first.g, albedo.g),
        b: series(first.b, albedo.b),
    })
}
// ── CIE 1931 colour-matching functions and spectral integration ──
//
// Three discrete wavelengths (650/550/450 nm) can only roughly represent colour. "Physically
// correct colour" needs weighting a **continuous spectrum** by the CIE 1931 standard observer's
// matching functions and integrating.
//
// This uses the **multi-lobe Gaussian analytic fit** of Wyman, Sloan, Shirley (JCGT 2013),
// which needs no 471-entry lookup table:
//
// ```text
// x̄(λ) = 1.056 g(λ;599.8,37.9,31.0) + 0.362 g(λ;442.0,16.0,26.7) - 0.065 g(λ;501.1,20.4,26.2)
// ȳ(λ) = 0.821 g(λ;568.8,46.9,40.5) + 0.286 g(λ;530.9,16.3,31.1)
// z̄(λ) = 1.217 g(λ;437.0,11.8,36.0) + 0.681 g(λ;459.0,26.0,13.8)
// ```
//
// `g` is a piecewise Gaussian: `σ` is `σ₁` when `λ < μ`, otherwise `σ₂`.
//
// **Accuracy**: the fit error is about 1% of the peak, which is enough for rendering. Use the
// official tables when colorimetry-grade accuracy is required.

/// Piecewise Gaussian lobe `g(λ; μ, σ₁, σ₂)`.
fn cie_lobe(lambda_nm: f64, mu: f64, s1: f64, s2: f64) -> f64 {
    let s = if lambda_nm < mu { s1 } else { s2 };
    let t = (lambda_nm - mu) / s;
    (-0.5 * t * t).exp()
}

/// CIE 1931 standard-observer colour-matching functions `(x̄, ȳ, z̄)`.
///
/// Uses the multi-lobe Gaussian fit of [Wyman, Sloan, Shirley (JCGT 2013)]. `ȳ` is also the
/// photometric function `V(λ)`.
///
/// Outside the visible range it returns values close to zero (Gaussian decay) with no special
/// handling.
///
/// [Wyman, Sloan, Shirley (JCGT 2013)]: http://jcgt.org/published/0002/02/01/
pub fn cie_color_matching(lambda_nm: f64) -> Option<(f64, f64, f64)> {
    if !lambda_nm.is_finite() {
        return None;
    }
    let xb = 1.056 * cie_lobe(lambda_nm, 599.8, 37.9, 31.0)
        + 0.362 * cie_lobe(lambda_nm, 442.0, 16.0, 26.7)
        - 0.065 * cie_lobe(lambda_nm, 501.1, 20.4, 26.2);
    let yb = 0.821 * cie_lobe(lambda_nm, 568.8, 46.9, 40.5)
        + 0.286 * cie_lobe(lambda_nm, 530.9, 16.3, 31.1);
    let zb = 1.217 * cie_lobe(lambda_nm, 437.0, 11.8, 36.0)
        + 0.681 * cie_lobe(lambda_nm, 459.0, 26.0, 13.8);
    Some((xb, yb, zb))
}

/// CIE XYZ (D65 white point) → **linear** sRGB.
///
/// Uses the IEC 61966-2-1 matrix. Negative values are clamped to 0 (colours outside the sRGB
/// gamut cannot be represented).
///
/// The result is **linear**; displaying it still needs gamma encoding (approximately `v^(1/2.2)`).
pub fn xyz_to_linear_srgb(x: f64, y: f64, z: f64) -> Option<(f64, f64, f64)> {
    if !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return None;
    }
    let r = 3.2406 * x - 1.5372 * y - 0.4986 * z;
    let g = -0.9689 * x + 1.8758 * y + 0.0415 * z;
    let b = 0.0557 * x - 0.2040 * y + 1.0570 * z;
    Some((r.max(0.0), g.max(0.0), b.max(0.0)))
}

/// Spectral integration: compute RGB from **sample points** (wavelength in nm + spectral radiance).
///
/// Trapezoidal integration:
///
/// ```text
/// X = ∫ L(λ)·x̄(λ) dλ        Y = ∫ L(λ)·ȳ(λ) dλ        Z = ∫ L(λ)·z̄(λ) dλ
/// ```
///
/// Then converted to RGB through [`xyz_to_linear_srgb`].
///
/// # Parameters
/// * `samples` at least 2 `(lambda_nm, radiance)` pairs, in **ascending** wavelength order
///
/// # Returns
/// `Some(SpectralLuminance)` (**linear** sRGB); `None` when there are too few samples or a value is non-finite.
///
/// # Normalisation
///
/// The result is normalised by the integral of `ȳ`, so that "a flat spectrum = unit radiance".
/// Callers then do not have to care about the absolute scale.
pub fn spectral_samples_to_rgb(samples: &[(f64, f64)]) -> Option<SpectralLuminance> {
    if samples.len() < 2 {
        return None;
    }
    let mut xyz = [0.0f64; 3];
    let mut y_norm = 0.0f64;
    for i in 1..samples.len() {
        let (l0, r0) = samples[i - 1];
        let (l1, r1) = samples[i];
        if !l0.is_finite() || !l1.is_finite() || !r0.is_finite() || !r1.is_finite() {
            return None;
        }
        if l1 <= l0 {
            // Must be ascending, otherwise the integral is meaningless.
            return None;
        }
        if r0 < 0.0 || r1 < 0.0 {
            return None;
        }
        let d = l1 - l0;
        let (x0, y0, z0) = cie_color_matching(l0)?;
        let (x1, y1, z1) = cie_color_matching(l1)?;
        // Trapezoid: 0.5·(f0+f1)·dλ
        xyz[0] += 0.5 * (r0 * x0 + r1 * x1) * d;
        xyz[1] += 0.5 * (r0 * y0 + r1 * y1) * d;
        xyz[2] += 0.5 * (r0 * z0 + r1 * z1) * d;
        // Normalisation denominator: the ȳ integral of white light (radiance = 1).
        y_norm += 0.5 * (y0 + y1) * d;
    }
    if y_norm <= 0.0 {
        return None;
    }
    let (r, g, b) = xyz_to_linear_srgb(xyz[0] / y_norm, xyz[1] / y_norm, xyz[2] / y_norm)?;
    Some(SpectralLuminance { r, g, b })
}

/// Per-wavelength Mie spectral sampling: returns `(λ_nm, σ_sca, σ_ext)`.
///
/// This is the data source for [`spectral_samples_to_rgb`] — it discretises the particle's
/// continuous spectrum into `samples` sample points for the trapezoidal integration.
///
/// The wavelength range is fixed to `380~780 nm` (visible), evenly spaced.
///
/// # Returns
/// `Some(Vec)` of length `samples`, in ascending wavelength order; `None` when `samples < 2`
/// or the parameters are invalid.
#[allow(clippy::too_many_arguments)]
pub fn mie_spectral_samples(
    diameter: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
    samples: u32,
) -> Option<Vec<(f64, f64, f64)>> {
    if !diameter.is_finite()
        || !refractive_index_real.is_finite()
        || !refractive_index_imag.is_finite()
    {
        return None;
    }
    if diameter <= 0.0 || refractive_index_real <= 0.0 || refractive_index_imag < 0.0 {
        return None;
    }
    if !(2..=512).contains(&samples) {
        return None;
    }
    let radius = diameter * 0.5;
    let geom = core::f64::consts::PI * radius * radius;
    let n = samples as f64;
    let mut out = Vec::with_capacity(samples as usize);
    for i in 0..samples {
        let lambda_nm =
            VISIBLE_MIN_M * 1e9 + (VISIBLE_MAX_M - VISIBLE_MIN_M) * 1e9 * (i as f64) / (n - 1.0);
        let lambda = lambda_nm * 1e-9;
        let x = core::f64::consts::PI * diameter / lambda;
        let (q_ext, q_sca, _) = crate::tyndall::mie_efficiencies_complex(
            x,
            refractive_index_real,
            refractive_index_imag,
        )?;
        let sca = (q_sca * geom).max(0.0);
        let ext = (q_ext * geom).max(sca);
        out.push((lambda_nm, sca, ext));
    }
    Some(out)
}

/// **Continuous-spectrum scattering in a uniform medium → linear sRGB**.
///
/// This is the physical upgrade of the three-discrete-wavelength version:
///
/// | | Three discrete wavelengths | This function |
/// | --- | --- | --- |
/// | Spectral sampling | fixed 650/550/450 nm | `samples` evenly spaced points (380~780 nm) |
/// | Weighting | three points taken directly | **CIE 1931 matching-function trapezoidal integration** |
/// | Oscillatory structure of the Mie regime | missed by three-point sampling | solved per point and kept by the integral |
/// | Cost | 3 Mie evaluations | `samples` Mie evaluations + `samples` scattering integrals |
///
/// ## Why σ cannot be integrated first and scattering computed once afterwards
///
/// Scattered radiance is **non-linear** in `σ` (`1 − exp(−τ)` with Beer–Lambert accumulation),
/// so `L(λ)` must be computed per wavelength first and only then integrated linearly. That is a
/// basic requirement of radiometry.
///
/// # Parameters
/// * `diameter` / `refractive_index_real` / `refractive_index_imag` material parameters
/// * `number_density` number density (per m³)
/// * `phase` phase-function value (forward scattering for Tyndall, `0.7~0.9` Henyey–Greenstein)
/// * `light_intensity` incident light intensity (white spectrum, flat)
/// * `ray_length` line-of-sight length
/// * `steps` number of sample segments in the single-scattering integral
/// * `samples` number of spectral samples (recommended `15~31`)
///
/// # Returns
/// `Some(SpectralLuminance)` (linear sRGB, `ȳ`-normalised); `None` when the parameters are invalid.
#[allow(clippy::too_many_arguments)]
pub fn inscatter_rgb_uniform(
    diameter: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
    number_density: f64,
    phase: f64,
    light_intensity: f64,
    ray_length: f64,
    steps: u32,
    samples: u32,
) -> Option<SpectralLuminance> {
    if !number_density.is_finite()
        || !phase.is_finite()
        || !light_intensity.is_finite()
        || !ray_length.is_finite()
    {
        return None;
    }
    if number_density < 0.0 || phase < 0.0 || light_intensity < 0.0 || ray_length <= 0.0 {
        return None;
    }
    let spectrum = mie_spectral_samples(
        diameter,
        refractive_index_real,
        refractive_index_imag,
        samples,
    )?;

    let mut radiance: Vec<(f64, f64)> = Vec::with_capacity(spectrum.len());
    for (lambda_nm, sca, ext) in spectrum {
        let l = crate::tyndall::inscatter_along_ray(
            sca,
            ext,
            number_density,
            phase,
            light_intensity,
            ray_length,
            steps,
        )?;
        radiance.push((lambda_nm, l));
    }
    spectral_samples_to_rgb(&radiance)
}

/// **Particle cloud + continuous spectrum + CIE integration → linear sRGB**.
///
/// This is the last combination added to the Tyndall chain. Before it, the capabilities were
/// **either/or**:
///
/// | Entry point | Particle-driven | Continuous spectrum |
/// | --- | :---: | :---: |
/// | `inscatter_spectral_full` | ✅ | ❌ (three discrete wavelengths) |
/// | `inscatter_rgb_uniform` | ❌ (uniform medium) | ✅ |
///
/// This function has both: the particle cloud's density field **+** exact Mie per wavelength
/// **+** CIE-weighted integration.
///
/// ## Computation order (not commutative)
///
/// ```text
/// for each λ:  x = πd/λ  →  Mie  →  σ_sca(λ), σ_ext(λ)
///              integrate the particle cloud along the line of sight  →  L(λ)   ← non-linear, must come first
/// then:        CIE trapezoidal integration of L(λ)  →  XYZ  →  linear sRGB   ← linear, can come after
/// ```
///
/// **σ cannot be integrated first and scattering computed once afterwards** — scattered
/// radiance is non-linear in `σ` (`1 − exp(−τ)` with Beer–Lambert accumulation), and reversing
/// the order gives the wrong magnitude. This is a basic requirement of radiometry (emphasised
/// elsewhere too).
///
/// ## Acceleration
///
/// Particle positions are independent of wavelength, so rebuilding the uniform grid for **every
/// wavelength** is wasteful. The current implementation builds one per wavelength
/// (`inscatter_through_particles_accelerated` handles it internally): `samples` grid builds. For
/// `samples = 15`, `N = 10⁶` that is 15 `O(N)` builds — acceptable next to the per-wavelength
/// `O(steps·N)` nanos-scale cost, but not optimal.
///
/// # Parameters
/// * `positions` particle positions
/// * `diameter` / `refractive_index_*` particle material parameters
/// * `particle_mass` single-particle mass (kg)
/// * `origin` / `direction` (**must already be normalised**) / `length` the line of sight
/// * `smoothing_radius` kernel radius (must match the SPH solver)
/// * `phase` phase-function value
/// * `light_intensity` incident light intensity (white spectrum)
/// * `steps` number of scattering-integration segments per wavelength
/// * `samples` number of spectral samples (recommended `15~31`)
///
/// # Returns
/// `Some(SpectralLuminance)` (**linear** sRGB, `ȳ`-normalised); `None` when the parameters are invalid.
#[allow(clippy::too_many_arguments)]
pub fn inscatter_rgb_from_particles(
    positions: &[[f64; 3]],
    diameter: f64,
    refractive_index_real: f64,
    refractive_index_imag: f64,
    particle_mass: f64,
    origin: [f64; 3],
    direction: [f64; 3],
    length: f64,
    smoothing_radius: f64,
    phase: f64,
    light_intensity: f64,
    steps: u32,
    samples: u32,
) -> Option<SpectralLuminance> {
    if !particle_mass.is_finite() || particle_mass <= 0.0 {
        return None;
    }
    let spectrum = mie_spectral_samples(
        diameter,
        refractive_index_real,
        refractive_index_imag,
        samples,
    )?;

    let mut radiance: Vec<(f64, f64)> = Vec::with_capacity(spectrum.len());
    for (lambda_nm, sca, ext) in spectrum {
        let optics = crate::tyndall_particles::ParticleOptics {
            sigma_sca: sca,
            sigma_ext: ext,
            mass: particle_mass,
        };
        let l = crate::tyndall_particles::inscatter_through_particles_accelerated(
            positions,
            optics,
            origin,
            direction,
            length,
            smoothing_radius,
            phase,
            light_intensity,
            steps,
        )?;
        radiance.push((lambda_nm, l));
    }
    spectral_samples_to_rgb(&radiance)
}
