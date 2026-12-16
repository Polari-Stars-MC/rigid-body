//! A minimal complex type and Riccati–Bessel functions.
//!
//! Provides the mathematical basis for the **exact solution** of Mie scattering.
//!
//! ## Why implement it instead of pulling in `num-complex`
//!
//! `mps-formula` currently has **zero external dependencies** (only the local
//! `mps-bindgen-macro` proc-macro). That is deliberate: the formula layer must compile in any
//! host, including special cases without std.
//!
//! Mie scattering needs only four complex operations: add, subtract, multiply, divide. It needs no
//! `sqrt`/`exp`/`log`/trigonometry (those would need their own series implementations). So 60 lines
//! are enough and are not worth a dependency.
//!
//! ## Numerical stability
//!
//! **Upward** recursion of the spherical Bessel function `j_n(x)` diverges for `n > x` (`j_n`
//! itself shrinks sharply as `n` grows). The standard remedy is **downward recursion plus
//! normalisation** (Miller's algorithm), which is what this module uses.
//!
//! The Mie coefficients are computed with Bohren–Huffman's logarithmic-derivative form, which
//! avoids overflow in `psi_n`.
//!
//! Reference: Bohren & Huffman, *Absorption and Scattering of Light by Small Particles*,
//! Wiley 1983, §4.4–4.5.

/// Complex number (`f64` precision).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Complex {
    /// Real part.
    pub re: f64,
    /// Imaginary part.
    pub im: f64,
}

impl Complex {
    /// Zero.
    pub const ZERO: Self = Self { re: 0.0, im: 0.0 };
    /// One.
    pub const ONE: Self = Self { re: 1.0, im: 0.0 };

    /// Construct from real and imaginary parts.
    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    /// Purely real.
    pub const fn from_real(re: f64) -> Self {
        Self { re, im: 0.0 }
    }

    /// Squared modulus.
    pub fn norm_sqr(self) -> f64 {
        self.re * self.re + self.im * self.im
    }

    /// Modulus.
    pub fn abs(self) -> f64 {
        self.norm_sqr().sqrt()
    }

    /// Whether both components are finite.
    pub fn is_finite(self) -> bool {
        self.re.is_finite() && self.im.is_finite()
    }

    /// Reciprocal.
    pub fn recip(self) -> Self {
        let d = self.norm_sqr();
        Self {
            re: self.re / d,
            im: -self.im / d,
        }
    }
}

impl core::ops::Add for Complex {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self {
            re: self.re + o.re,
            im: self.im + o.im,
        }
    }
}

impl core::ops::Sub for Complex {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self {
            re: self.re - o.re,
            im: self.im - o.im,
        }
    }
}

impl core::ops::Mul for Complex {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self {
            re: self.re * o.re - self.im * o.im,
            im: self.re * o.im + self.im * o.re,
        }
    }
}

impl core::ops::Div for Complex {
    type Output = Self;
    fn div(self, o: Self) -> Self {
        let d = o.norm_sqr();
        Self {
            re: (self.re * o.re + self.im * o.im) / d,
            im: (self.im * o.re - self.re * o.im) / d,
        }
    }
}

impl core::ops::Neg for Complex {
    type Output = Self;
    fn neg(self) -> Self {
        Self {
            re: -self.re,
            im: -self.im,
        }
    }
}

/// Upper bound on the Mie order (prevents an endless loop on pathological parameters).
pub const MAX_MIE_ORDER: u32 = 2000;

// Bound downward-recursion work before converting a floating-point argument to an index or
// allocating. This covers the documented x <= 1900 domain even for m = 6 + 0.1i, whose complex
// argument needs start = 11_427. The cap is a work/memory budget, not a mathematical bound on m.
// At the cap, the temporary buffers hold at most 100_002 f64 values (800_016 bytes) or 100_001
// Complex values (1_600_016 bytes).
const MAX_RECURSION_START: usize = 100_000;

/// Compute the spherical Bessel function `j_n(x)` by Miller downward recursion (`x > 0`, real argument).
///
/// Returns the array `j_0..j_n`, of length `n + 1`.
///
/// ## Algorithm
///
/// The upward recursion `j_{n+1} = (2n+1)/x·j_n - j_{n-1}` is numerically unstable for `n > x`
/// (the error is amplified). Downward recursion is stable, but its starting values are unknown —
/// Miller's algorithm picks `j_{N} = 0`, `j_{N-1} = 1` arbitrarily, recurses down to `j_0` and then
/// normalises with the analytic `j_0 = sin(x)/x`.
///
/// The starting order `N` is `max(n + 20, ⌈x⌉ + 30)`; the margin ensures the recursion has
/// converged. Starting orders above 100,000 are rejected before allocation, limiting `x` to 99,970
/// and the temporary buffer to 100,002 `f64` values (800,016 bytes).
///
/// # Returns
/// `Some(vec)`; `None` when `x <= 0`, `n > MAX_MIE_ORDER`, the required recursion exceeds the
/// work limit, or a value is non-finite.
pub fn spherical_bessel_j_series(x: f64, n: u32) -> Option<Vec<f64>> {
    if !x.is_finite() || x <= 0.0 || n > MAX_MIE_ORDER {
        return None;
    }
    let nmax = n as usize;
    let order_start = nmax.checked_add(20)?;
    let x_ceil = x.ceil();
    if x_ceil > MAX_RECURSION_START as f64 {
        return None;
    }
    let argument_start = (x_ceil as usize).checked_add(30)?;
    // The recursion start must pass the turning point n = x: j_n(x) oscillates for n < x and decays
    // exponentially for n > x. Miller's algorithm is only valid when started in the decaying region,
    // hence max(n + 20, ceil(x) + 30).
    let start = order_start.max(argument_start);
    if start > MAX_RECURSION_START {
        return None;
    }
    let len = start.checked_add(2)?;
    let out_len = nmax.checked_add(1)?;

    let mut j = vec![0.0f64; len];
    // Arbitrary start (Miller): j[start] = 0, j[start-1] = 1e-30 (to avoid all zeros).
    j[start] = 0.0;
    j[start - 1] = 1.0e-30;

    // Downward recursion: j_{k-1} = (2k+1)/x · j_k - j_{k+1}
    for k in (1..start).rev() {
        j[k - 1] = (2.0 * k as f64 + 1.0) / x * j[k] - j[k + 1];
    }

    // Normalise with the analytic j_0 = sin(x)/x.
    let j0_exact = x.sin() / x;
    if j[0].abs() < 1e-300 {
        return None;
    }
    let scale = j0_exact / j[0];
    let out = j
        .iter()
        .take(out_len)
        .map(|v| v * scale)
        .collect::<Vec<f64>>();
    Some(out)
}

/// Spherical Neumann function `y_n(x)` (spherical Bessel of the second kind), upward recursion.
///
/// `y_0 = -cos(x)/x`, `y_1 = -cos(x)/x² - sin(x)/x`, then
/// `y_{n+1} = (2n+1)/x·y_n - y_{n-1}`.
///
/// **Upward recursion is stable for `y_n`** (unlike `j_n`), because `y_n` grows with `n`.
pub fn spherical_neumann_y_series(x: f64, n: u32) -> Option<Vec<f64>> {
    if !x.is_finite() || x <= 0.0 || n > MAX_MIE_ORDER {
        return None;
    }
    let nmax = n as usize;
    let mut y = vec![0.0f64; nmax + 1];
    y[0] = -x.cos() / x;
    if nmax >= 1 {
        y[1] = -x.cos() / (x * x) - x.sin() / x;
        for k in 1..nmax {
            y[k + 1] = (2.0 * k as f64 + 1.0) / x * y[k] - y[k - 1];
        }
    }
    Some(y)
}

/// Riccati–Bessel function `psi_n(x) = x·j_n(x)`.
pub fn riccati_bessel_psi(x: f64, n: u32) -> Option<Vec<f64>> {
    let j = spherical_bessel_j_series(x, n)?;
    Some(j.into_iter().map(|v| x * v).collect())
}

/// Riccati–Neumann function `chi_n(x) = -x·y_n(x)`.
///
/// Mind the sign: Bohren–Huffman use `chi_n = -x·y_n` (so `chi_0 = cos(x)` is positive).
pub fn riccati_neumann_chi(x: f64, n: u32) -> Option<Vec<f64>> {
    let y = spherical_neumann_y_series(x, n)?;
    Some(y.into_iter().map(|v| -x * v).collect())
}

/// Riccati–Bessel function `xi_n(x) = psi_n(x) - i·chi_n(x)` (spherical Hankel of the first kind times x).
///
/// `xi_n = x·h_n^(1)(x) = x·(j_n - i·y_n) = psi_n - i·chi_n`.
pub fn riccati_bessel_xi(x: f64, n: u32) -> Option<Vec<Complex>> {
    let psi = riccati_bessel_psi(x, n)?;
    let chi = riccati_neumann_chi(x, n)?;
    Some(
        psi.into_iter()
            .zip(chi)
            .map(|(p, c)| Complex::new(p, -c))
            .collect(),
    )
}

/// Truncation order `n_max` of the Mie series.
///
/// Wiscombe's empirical formula (Bohren–Huffman §4.5):
///
/// ```text
/// x < 8:   n_max = x + 4x^(1/3) + 2
/// x >= 8:  n_max = x + 4.05·x^(1/3) + 2
/// ```
///
/// Add 1 and round. The ceiling is `MAX_MIE_ORDER`.
pub fn mie_max_order(size_parameter: f64) -> Option<u32> {
    if !size_parameter.is_finite() || size_parameter <= 0.0 {
        return None;
    }
    let x = size_parameter;
    let cbrt = x.cbrt();
    let raw = if x < 8.0 {
        x + 4.0 * cbrt + 2.0
    } else {
        x + 4.05 * cbrt + 2.0
    };
    Some((raw.ceil() as u32).clamp(1, MAX_MIE_ORDER))
}

/// The **logarithmic derivative** sequence `D_n(z) = psi_n'(z)/psi_n(z)` of the Mie argument `z` (`n = 0..nmax`).
///
/// ## Why this function is the heart of the Mie computation
///
/// Computing `psi_n(z)` directly needs spherical Bessel functions of a complex argument. Power
/// series lose accuracy quickly for large `|z|` (cancellation), so that route does not get far.
///
/// But the Mie coefficients only need `D_n`, which satisfies a **first-order recursion**:
///
/// ```text
/// D_{n-1}(z) = n/z - 1/(D_n(z) + n/z)
/// ```
///
/// Solved **downward** (`n` from large to small) this recursion is numerically stable for every
/// `|z|`. The starting condition uses `D_N ≈ 0` when `N ≫ |z|`.
///
/// Reference: Bohren & Huffman §4.5, equation (4.89).
///
/// ## Choosing the starting order
///
/// `start = max(nmax, ⌈|z|⌉) + 25`. The extra 25 orders guarantee the downward recursion has
/// converged; `⌈|z|⌉` guarantees the start really is far above `|z|` (otherwise `D_N ≈ 0` does not
/// hold). Starting orders above 100,000 are rejected before allocation, limiting `|z|` to 99,975
/// and the temporary buffer to 100,001 `Complex` values (1,600,016 bytes).
///
/// # Returns
/// `Some(vec)` (length `nmax + 1`); `None` when `z` is zero or non-finite, `nmax` is zero or above
/// `MAX_MIE_ORDER`, or the required recursion exceeds the work limit.
pub fn logarithmic_derivative_series(z: Complex, nmax: u32) -> Option<Vec<Complex>> {
    if !z.is_finite() || z.norm_sqr() <= 0.0 || nmax == 0 || nmax > MAX_MIE_ORDER {
        return None;
    }
    let n_use = nmax as usize;
    let magnitude_ceil = z.abs().ceil();
    if !magnitude_ceil.is_finite() || magnitude_ceil > MAX_RECURSION_START as f64 {
        return None;
    }
    let argument_start = (magnitude_ceil as usize).checked_add(25)?;
    let order_start = n_use.checked_add(25)?;
    let start = argument_start.max(order_start);
    if start > MAX_RECURSION_START {
        return None;
    }
    let len = start.checked_add(1)?;
    let out_len = n_use.checked_add(1)?;

    let mut d = vec![Complex::ZERO; len];
    // D_start is approximately zero when start is far above |z|.
    for k in (1..=start).rev() {
        let kz = Complex::from_real(k as f64) / z;
        let denom = d[k] + kz;
        if denom.norm_sqr() <= 0.0 {
            return None;
        }
        d[k - 1] = kz - Complex::ONE / denom;
    }
    d.truncate(out_len);
    Some(d)
}

/// Mie scattering coefficient `a_n` (complex).
///
/// Bohren–Huffman equation (4.88), logarithmic-derivative form:
///
/// ```text
///        (D_n(mx)/m + n/x)·psi_n(x) - psi_{n-1}(x)
/// a_n = ─────────────────────────────────────────────
///        (D_n(mx)/m + n/x)·xi_n(x)  - xi_{n-1}(x)
/// ```
///
/// `psi_n(x)` / `xi_n(x)` are the Riccati–Bessel functions of a **real argument** (Miller
/// recursion, see [`riccati_bessel_psi`] / [`riccati_bessel_xi`]), and `D_n(mx)` is the
/// logarithmic derivative of a complex argument (see [`logarithmic_derivative_series`]).
///
/// ## The coefficient is `1/m`, not `m²`
///
/// The original form uses `m²·j_n(mx)`, but `j_n(mx) = psi_n(mx)/(mx)`, so
/// `m²·j_n(mx) = m·psi_n(mx)/x` — after cancelling the `1/x` shared with the denominator only `m`
/// remains, and in the logarithmic-derivative form that is `D_n/m`.
///
/// **Writing `m²` makes the Rayleigh limit 1.52× too large** (for `m = 1.33`).
///
/// # Parameters
/// * `m` relative complex refractive index (particle/medium)
/// * `x` size parameter `πd/λ`
/// * `n` order (`1..=n_max`)
pub fn mie_coefficient_a(m: Complex, x: f64, n: u32) -> Option<Complex> {
    if !m.is_finite() || !x.is_finite() || x <= 0.0 || n == 0 || n > MAX_MIE_ORDER {
        return None;
    }
    let mx = m * Complex::from_real(x);
    if !mx.is_finite() || mx.norm_sqr() <= 0.0 {
        return None;
    }
    let k = n as usize;
    let psi_x = riccati_bessel_psi(x, n)?;
    let xi_x = riccati_bessel_xi(x, n)?;
    let d = logarithmic_derivative_series(mx, n)?;

    let term = d[k] / m + Complex::from_real(n as f64 / x);
    let num = term * Complex::from_real(psi_x[k]) - Complex::from_real(psi_x[k - 1]);
    let den = term * xi_x[k] - xi_x[k - 1];
    if den.norm_sqr() <= 0.0 {
        return None;
    }
    Some(num / den)
}

/// Mie scattering coefficient `b_n` (complex).
///
/// ```text
///        (m·D_n(mx) + n/x)·psi_n(x) - psi_{n-1}(x)
/// b_n = ─────────────────────────────────────────────
///        (m·D_n(mx) + n/x)·xi_n(x)  - xi_{n-1}(x)
/// ```
///
/// The only difference from [`mie_coefficient_a`]: `D_n/m` becomes `m·D_n`.
///
/// **`m` is not simply dropped** — dropping it would make `b_1` leak from `O(x⁵)` to `O(x³)`,
/// showing up as `|b_1|/|a_1| ≈ 0.32` instead of the proper `~x²`.
pub fn mie_coefficient_b(m: Complex, x: f64, n: u32) -> Option<Complex> {
    if !m.is_finite() || !x.is_finite() || x <= 0.0 || n == 0 || n > MAX_MIE_ORDER {
        return None;
    }
    let mx = m * Complex::from_real(x);
    if !mx.is_finite() || mx.norm_sqr() <= 0.0 {
        return None;
    }
    let k = n as usize;
    let psi_x = riccati_bessel_psi(x, n)?;
    let xi_x = riccati_bessel_xi(x, n)?;
    let d = logarithmic_derivative_series(mx, n)?;

    let term = m * d[k] + Complex::from_real(n as f64 / x);
    let num = term * Complex::from_real(psi_x[k]) - Complex::from_real(psi_x[k - 1]);
    let den = term * xi_x[k] - xi_x[k - 1];
    if den.norm_sqr() <= 0.0 {
        return None;
    }
    Some(num / den)
}

/// Compute the Mie coefficients `a_n` / `b_n` for all orders `1..=nmax` in one pass.
///
/// ## Why a batched version is needed
///
/// [`mie_coefficient_a`] / [`mie_coefficient_b`] recompute the whole Miller recursion of
/// `psi_n(x)` / `xi_n(x)` on every call — that is `O(start)` of work. Calling them in a loop
/// `n = 1..=nmax` makes it `O(nmax²)`.
///
/// This function evaluates each of the three series (`psi`, `xi`, `D_n`) **once** and then only does
/// `O(nmax)` assembly. Total complexity `O(nmax)`.
///
/// For `x = 10` (`nmax = 21`) the difference is small; for `x = 1000` (`nmax ≈ 1040`) it is a
/// **1000×** difference — which is the precondition for lifting the old `x > 200` limit.
///
/// # Returns
/// `Some((a, b))`, both `Vec`s of length `nmax + 1`, with index `0` unused (zero-filled).
pub fn mie_coefficients_series(
    m: Complex,
    x: f64,
    nmax: u32,
) -> Option<(Vec<Complex>, Vec<Complex>)> {
    if !m.is_finite() || !x.is_finite() || x <= 0.0 || nmax == 0 || nmax > MAX_MIE_ORDER {
        return None;
    }
    let mx = m * Complex::from_real(x);
    if !mx.is_finite() || mx.norm_sqr() <= 0.0 {
        return None;
    }
    // Evaluate each of the three series once.
    let psi_x = riccati_bessel_psi(x, nmax)?;
    let xi_x = riccati_bessel_xi(x, nmax)?;
    let d = logarithmic_derivative_series(mx, nmax)?;

    let n_use = nmax as usize;
    let mut a = vec![Complex::ZERO; n_use + 1];
    let mut b = vec![Complex::ZERO; n_use + 1];
    for n in 1..=n_use {
        let nx = Complex::from_real(n as f64 / x);
        // a_n: D_n/m + n/x
        let ta = d[n] / m + nx;
        let num_a = ta * Complex::from_real(psi_x[n]) - Complex::from_real(psi_x[n - 1]);
        let den_a = ta * xi_x[n] - xi_x[n - 1];
        if den_a.norm_sqr() <= 0.0 {
            return None;
        }
        a[n] = num_a / den_a;

        // b_n: m·D_n + n/x
        let tb = m * d[n] + nx;
        let num_b = tb * Complex::from_real(psi_x[n]) - Complex::from_real(psi_x[n - 1]);
        let den_b = tb * xi_x[n] - xi_x[n - 1];
        if den_b.norm_sqr() <= 0.0 {
            return None;
        }
        b[n] = num_b / den_b;
    }
    Some((a, b))
}

/// The batched `(Q_ext, Q_sca, Q_abs)`.
///
/// Equivalent to calling [`mie_coefficient_a`] / [`mie_coefficient_b`] one by one, but at
/// `O(nmax)` instead of `O(nmax²)`.
pub fn mie_efficiencies_series(m: Complex, x: f64) -> Option<(f64, f64, f64)> {
    let nmax = mie_max_order(x)?;
    let (a, b) = mie_coefficients_series(m, x, nmax)?;
    let (mut sum_ext, mut sum_sca) = (0.0, 0.0);
    for n in 1..=nmax as usize {
        let w = (2 * n + 1) as f64;
        sum_ext += w * (a[n].re + b[n].re);
        sum_sca += w * (a[n].norm_sqr() + b[n].norm_sqr());
    }
    let factor = 2.0 / (x * x);
    let q_ext = factor * sum_ext;
    let q_sca = factor * sum_sca;
    if !q_ext.is_finite() || !q_sca.is_finite() {
        return None;
    }
    Some((q_ext.max(0.0), q_sca.max(0.0), (q_ext - q_sca).max(0.0)))
}
