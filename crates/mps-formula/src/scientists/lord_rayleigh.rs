//! John William Strutt, 3rd Baron Rayleigh — contribution catalogue and formula implementations.
//!
//! Rayleigh scattering, the Rayleigh quotient and the Rayleigh criterion are the representative formulas. It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "lord_rayleigh",
    name: "John William Strutt, 3rd Baron Rayleigh",
    birth_year: Some(1842),
    death_year: Some(1919),
    field_id: "mechanics",
    nationality: "British",
    contribution: "Rayleigh scattering, Rayleigh quotient",
    key_constants: "Rayleigh scattering ∝ 1/λ⁴",
};

/// Formula implementations under this scientist's name.
pub mod formulas {
    use crate::math::finite_positive;

    /// Relative Rayleigh scattering intensity at wavelength `lambda`
    /// normalised to a reference wavelength `lambda_ref`:
    ///
    /// ```text
    /// I(λ) / I(λ_ref) = (λ_ref / λ)^4
    /// ```
    ///
    /// Governs why the sky is blue (shorter wavelengths scatter more).
    pub fn rayleigh_scattering(lambda: f64, lambda_ref: f64) -> Option<f64> {
        if !finite_positive(lambda) || !finite_positive(lambda_ref) {
            return None;
        }
        Some((lambda_ref / lambda).powi(4))
    }

    /// Rayleigh quotient of a symmetric 2×2 matrix `A` w.r.t. vector `x`:
    ///
    /// ```text
    /// λ = (xᵀ A x) / (xᵀ x) = (a11·x1² + 2·a12·x1·x2 + a22·x2²) / (x1² + x2²)
    /// ```
    ///
    /// Equals the eigenvalue for an eigenvector `x`; bounds the spectrum
    /// otherwise. `A` need not be positive definite: the quotient is the
    /// standard variational functional for *any* symmetric matrix, so a
    /// negative-definite `A` — a potential-energy Hessian with negative
    /// curvature everywhere, e.g. a concave landscape — is a legitimate input.
    /// Only finiteness is validated; a negative `a11` or `a22` must not be
    /// rejected.
    pub fn rayleigh_quotient(a11: f64, a12: f64, a22: f64, x1: f64, x2: f64) -> Option<f64> {
        if !a11.is_finite()
            || !a12.is_finite()
            || !a22.is_finite()
            || !x1.is_finite()
            || !x2.is_finite()
        {
            return None;
        }
        let num = a11 * x1 * x1 + 2.0 * a12 * x1 * x2 + a22 * x2 * x2;
        let den = x1 * x1 + x2 * x2;
        if den <= 0.0 {
            return None;
        }
        Some(num / den)
    }
}
