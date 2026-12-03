//! Formulas shared across scientists.
//!
//! Some formulas were derived independently by several scientists (or are common physical laws
//! used by many), so there is no reason to write the same implementation in each scientist's file.
//! This module collects such "shared formulas" in one place, and each scientist file refers to them
//! through `pub use crate::scientists::other::formulas::*;` (or a named `pub use`), avoiding
//! duplicate definitions and E0252 conflicts.
//!
//! Pure functions; no dependency on Rapier / `WorldHandle`.

/// Planck constant h = 6.62607015e-34 J·s (2019 SI exact value).
pub const PLANCK: f64 = crate::constants::H_PLANCK;

/// The collection of formulas shared across scientists.
pub mod formulas {
    use super::PLANCK;

    /// de Broglie wavelength (matter waves): λ = h / (m·v).
    ///
    /// Proposed by de Broglie (1924), it is the central relation of wave-particle duality, shared
    /// by Schrödinger, Dirac and several other founders of quantum mechanics, hence its place in
    /// this shared module.
    /// `mass` and `velocity` must be finite and positive.
    // NOTE: diverges from `scientists/louis_de_broglie.rs`: that form takes the
    // momentum directly; this one takes (mass, velocity). Kept as two functions
    // because they are different signatures.
    pub fn de_broglie_wavelength(mass: f64, velocity: f64) -> Option<f64> {
        if !mass.is_finite() || mass <= 0.0 || !velocity.is_finite() || velocity <= 0.0 {
            return None;
        }
        Some(PLANCK / (mass * velocity))
    }
}
