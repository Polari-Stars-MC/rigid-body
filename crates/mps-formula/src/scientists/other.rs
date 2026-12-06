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

    pub use crate::quantum::de_broglie_wavelength;
}
