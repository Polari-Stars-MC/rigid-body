//! Karl Schwarzschild — contribution catalogue and formula implementations.
//!
//! The Schwarzschild radius (the black-hole event horizon) is the representative formula. It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "karl_schwarzschild",
    name: "Karl Schwarzschild",
    birth_year: Some(1873),
    death_year: Some(1916),
    field_id: "relativity",
    nationality: "German",
    contribution: "Schwarzschild solution, event horizon",
    key_constants: "r_s = 2GM/c²",
};

/// Formula implementations under this scientist's name.
pub mod formulas {
    use crate::math::finite_positive;

    /// Gravitational constant (m³·kg⁻¹·s⁻²).
    pub const G: f64 = crate::constants::G;
    /// Speed of light (m/s).
    pub const C: f64 = crate::constants::C;

    /// Schwarzschild radius of a mass `m` (the radius of its event horizon):
    ///
    /// ```text
    /// r_s = 2 G m / c²
    /// ```
    pub fn schwarzschild_radius(mass: f64) -> Option<f64> {
        if !finite_positive(mass) {
            return None;
        }
        Some(2.0 * G * mass / (C * C))
    }
}
