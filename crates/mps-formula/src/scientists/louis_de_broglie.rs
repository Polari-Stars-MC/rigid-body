//! Louis de Broglie — contribution catalogue and formula implementations.
//!
//! Matter waves (the de Broglie wavelength) are the representative formula. It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "louis_de_broglie",
    name: "Louis de Broglie",
    birth_year: Some(1892),
    death_year: Some(1987),
    field_id: "quantum_mechanics",
    nationality: "French",
    contribution: "Matter waves, de Broglie wavelength",
    key_constants: "λ = h/p",
};

/// Formula implementations under this scientist's name.
pub mod formulas {
    use crate::math::finite_positive;

    /// Planck constant (J·s).
    pub const PLANCK_H: f64 = crate::constants::H_PLANCK;

    /// de Broglie wavelength of a particle with momentum `p`:
    ///
    /// ```text
    /// λ = h / p
    /// ```
    // NOTE: diverges from `scientists/other.rs`: this form takes the momentum
    // directly, the other takes (mass, velocity) and forms p = m·v. Kept as two
    // functions because they are different signatures, not two copies of one
    // expression.
    pub fn de_broglie_wavelength(momentum: f64) -> Option<f64> {
        if !finite_positive(momentum) {
            return None;
        }
        Some(PLANCK_H / momentum)
    }
}
