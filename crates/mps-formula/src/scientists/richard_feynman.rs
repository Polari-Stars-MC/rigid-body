//! Richard Feynman — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "richard_feynman",
    name: "Richard Feynman",
    birth_year: Some(1918),
    death_year: Some(1988),
    field_id: "quantum_mechanics",
    nationality: "American",
    contribution: "Path-integral; Feynman diagrams",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    pub const REDUCED_PLANCK: f64 = crate::constants::H_BAR;

    pub use crate::quantum::{
        born_yukawa_cross_section, degenerate_perturbation_2x2, spin_orbit_energy,
        variational_hydrogen_energy, variational_hydrogen_optimal_alpha,
    };
}
