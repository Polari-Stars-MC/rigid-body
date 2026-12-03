//! Marie Curie — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "marie_curie",
    name: "Marie Curie",
    birth_year: Some(1867),
    death_year: Some(1934),
    field_id: "nuclear",
    nationality: "Polish/French",
    contribution: "Radioactivity; polonium & radium",
    key_constants: "curie",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    /// Forwarded to [`crate::scientists::enrico_fermi::formulas::specific_activity`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::enrico_fermi::formulas::specific_activity;

    /// Forwarded to [`crate::scientists::enrico_fermi::formulas::gamma_attenuation`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::enrico_fermi::formulas::gamma_attenuation;

    /// Forwarded to [`crate::scientists::enrico_fermi::formulas::half_value_layer`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::enrico_fermi::formulas::half_value_layer;
}
