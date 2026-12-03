//! Pierre-Simon Laplace — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "pierre_simon_laplace",
    name: "Pierre-Simon Laplace",
    birth_year: Some(1749),
    death_year: Some(1827),
    field_id: "astro",
    nationality: "French",
    contribution: "Celestial mechanics; Laplace eq & transform",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    pub const G: f64 = crate::constants::G;
    pub const SPEED_OF_LIGHT: f64 = crate::constants::C;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::einstein_radius`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::einstein_radius;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::hawking_temperature`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::hawking_temperature;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::hubble_recession_velocity`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::hubble_recession_velocity;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::hubble_distance`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::hubble_distance;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::flat_universe_lookback_time`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::flat_universe_lookback_time;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::friedmann_hubble_distance`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::friedmann_hubble_distance;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::luminosity_distance_hubble`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::luminosity_distance_hubble;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::einstein_de_sitter_age`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::einstein_de_sitter_age;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::hubble_flow_velocity`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::hubble_flow_velocity;
}
