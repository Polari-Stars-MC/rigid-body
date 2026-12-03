//! Henri Poincaré — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "henri_poincare",
    name: "Henri Poincaré",
    birth_year: Some(1854),
    death_year: Some(1912),
    field_id: "mathphys",
    nationality: "French",
    contribution: "Foundations of chaos theory; relativity precursor",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    pub const SPEED_OF_LIGHT: f64 = crate::constants::C;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::relativistic_doppler_longitudinal`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::relativistic_doppler_longitudinal;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::relativistic_doppler_transverse`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::relativistic_doppler_transverse;

    /// Relativistic total energy: E = γ·m·c².
    pub use crate::relativity::relativistic_total_energy;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::relativistic_momentum`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::relativistic_momentum;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::relativistic_energy_from_momentum`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::relativistic_energy_from_momentum;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::relativistic_aberration`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::relativistic_aberration;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::relativistic_doppler_beaming_factor`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::relativistic_doppler_beaming_factor;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::gravitational_redshift`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::gravitational_redshift;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::cosmological_redshift`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::cosmological_redshift;

    /// Forwarded to [`crate::scientists::albert_einstein::formulas::redshift_from_wavelengths`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::albert_einstein::formulas::redshift_from_wavelengths;
}
