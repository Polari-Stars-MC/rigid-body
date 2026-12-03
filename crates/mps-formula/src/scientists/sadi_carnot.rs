//! Sadi Carnot — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "sadi_carnot",
    name: "Sadi Carnot",
    birth_year: Some(1796),
    death_year: Some(1832),
    field_id: "statistical",
    nationality: "French",
    contribution: "Carnot cycle; heat-engine efficiency limit",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    /// Forwarded to [`crate::scientists::ludwig_boltzmann::formulas::carnot_efficiency`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::ludwig_boltzmann::formulas::carnot_efficiency;

    /// Forwarded to [`crate::scientists::ludwig_boltzmann::formulas::otto_efficiency`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::ludwig_boltzmann::formulas::otto_efficiency;

    /// Forwarded to [`crate::scientists::ludwig_boltzmann::formulas::diesel_efficiency`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::ludwig_boltzmann::formulas::diesel_efficiency;

    /// Forwarded to [`crate::scientists::ludwig_boltzmann::formulas::brayton_efficiency`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::ludwig_boltzmann::formulas::brayton_efficiency;

    /// Forwarded to [`crate::scientists::ludwig_boltzmann::formulas::carnot_refrigeration_cop`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::ludwig_boltzmann::formulas::carnot_refrigeration_cop;

    /// Forwarded to [`crate::scientists::ludwig_boltzmann::formulas::heat_pump_cop`].
    ///
    /// The copy previously kept here was byte-identical, so the two could only
    /// drift apart.
    pub use crate::scientists::ludwig_boltzmann::formulas::heat_pump_cop;
}
