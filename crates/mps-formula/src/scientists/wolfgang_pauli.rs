//! Wolfgang Pauli — catalogue record and the formulas attributed to him.
//!
//! The spin matrices live in [`crate::quantum`]; this file keeps only the
//! [`ScientistRecord`] metadata plus `pub use` forwards, so the documented path
//! `mps_formula::scientists::wolfgang_pauli::formulas::pauli_sigma_x` stays valid
//! without a second, drifting implementation.

use super::ScientistRecord;

/// Catalogue record for this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "wolfgang_pauli",
    name: "Wolfgang Pauli",
    birth_year: Some(1900),
    death_year: Some(1958),
    field_id: "quantum_mechanics",
    nationality: "Austrian/Swiss",
    contribution: "Pauli exclusion; spin matrices",
    key_constants: "",
};

/// Formulas attributed to this scientist.
pub mod formulas {
    /// Pauli `σ_x` acting on a two-spinor — see [`crate::quantum::pauli_sigma_x`].
    ///
    /// The copy that lived here ignored its argument and returned the matrix
    /// itself (`((0, 1), (1, 0))`) instead of the matrix-vector product.
    pub use crate::quantum::pauli_sigma_x;

    /// Pauli `σ_y` acting on a two-spinor — see [`crate::quantum::pauli_sigma_y`].
    pub use crate::quantum::pauli_sigma_y;

    /// Pauli `σ_z` acting on a two-spinor — see [`crate::quantum::pauli_sigma_z`].
    pub use crate::quantum::pauli_sigma_z;

    /// Spin expectation value — see [`crate::quantum::spin_expectation`].
    pub use crate::quantum::spin_expectation;
}
