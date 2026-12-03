//! Relativity — first-level discipline record.
//!
//! Aligned with the `scientists` module through `field_id = "relativity"`. Pure data plus a
//! `pub use` window for the formulas: this file re-exports every scientist's `formulas::`
//! entry points in this discipline, so `crate::disciplines::relativity::*` yields all of its
//! formulas. A name-colliding function keeps the first owner's binding (lexicographic order)
//! and later namesakes are re-exported under the `_<owner>` alias to avoid an E0252 duplicate
//! definition. It does not depend on Rapier / `WorldHandle`.

use super::Discipline;

/// Record of this discipline.
#[allow(dead_code)]
pub const DISCIPLINE: Discipline = Discipline {
    field_id: "relativity",
    name_zh: "相对论",
    name_en: "Relativity",
    parent_id: "",
    summary: "Spacetime and gravitational theory at high speeds and in strong gravitational fields",
    key_symbols: "γ, gμν, geodesic",
};

/// Re-export window for the formula functions of every scientist in this discipline (sorted lexicographically).
/// Later owners of a name-colliding function import it under the `_<owner>` alias, avoiding an E0252 duplicate definition.
///
/// It covers the `formulas` modules of the following scientists:
///   - `crate::scientists::albert_einstein::formulas`
#[allow(unused_imports)]
pub use self::__formulas_reexports::*;

/// Private re-export relay module carrying every `pub use crate::scientists::...`.
/// The public layer is exposed only through the glob on the line above, which isolates the scope of `#[allow(unused_imports)]`.
mod __formulas_reexports {
    pub use crate::scientists::albert_einstein::formulas::*;
}
