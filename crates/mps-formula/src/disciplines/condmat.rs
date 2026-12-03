//! Condensed Matter Physics — first-level discipline record.
//!
//! Aligned with the `scientists` module through `field_id = "condmat"`. Pure data plus a
//! `pub use` window for the formulas: this file re-exports every scientist's `formulas::`
//! entry points in this discipline, so `crate::disciplines::condmat::*` yields all of its
//! formulas. A name-colliding function keeps the first owner's binding (lexicographic order)
//! and later namesakes are re-exported under the `_<owner>` alias to avoid an E0252 duplicate
//! definition. It does not depend on Rapier / `WorldHandle`.

use super::Discipline;

/// Record of this discipline.
#[allow(dead_code)]
pub const DISCIPLINE: Discipline = Discipline {
    field_id: "condmat",
    name_zh: "凝聚态物理",
    name_en: "Condensed Matter Physics",
    parent_id: "",
    summary: "Collective behaviour in solids and liquids, superconductivity and superfluidity",
    key_symbols: "Tc, lattice",
};

/// Re-export window for the formula functions of every scientist in this discipline (sorted lexicographically).
/// Later owners of a name-colliding function import it under the `_<owner>` alias, avoiding an E0252 duplicate definition.
///
/// It covers the `formulas` modules of the following scientists:
///   - `crate::scientists::lev_landau::formulas`
#[allow(unused_imports)]
pub use self::__formulas_reexports::*;

/// Private re-export relay module carrying every `pub use crate::scientists::...`.
/// The public layer is exposed only through the glob on the line above, which isolates the scope of `#[allow(unused_imports)]`.
mod __formulas_reexports {
    pub use crate::scientists::lev_landau::formulas::*;
}
