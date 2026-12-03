//! Astrophysics & Cosmology — first-level discipline record.
//!
//! Aligned with the `scientists` module through `field_id = "astro"`. Pure data plus a
//! `pub use` window for the formulas: this file re-exports every scientist's `formulas::`
//! entry points in this discipline, so `crate::disciplines::astro::*` yields all of its
//! formulas. A name-colliding function keeps the first owner's binding (lexicographic order)
//! and later namesakes are re-exported under the `_<owner>` alias to avoid an E0252 duplicate
//! definition. It does not depend on Rapier / `WorldHandle`.

use super::Discipline;

/// Record of this discipline.
#[allow(dead_code)]
pub const DISCIPLINE: Discipline = Discipline {
    field_id: "astro",
    name_zh: "天体物理与宇宙学",
    name_en: "Astrophysics & Cosmology",
    parent_id: "",
    summary: "Stars, galaxies, the large-scale structure of the universe and its evolution",
    key_symbols: "H0, Ω, Λ",
};

/// Re-export window for the formula functions of every scientist in this discipline (sorted lexicographically).
/// Later owners of a name-colliding function import it under the `_<owner>` alias, avoiding an E0252 duplicate definition.
///
/// It covers the `formulas` modules of the following scientists:
///   - `crate::scientists::johannes_kepler::formulas`
///   - `crate::scientists::pierre_simon_laplace::formulas`
#[allow(unused_imports)]
pub use self::__formulas_reexports::*;

/// Private re-export relay module carrying every `pub use crate::scientists::...`.
/// The public layer is exposed only through the glob on the line above, which isolates the scope of `#[allow(unused_imports)]`.
mod __formulas_reexports {
    pub use crate::scientists::johannes_kepler::formulas::*;
    pub use crate::scientists::pierre_simon_laplace::formulas::einstein_de_sitter_age;
    pub use crate::scientists::pierre_simon_laplace::formulas::einstein_radius;
    pub use crate::scientists::pierre_simon_laplace::formulas::flat_universe_lookback_time;
    pub use crate::scientists::pierre_simon_laplace::formulas::friedmann_hubble_distance;
    pub use crate::scientists::pierre_simon_laplace::formulas::hawking_temperature;
    pub use crate::scientists::pierre_simon_laplace::formulas::hubble_distance;
    pub use crate::scientists::pierre_simon_laplace::formulas::hubble_flow_velocity;
    pub use crate::scientists::pierre_simon_laplace::formulas::hubble_recession_velocity;
    pub use crate::scientists::pierre_simon_laplace::formulas::luminosity_distance_hubble;
}
