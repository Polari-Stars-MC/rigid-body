//! Public discipline catalogue module (grouped by first-level discipline).
//!
//! This module collects the physics / applied-mathematics first-level disciplines covered by the
//! `mps-formula` formula library, aligned with the `scientists` module through `field_id`. Each
//! discipline has one sub-file `disciplines/<id>.rs` holding that discipline's `DISCIPLINE`
//! constant. It is a pure data module that only exposes read-only accessors, does not depend on
//! Rapier or `WorldHandle`, and is re-exported through `mps-core` for Java/JNI callers.

/// A first-level discipline record.
#[derive(Clone, Copy, Debug)]
pub struct Discipline {
    /// Stable identifier (lowercase, e.g. `"quantum_mechanics"`).
    pub field_id: &'static str,
    /// Chinese name of the discipline (e.g. the Chinese for "quantum mechanics").
    pub name_zh: &'static str,
    /// English name of the discipline (e.g. `"Quantum Mechanics"`).
    pub name_en: &'static str,
    /// Parent discipline `field_id` (empty for a top-level discipline).
    pub parent_id: &'static str,
    /// One-sentence summary.
    pub summary: &'static str,
    /// Representative constants / formulas (empty string when there are none).
    pub key_symbols: &'static str,
}

/// The `Discipline` constant of each discipline (re-exported as
/// `DISCIPLINE_<FIELD_ID Upper>` in `field_id` lexicographic order).
pub use self::astro::DISCIPLINE as DISCIPLINE_ASTRO;
pub use self::condmat::DISCIPLINE as DISCIPLINE_CONDMAT;
pub use self::electromagnetism::DISCIPLINE as DISCIPLINE_ELECTROMAGNETISM;
pub use self::fluid::DISCIPLINE as DISCIPLINE_FLUID;
pub use self::mathphys::DISCIPLINE as DISCIPLINE_MATHPHYS;
pub use self::mechanics::DISCIPLINE as DISCIPLINE_MECHANICS;
pub use self::nuclear::DISCIPLINE as DISCIPLINE_NUCLEAR;
pub use self::optics::DISCIPLINE as DISCIPLINE_OPTICS;
pub use self::quantum_mechanics::DISCIPLINE as DISCIPLINE_QUANTUM_MECHANICS;
pub use self::relativity::DISCIPLINE as DISCIPLINE_RELATIVITY;
pub use self::statistical::DISCIPLINE as DISCIPLINE_STATISTICAL;

/// The sub-module of each discipline (one `.rs` file per discipline).
#[path = "astro.rs"]
pub mod astro;
#[path = "condmat.rs"]
pub mod condmat;
#[path = "electromagnetism.rs"]
pub mod electromagnetism;
#[path = "fluid.rs"]
pub mod fluid;
#[path = "mathphys.rs"]
pub mod mathphys;
#[path = "mechanics.rs"]
pub mod mechanics;
#[path = "nuclear.rs"]
pub mod nuclear;
#[path = "optics.rs"]
pub mod optics;
#[path = "quantum_mechanics.rs"]
pub mod quantum_mechanics;
#[path = "relativity.rs"]
pub mod relativity;
#[path = "statistical.rs"]
pub mod statistical;

/// The included discipline records (ordered lexicographically by `field_id`).
pub static DISCIPLINES: &[Discipline] = &[
    self::astro::DISCIPLINE,
    self::condmat::DISCIPLINE,
    self::electromagnetism::DISCIPLINE,
    self::fluid::DISCIPLINE,
    self::mathphys::DISCIPLINE,
    self::mechanics::DISCIPLINE,
    self::nuclear::DISCIPLINE,
    self::optics::DISCIPLINE,
    self::quantum_mechanics::DISCIPLINE,
    self::relativity::DISCIPLINE,
    self::statistical::DISCIPLINE,
];

/// Number of top-level disciplines (all of which have `parent_id == ""`).
pub fn discipline_count() -> usize {
    DISCIPLINES.len()
}

/// Look up one discipline exactly by `field_id`. Returns `None` when `field_id` is empty or unknown.
///
/// Pure function: it never touches the thread-local error slot; failure is expressed only by `None` (the domain.rs policy).
pub fn discipline_by_id(field_id: &str) -> Option<&'static Discipline> {
    if field_id.is_empty() {
        return None;
    }
    DISCIPLINES.iter().find(|d| d.field_id == field_id)
}
