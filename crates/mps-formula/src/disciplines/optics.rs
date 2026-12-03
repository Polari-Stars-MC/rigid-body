//! Optics — first-level discipline record.
//!
//! Aligned with the `scientists` module through `field_id = "optics"`. Pure data; it does not
//! depend on Rapier / `WorldHandle`.

use super::Discipline;

/// Record of this discipline.
#[allow(dead_code)]
pub const DISCIPLINE: Discipline = Discipline {
    field_id: "optics",
    name_zh: "光学",
    name_en: "Optics",
    parent_id: "",
    summary: "The propagation, interference, diffraction and wavefront control of light",
    key_symbols: "λ, n, f-number",
};
