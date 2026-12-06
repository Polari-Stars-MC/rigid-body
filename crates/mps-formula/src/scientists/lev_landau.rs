//! Lev Landau — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "lev_landau",
    name: "Lev Landau",
    birth_year: Some(1908),
    death_year: Some(1968),
    field_id: "condmat",
    nationality: "Soviet",
    contribution: "Superfluidity; Landau damping; phase transitions",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    use crate::math::finite_4;

    pub use crate::plasma::{
        gyrofrequency, landau_damping_rate, larmor_radius, mhd_wave_speeds, mirror_loss_cone_angle,
        mirror_ratio, plasma_beta,
    };
    /// Tokamak safety factor (cylindrical approximation): q = (r·B_t) / (R·B_p)
    pub fn safety_factor(
        minor_radius: f64,
        toroidal_field: f64,
        major_radius: f64,
        poloidal_field: f64,
    ) -> Option<f64> {
        if !finite_4(minor_radius, toroidal_field, major_radius, poloidal_field)
            || minor_radius <= 0.0
            || toroidal_field <= 0.0
            || major_radius <= 0.0
            || poloidal_field <= 0.0
        {
            return None;
        }
        Some(minor_radius * toroidal_field / (major_radius * poloidal_field))
    }
}
