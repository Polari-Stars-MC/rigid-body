//! Joseph Fourier — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "joseph_fourier",
    name: "Joseph Fourier",
    birth_year: Some(1768),
    death_year: Some(1830),
    field_id: "mathphys",
    nationality: "French",
    contribution: "Fourier series; heat conduction equation",
    key_constants: "",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    pub const C: f64 = crate::constants::C;

    pub use crate::thermodynamics::{
        convective_heat_flux, dittus_boelter_nusselt, heat_capacity_rate,
        homogeneous_void_fraction, htc_from_nusselt, lmtd_counter_flow, lmtd_parallel_flow, ntu,
        ntu_epsilon_counter_flow, prandtl_number, quality, view_factor_coaxial_disks,
        view_factor_parallel_rectangles, virial_second_coefficient,
    };
}
