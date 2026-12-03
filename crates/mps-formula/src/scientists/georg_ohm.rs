//! Georg Ohm — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "georg_ohm",
    name: "Georg Ohm",
    birth_year: Some(1789),
    death_year: Some(1854),
    field_id: "electromagnetism",
    nationality: "German",
    contribution: "Ohm's law; electrical resistance",
    key_constants: "Ω",
};

/// Formula implementations under this scientist's name (migrated from the domain modules).
pub mod formulas {
    use crate::math::*;

    /// Ohm's law solved for voltage: `V = I · R`.
    #[allow(dead_code)]
    pub fn ohms_law_voltage(current: f64, resistance: f64) -> Option<f64> {
        if !current.is_finite() || !finite_non_negative(resistance) {
            return None;
        }
        Some(current * resistance)
    }

    /// Electrical conductance: `G = 1 / R` (Siemens).
    #[allow(dead_code)]
    pub fn electrical_conductance(resistance: f64) -> Option<f64> {
        if !finite_positive(resistance) {
            return None;
        }
        Some(1.0 / resistance)
    }

    /// Electrical power via Ohm's law: `P = V · I = I² · R`.
    #[allow(dead_code)]
    pub fn ohms_law_power(current: f64, resistance: f64) -> Option<f64> {
        if !finite_non_negative(current) || !finite_non_negative(resistance) {
            return None;
        }
        Some(current * current * resistance)
    }

    /// Voltage divider output across `R2` from a series `R1+R2` driven by
    /// `V_in`: `V_out = V_in · R2 / (R1 + R2)`.
    #[allow(dead_code)]
    pub fn voltage_divider(input_voltage: f64, resistance1: f64, resistance2: f64) -> Option<f64> {
        if !input_voltage.is_finite()
            || !finite_non_negative(resistance1)
            || !finite_non_negative(resistance2)
            || (resistance1 + resistance2) <= 0.0
        {
            return None;
        }
        Some(input_voltage * resistance2 / (resistance1 + resistance2))
    }
}
