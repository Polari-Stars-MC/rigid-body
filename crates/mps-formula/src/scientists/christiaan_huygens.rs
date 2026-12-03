//! Christiaan Huygens — contribution catalogue and formula implementations.
//!
//! Huygens' principle (building a wavefront from secondary wavelets) is the representative formula. It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "christiaan_huygens",
    name: "Christiaan Huygens",
    birth_year: Some(1629),
    death_year: Some(1695),
    field_id: "optics",
    nationality: "Dutch",
    contribution: "Huygens' principle, wavefront construction",
    key_constants: "Huygens secondary wavelet",
};

/// Formula implementations under this scientist's name.
pub mod formulas {
    use crate::math::finite_non_negative;

    /// Radius of a Huygens secondary-wavelet envelope after time `t`:
    ///
    /// ```text
    /// r = wave_speed * t
    /// ```
    ///
    /// Every point on a wavefront acts as a source of spherical secondary
    /// wavelets; their common tangent reconstructs the advanced wavefront.
    pub fn huygens_wavelet_radius(wave_speed: f64, time: f64) -> Option<f64> {
        if !finite_non_negative(wave_speed) || !finite_non_negative(time) {
            return None;
        }
        Some(wave_speed * time)
    }

    /// Advance a planar wavefront by distance `advance` given the propagation
    /// speed `wave_speed` and elapsed `time` (consistency check:
    /// `advance == wave_speed * time`):
    ///
    /// ```text
    /// advance = wave_speed * time
    /// ```
    pub fn huygens_wavefront_advance(wave_speed: f64, time: f64) -> Option<f64> {
        if !finite_non_negative(wave_speed) || !finite_non_negative(time) {
            return None;
        }
        Some(wave_speed * time)
    }
}
