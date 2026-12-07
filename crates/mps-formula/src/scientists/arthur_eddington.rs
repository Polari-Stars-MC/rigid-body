//! Arthur Eddington — contribution catalogue and formula implementations.
//!
//! The Eddington luminosity limit (the upper bound on stellar radiation) is the representative formula. It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "arthur_eddington",
    name: "Arthur Eddington",
    birth_year: Some(1882),
    death_year: Some(1944),
    field_id: "astro",
    nationality: "British",
    contribution: "Eddington luminosity, stellar structure",
    key_constants: "L_Edd = 4π G M m_p c / σ_T",
};

/// Formula implementations under this scientist's name.
pub mod formulas {
    use crate::math::finite_positive;

    /// Gravitational constant (m³·kg⁻¹·s⁻²).
    pub const G: f64 = crate::constants::G;
    /// Speed of light (m/s).
    pub const C: f64 = crate::constants::C;
    /// Proton mass (kg). CODATA 2018 via [`crate::constants::M_PROTON`]; this
    /// site used to carry the truncated `1.672 621 9e-27`.
    pub const PROTON_MASS: f64 = crate::constants::M_PROTON;
    /// Thomson cross-section (m²).
    pub const THOMSON_SIGMA: f64 = 6.652_458_7e-29;

    /// Eddington luminosity — the maximum luminosity a body of mass `m` can
    /// radiate while its outer layers remain in hydrostatic equilibrium against
    /// outward radiation pressure:
    ///
    /// ```text
    /// L_Edd = 4π G M m_p c / σ_T
    /// ```
    ///
    /// Electron-scattering special case: `kappa = σ_T/m_p ≈ 0.0398 m²/kg` is
    /// fixed internally and `mass` is in **kg**; the result is in **watts**.
    /// The general opacity-parameterised variants are
    /// `astrophysics::eddington_luminosity(mass, opacity)` and
    /// `high_energy_astro::eddington_limited_luminosity(mass_kg, opacity)`;
    /// this one has no `opacity` argument and cannot represent a non-hydrogen
    /// composition.
    pub fn eddington_luminosity(mass: f64) -> Option<f64> {
        if !finite_positive(mass) {
            return None;
        }
        let l = 4.0 * std::f64::consts::PI * G * mass * PROTON_MASS * C / THOMSON_SIGMA;
        if !l.is_finite() {
            return None;
        }
        Some(l)
    }
}
