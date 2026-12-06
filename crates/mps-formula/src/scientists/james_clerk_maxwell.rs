//! James Clerk Maxwell — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "james_clerk_maxwell",
    name: "James Clerk Maxwell",
    birth_year: Some(1831),
    death_year: Some(1879),
    field_id: "electromagnetism",
    nationality: "British",
    contribution: "Maxwell's equations; EM wave & circuit theory",
    key_constants: "c",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {
    use crate::ffi::*;
    pub const G: f64 = crate::constants::G;
    const PI: f64 = std::f64::consts::PI;
    fn finite_6(v: &[f64; 6]) -> bool {
        v.iter().all(|x| x.is_finite())
    }

    /// Biot-Savart law: dB = (mu0/4pi) * I * dl x r_hat / r^2
    /// Returns the magnetic field contribution at `point` from a current element.
    pub fn biot_savart_element(
        current: f64,
        dl: Vec3,
        position: Vec3,
        point: Vec3,
    ) -> Option<Vec3> {
        let mu0 = crate::constants::MU_0;
        if !vec3_finite(dl) || !vec3_finite(position) || !vec3_finite(point) || !current.is_finite()
        {
            return None;
        }
        let r_vec = vec3_to_rapier(point) - vec3_to_rapier(position);
        let r = r_vec.length();
        if r < 1.0e-12 {
            return None;
        }
        let r_hat = r_vec / r;
        let cross = vec3_to_rapier(dl).cross(r_hat);
        let factor = mu0 * current / (4.0 * PI * r * r);
        Some(vec3_from_rapier(cross * factor))
    }

    /// Biot-Savart law for a finite straight wire segment.
    /// Returns B at `point` from wire from `p1` to `p2` carrying current.
    pub fn biot_savart_wire_segment(current: f64, p1: Vec3, p2: Vec3, point: Vec3) -> Option<Vec3> {
        let mu0 = crate::constants::MU_0;
        if !finite_6(&[current, p1.x, p1.y, p1.z, p2.x, p2.y]) || !vec3_finite(point) {
            return None;
        }
        let a = vec3_to_rapier(p1);
        let b = vec3_to_rapier(p2);
        let p = vec3_to_rapier(point);
        let l = b - a;
        let l_len = l.length();
        if l_len < 1.0e-12 {
            return None;
        }
        let r1 = p - a;
        let r2 = p - b;
        let r1_len = r1.length();
        let r2_len = r2.length();
        if r1_len < 1.0e-12 || r2_len < 1.0e-12 {
            return None;
        }
        let l_hat = l / l_len;
        let sin_theta1 = l_hat.cross(r1 / r1_len).length();
        let sin_theta2 = l_hat.cross(r2 / r2_len).length();
        let direction = l_hat.cross(r1 / r1_len).try_normalize()?;
        let factor = mu0 * current / (4.0 * PI);
        let term = (1.0 / r1_len + 1.0 / r2_len) * (sin_theta1 + sin_theta2) / 2.0;
        Some(vec3_from_rapier(direction * factor * term))
    }

    pub use crate::electromagnetism::{
        coaxial_cutoff_frequency, coaxial_impedance, effective_aperture, far_field_distance,
        faraday_rotation, friis_power_received, intrinsic_impedance, phase_velocity,
        poynting_magnitude_plane_wave, poynting_vector, quarter_wave_transformer,
        rayleigh_scattering_cross_section, return_loss, skin_depth,
        transmission_line_input_impedance, vacuum_wavelength, vswr, wave_frequency,
        wavelength_in_medium,
    };
    /// Radiation resistance of a short dipole: R_r = 80π² (L/λ)²
    pub fn dipole_radiation_resistance(dipole_length: f64, wavelength: f64) -> Option<f64> {
        if !dipole_length.is_finite()
            || !wavelength.is_finite()
            || dipole_length < 0.0
            || wavelength <= 0.0
        {
            return None;
        }
        Some(
            80.0 * std::f64::consts::PI
                * std::f64::consts::PI
                * (dipole_length / wavelength).powi(2),
        )
    }

    /// Half-wave dipole directivity: D = 1.64
    pub fn half_wave_dipole_directivity() -> f64 {
        1.64
    }

    /// Reflection coefficient: Γ = (Z_L - Z_0) / (Z_L + Z_0)
    pub fn reflection_coefficient(
        load_impedance: f64,
        characteristic_impedance: f64,
    ) -> Option<f64> {
        if !load_impedance.is_finite()
            || !characteristic_impedance.is_finite()
            || characteristic_impedance <= 0.0
        {
            return None;
        }
        let gamma = (load_impedance - characteristic_impedance)
            / (load_impedance + characteristic_impedance);
        Some(gamma)
    }

    // ----- Maxwell's own core contributions to electromagnetism -----

    /// Vacuum permeability and permittivity (SI): μ0 = 4π·10⁻⁷ H/m, ε0 = 1/(μ0·c²).
    const MU0: f64 = crate::constants::MU_0;
    const EPSILON0: f64 = 1.0 / (MU0 * SPEED_OF_LIGHT * SPEED_OF_LIGHT);
    const SPEED_OF_LIGHT: f64 = crate::constants::C;

    /// Maxwell's derivation of the vacuum speed of light from μ0 and ε0:
    /// `c = 1 / √(μ0·ε0)`.
    ///
    /// This is the result that revealed light to be an electromagnetic wave.
    #[allow(dead_code)]
    pub fn maxwell_speed_of_light() -> f64 {
        (MU0 * EPSILON0).sqrt().recip()
    }

    /// Displacement current density (Maxwell's key addition to Ampère's law):
    /// `J_d = ε0 · ∂E/∂t`.
    ///
    /// `d_e_dt` is the time derivative of the electric field magnitude.
    /// Returns `None` for non-finite input.
    pub fn displacement_current_density(d_e_dt: f64) -> Option<f64> {
        if !d_e_dt.is_finite() {
            return None;
        }
        Some(EPSILON0 * d_e_dt)
    }

    /// Gauss's law for electricity (integral form): the electric flux through a
    /// closed surface equals the enclosed charge divided by ε0, `Φ_E = Q / ε0`.
    ///
    /// The sign of the flux follows the sign of `charge` (a negative enclosed
    /// charge gives a negative, inward flux) and a zero charge gives zero flux.
    /// Returns `None` only for non-finite input.
    //
    // NOTE: diverges from `scientists/carl_friedrich_gauss.rs`: this form
    // hard-codes ε₀ while the Gauss copy takes it as a parameter. Both accept
    // either sign of `charge` — the `charge <= 0.0` rejection that used to live
    // here made the sign half of Gauss's law unrepresentable, and was fixed.
    pub fn gauss_law_electric_flux(charge: f64) -> Option<f64> {
        if !charge.is_finite() {
            return None;
        }
        Some(charge / EPSILON0)
    }

    /// Ampère–Maxwell law (corrected form): the circulation of `B` around a loop
    /// equals `μ0·(I_enclosed + ε0·dΦE/dt)`. This function returns the
    /// displacement-current term `μ0·ε0·d_phi_e_dt` for a given electric-flux
    /// rate of change.
    pub fn ampere_maxwell_displacement_term(d_phi_e_dt: f64) -> Option<f64> {
        if !d_phi_e_dt.is_finite() {
            return None;
        }
        Some(MU0 * EPSILON0 * d_phi_e_dt)
    }

    /// Energy density of an electromagnetic wave: `u = ½·(ε0·E² + B²/μ0)`.
    ///
    /// `e_field` and `b_field` are the magnitudes of the electric and magnetic
    /// field. Returns `None` for non-finite input.
    pub fn em_wave_energy_density(e_field: f64, b_field: f64) -> Option<f64> {
        if !e_field.is_finite() || !b_field.is_finite() {
            return None;
        }
        Some(0.5 * (EPSILON0 * e_field * e_field + b_field * b_field / MU0))
    }
}
