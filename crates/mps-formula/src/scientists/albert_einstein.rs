//! Albert Einstein — contribution catalogue and formula implementations.
//!
//! This file collects this scientist's milestone contributions and hosts the formula implementations under their name
//! (migrated from the original `mps-formula` domain modules; the implementations live here, and the domain modules only
//! re-export them with `pub use` so the FFI/ABI is unchanged). It does not touch Rapier / `WorldHandle`.

use super::ScientistRecord;

/// Contribution record of this scientist.
#[allow(dead_code)]
pub const SCIENTIST: ScientistRecord = ScientistRecord {
    id: "albert_einstein",
    name: "Albert Einstein",
    birth_year: Some(1879),
    death_year: Some(1955),
    field_id: "relativity",
    nationality: "German/Swiss/American",
    contribution: "Special & general relativity; E=mc²",
    key_constants: "E=mc²",
};

/// Formulas attributed to this scientist (kept here as `pub use` forwards or as the
/// single implementation when no topical module owns the law yet).
pub mod formulas {

    use crate::error::*;
    use crate::math::*;

    pub const G: f64 = crate::constants::G;
    // Parsecs come from `constants::PARSEC` (the single source, defined as
    // `AU · 648000/π`); a local literal could only drift from it.
    const METRES_PER_MEGAPARSEC: f64 = 1.0e6 * crate::constants::PARSEC;
    pub const SPEED_OF_LIGHT: f64 = crate::constants::C;

    pub use crate::relativity::{
        chirp_mass, cosmological_redshift, einstein_radius, flat_universe_lookback_time,
        gravitational_redshift, gw_frequency_derivative, gw_inspiral_snr, gw_strain_amplitude,
        hawking_temperature, hubble_distance, hubble_recession_velocity, kerr_ergosphere_radius,
        kerr_frame_dragging_frequency, kerr_horizon_radii, kerr_isco,
        lense_thirring_angular_frequency, photon_sphere_radius, redshift_from_wavelengths,
        reissner_nordstrom_horizons, relativistic_aberration, relativistic_doppler_beaming_factor,
        relativistic_doppler_longitudinal, relativistic_doppler_transverse,
        relativistic_energy_from_momentum, relativistic_momentum, schwarzschild_isco,
    };
    /// Schwarzschild effective potential: V_eff = (1 - r_s/r)(1 + L²/r²)
    pub fn schwarzschild_effective_potential(
        r: f64,
        rs: f64,
        angular_momentum: f64,
    ) -> Option<f64> {
        if !r.is_finite()
            || r <= 0.0
            || !rs.is_finite()
            || rs <= 0.0
            || r <= rs
            || !angular_momentum.is_finite()
        {
            return None;
        }
        Some((1.0 - rs / r) * (1.0 + angular_momentum * angular_momentum / (r * r)))
    }

    /// inspiral-time-to-coalescence for a circular binary in the quadrupole
    /// approximation (Peters & Mathews 1963, leading order):
    ///
    /// ```text
    /// t_c = (5/256) · (c⁵ / G³) · (M_c⁵ / f⁵) · (π · f)^(-8/3)
    /// ```
    ///
    /// Simplified (geometric units dropped back to SI): use chirp mass and the
    /// gravitational-wave frequency `f_gw` (twice the orbital frequency) to
    /// compute remaining inspiral time to coalescence.
    ///
    /// Inputs:
    /// - `chirp_mass_kg` — M_c (pulsar-mass-plus-pulsar-mass-derived chirp mass)
    /// - `f_gw_hz`       — current gravitational-wave frequency [Hz]
    ///
    /// Returns seconds until coalescence.  For reference, a 1.4 Msun + 1.4 Msun
    /// binary at f_gw = 100 Hz has t_c ≈ 2.2 s.
    pub fn gw_inspiral_time_to_coalescence(chirp_mass_kg: f64, f_gw_hz: f64) -> Option<f64> {
        const G: f64 = crate::constants::G;
        if !finite_positive(chirp_mass_kg) || !finite_positive(f_gw_hz) {
            set_error(ERR_INVALID_ARGUMENT, "bad GW t_c args");
            return None;
        }
        // t_c = (5/256) · c^5 / (G^(5/3) · π^(8/3) · f_gw^(8/3) · M_c^(5/3))
        // Standard inspiral formula from leading-order quadrupole radiation.
        let f_pow = f_gw_hz.powf(8.0 / 3.0);
        let m_pow = chirp_mass_kg.powf(5.0 / 3.0);
        let numerator = 5.0 / 256.0 * SPEED_OF_LIGHT.powi(5);
        let denominator = G.powf(5.0 / 3.0) * std::f64::consts::PI.powf(8.0 / 3.0) * f_pow * m_pow;
        Some(numerator / denominator)
    }

    /// Relativistic total energy: E = γ·m·c².
    pub use crate::relativity::relativistic_total_energy;

    /// Flat-ΛCDM line-of-sight comoving distance [Mpc] for small redshifts using
    /// the z ≪ 1 Hubble approximation `D_C ≈ c · z / H0`.
    ///
    /// - `hubble_constant` in km/s/Mpc (a.k.a. `H0`; typical 67.4 for Planck18,
    ///   70 for the classical "Hubble Key Project" value, 73 for SH0ES)
    /// - `redshift` dimensionless and ≥ 0
    ///
    /// Returns the comoving distance in Mpc.  Inputs are validated for
    /// finiteness and positivity; failures set `ERR_INVALID_ARGUMENT` and return
    /// `None`.
    pub fn friedmann_hubble_distance(hubble_constant: f64, redshift: f64) -> Option<f64> {
        if !finite_positive(hubble_constant) || !finite(redshift) || redshift < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "bad cosmology arguments");
            return None;
        }
        // Convert H0 from km/s/Mpc → 1/s via dimensional analysis:
        //   H0 [km/s/Mpc] · 1000 [m/km] / (Mpc in metres) = H0 in 1/s.
        let h0_si = hubble_constant * 1000.0 / METRES_PER_MEGAPARSEC;
        // D_C = c · z / H0  (metres) → divide back by METRES_PER_MEGAPARSEC.
        let dist_m = SPEED_OF_LIGHT * redshift / h0_si;
        Some(dist_m / METRES_PER_MEGAPARSEC)
    }

    /// Luminosity distance `D_L = (1 + z) · D_C` under the flat-ΛCDM small-z
    /// approximation.  Useful for converting apparent magnitude to absolute
    /// magnitude at low redshift before the proper cosmological integral is
    /// needed.  Inputs in the same units as [`friedmann_hubble_distance`].
    pub fn luminosity_distance_hubble(hubble_constant: f64, redshift: f64) -> Option<f64> {
        let d_c = friedmann_hubble_distance(hubble_constant, redshift)?;
        Some((1.0 + redshift) * d_c)
    }

    /// Einstein-de Sitter (matter-only flat universe) cosmic age:
    /// `t0 = 2 / (3 · H0)`.
    /// `hubble_constant` in km/s/Mpc; returns age in gigayears (1 Gyr = 1e9 yr).
    pub fn einstein_de_sitter_age(hubble_constant: f64) -> Option<f64> {
        if !finite_positive(hubble_constant) {
            set_error(ERR_INVALID_ARGUMENT, "bad H0 for Einstein-de Sitter age");
            return None;
        }
        let h0_si = hubble_constant * 1000.0 / METRES_PER_MEGAPARSEC;
        let age_s = 2.0 / (3.0 * h0_si);
        Some(age_s / 3.15576e16) // → Gyr (1 Gyr ≈ 3.15576e16 s)
    }

    /// Hubble flow recession velocity `v = H0 · D` for sub-luminal small-distance
    /// regime (`D < c / H0`).  Inputs: `hubble_constant` [km/s/Mpc],
    /// `distance_mpc` [Mpc]; returns `v` [km/s].
    pub fn hubble_flow_velocity(hubble_constant: f64, distance_mpc: f64) -> Option<f64> {
        if !finite_positive(hubble_constant) || !finite(distance_mpc) || distance_mpc < 0.0 {
            set_error(ERR_INVALID_ARGUMENT, "bad Hubble flow args");
            return None;
        }
        Some(hubble_constant * distance_mpc)
    }

    use crate::math::finite_5;

    /// Einstein heat capacity: C_V = 3Nk_B (θ_E/T)² e^{θ_E/T} / (e^{θ_E/T} - 1)²
    ///
    /// `n_atoms` is an **atom count**, so the multiplier is Boltzmann's
    /// constant ([`crate::constants::K_B`]), not the molar gas constant
    /// ([`crate::constants::R_GAS`]): using `R` would report the *molar* heat
    /// capacity under an atom-count name, off by `N_A`. This matches
    /// [`crate::scientists::peter_debye::debye_low_t_heat_capacity`], which
    /// takes the same atom-count argument and the same decision. Multiply the
    /// result by `N_A` if a molar heat capacity is wanted.
    pub fn einstein_heat_capacity(
        temperature: f64,
        einstein_temperature: f64,
        n_atoms: f64,
    ) -> Option<f64> {
        if !finite_5(temperature, einstein_temperature, n_atoms, 0.0, 0.0)
            || temperature <= 0.0
            || einstein_temperature <= 0.0
            || n_atoms <= 0.0
        {
            return None;
        }
        let k_b = crate::constants::K_B;
        let x = einstein_temperature / temperature;
        let ex = x.exp();
        if ex <= 1.0 {
            return None;
        }
        Some(3.0 * n_atoms * k_b * x * x * ex / (ex - 1.0).powi(2))
    }

    const ALBERT_PLANCK_H: f64 = crate::constants::H_PLANCK;

    /// Photoelectric threshold frequency: f₀ = W / h, where W is the work function.
    /// Einstein (1905) — the explanation of the photoelectric effect: a photon's energy must
    /// exceed the metal's work function to eject an electron, and the threshold frequency follows
    /// from W = h·f₀.
    pub fn photoelectric_threshold(work_function: f64) -> Option<f64> {
        if !work_function.is_finite() || work_function <= 0.0 {
            return None;
        }
        Some(work_function / ALBERT_PLANCK_H)
    }

    /// Photoelectric maximum kinetic energy (Einstein): K_max = h·f − W.
    /// Returns 0 when the photon energy is below the work function (no emission).
    pub fn photoelectric_max_kinetic(frequency: f64, work_function: f64) -> Option<f64> {
        if !frequency.is_finite()
            || frequency < 0.0
            || !work_function.is_finite()
            || work_function < 0.0
        {
            return None;
        }
        let k = ALBERT_PLANCK_H * frequency - work_function;
        Some(k.max(0.0))
    }
}
