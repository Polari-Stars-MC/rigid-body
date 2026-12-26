//! Nonequilibrium statistical physics: fluctuation relations, escape rates and
//! linear-response transport.
//!
//! The formulas are the work and entropy-production relations of Jarzynski,
//! Crooks and Seifert, plus the elementary Kramers, Einstein and Landauer
//! relations. They are closed-form; no Fokker-Planck or master-equation
//! evolution is integrated here.
//!
//! References:
//! - C. Jarzynski, "Nonequilibrium equality for free energy differences",
//!   Phys. Rev. Lett. 78, 2690 (1997), arXiv:cond-mat/9610209.
//! - G. E. Crooks, "Entropy production fluctuation theorem and the
//!   nonequilibrium work relation for free energy differences",
//!   Phys. Rev. E 60, 2721 (1999), arXiv:cond-mat/9901352.
//! - U. Seifert, "Stochastic thermodynamics, fluctuation theorems and molecular
//!   machines", Rep. Prog. Phys. 75, 126001 (2012).
//! - R. Landauer, IBM J. Res. Dev. 5, 183 (1961).
//! - H. A. Kramers, Physica 7, 284 (1940).

use crate::constants::K_B;

/// Jarzynski free-energy estimate `Delta F = -(1/beta) ln <exp(-beta W)>`.
///
/// `beta` is `1/(k_B T)` in inverse joules; `work` is a non-empty list of work
/// values in joules. The result is `None` for an empty list, a non-positive
/// beta or a non-finite average.
pub fn jarzynski_free_energy(work: &[f64], beta: f64) -> Option<f64> {
    if work.is_empty() || !beta.is_finite() || beta <= 0.0 {
        return None;
    }
    if work.iter().any(|value| !value.is_finite()) {
        return None;
    }
    let mut sum = 0.0;
    for value in work {
        let weight = (-beta * value).exp();
        if !weight.is_finite() {
            return None;
        }
        sum += weight;
    }
    let mean = sum / work.len() as f64;
    if !mean.is_finite() || mean <= 0.0 {
        return None;
    }
    let free_energy = -mean.ln() / beta;
    free_energy.is_finite().then_some(free_energy)
}

/// Crooks log-probability ratio `ln[P_F(W)/P_R(-W)] = beta (W - Delta F)`.
pub fn crooks_log_ratio(work: f64, free_energy_change: f64, beta: f64) -> Option<f64> {
    if !work.is_finite() || !free_energy_change.is_finite() || !beta.is_finite() || beta <= 0.0 {
        return None;
    }
    let value = beta * (work - free_energy_change);
    value.is_finite().then_some(value)
}

/// Crooks probability ratio `P_F(W)/P_R(-W) = exp[beta (W - Delta F)]`.
pub fn crooks_ratio(work: f64, free_energy_change: f64, beta: f64) -> Option<f64> {
    let log_ratio = crooks_log_ratio(work, free_energy_change, beta)?;
    let value = log_ratio.exp();
    value.is_finite().then_some(value)
}

/// Landauer erasure work `W = k_B T ln(2) * bits`.
pub fn landauer_erasure_work(temperature: f64, bits: f64) -> Option<f64> {
    if !temperature.is_finite() || temperature <= 0.0 || !bits.is_finite() || bits < 0.0 {
        return None;
    }
    let value = K_B * temperature * std::f64::consts::LN_2 * bits;
    value.is_finite().then_some(value)
}

/// Kramers escape rate `Gamma = nu exp(-Delta E/(k_B T))`.
pub fn kramers_escape_rate(
    attempt_frequency: f64,
    barrier_energy: f64,
    temperature: f64,
) -> Option<f64> {
    if !attempt_frequency.is_finite()
        || attempt_frequency <= 0.0
        || !barrier_energy.is_finite()
        || barrier_energy < 0.0
        || !temperature.is_finite()
        || temperature <= 0.0
    {
        return None;
    }
    let value = attempt_frequency * (-barrier_energy / (K_B * temperature)).exp();
    value.is_finite().then_some(value)
}

/// Ornstein-Uhlenbeck stationary variance `D/gamma` for
/// `dx = -gamma x dt + sqrt(2 D) dW`.
pub fn ornstein_uhlenbeck_variance(diffusion: f64, damping: f64) -> Option<f64> {
    if !diffusion.is_finite() || diffusion < 0.0 || !damping.is_finite() || damping <= 0.0 {
        return None;
    }
    let value = diffusion / damping;
    value.is_finite().then_some(value)
}

/// Einstein mobility `mu = D/(k_B T)` from the diffusion coefficient.
pub fn einstein_mobility(diffusion: f64, temperature: f64) -> Option<f64> {
    if !diffusion.is_finite() || diffusion < 0.0 || !temperature.is_finite() || temperature <= 0.0 {
        return None;
    }
    let value = diffusion / (K_B * temperature);
    value.is_finite().then_some(value)
}

/// Entropy-production rate `Q (1/T_c - 1/T_h)` for heat `Q` flowing from hot to
/// cold. Both temperatures are positive and the hot bath must be hotter.
pub fn entropy_production_rate(
    heat_flow: f64,
    cold_temperature: f64,
    hot_temperature: f64,
) -> Option<f64> {
    if !heat_flow.is_finite()
        || heat_flow < 0.0
        || !cold_temperature.is_finite()
        || cold_temperature <= 0.0
        || !hot_temperature.is_finite()
        || hot_temperature <= 0.0
        || hot_temperature <= cold_temperature
    {
        return None;
    }
    let value = heat_flow * (1.0 / cold_temperature - 1.0 / hot_temperature);
    value.is_finite().then_some(value)
}

/// Mean work minus the free-energy change: `<W> - Delta F >= 0` by Jarzynski.
pub fn dissipated_work(mean_work: f64, free_energy_change: f64) -> Option<f64> {
    if !mean_work.is_finite() || !free_energy_change.is_finite() {
        return None;
    }
    let value = mean_work - free_energy_change;
    value.is_finite().then_some(value)
}
