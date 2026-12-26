//! Cell mechanics, cell motility and cell-cycle kinematics.
//!
//! The formulas are the standard reduced models used in single-cell
//! experiments: cortical tension, micropipette aspiration, Hertz indentation,
//! power-law rheology, persistent random walks and exponential population
//! growth. They are closed-form; no cytoskeletal network or cell-shape solver
//! is integrated here.
//!
//! References:
//! - D. A. Fletcher and R. D. Mullins, "Cell mechanics and the cytoskeleton",
//!   Nature 463, 485 (2010), doi:10.1038/nature08908.
//! - R. M. Hochmuth, "Micropipette aspiration of living cells",
//!   J. Biomech. 33, 15 (2000), doi:10.1016/S0021-9290(99)00175-X.
//! - B. Fabry et al., "Scaling the microrheology of living cells",
//!   Phys. Rev. Lett. 87, 148102 (2001), doi:10.1103/PhysRevLett.87.148102.
//! - D. Selmeczi et al., "Cell motility as persistent random motion: theories
//!   from experiments", Biophys. J. 89, 4056 (2005).
//! - H. Hertz, J. Reine Angew. Math. 92, 156 (1882).

use std::f64::consts::{LN_2, PI};

/// Laplace pressure of a spherical membrane, `Delta P = 2 T / R`.
pub fn laplace_spherical_pressure(tension: f64, radius: f64) -> Option<f64> {
    if !tension.is_finite() || tension < 0.0 || !radius.is_finite() || radius <= 0.0 {
        return None;
    }
    let value = 2.0 * tension / radius;
    value.is_finite().then_some(value)
}

/// Cortical tension of a spherical cell from its excess pressure, `T = P R / 2`.
pub fn spherical_cortical_tension(pressure: f64, radius: f64) -> Option<f64> {
    if !pressure.is_finite() || pressure < 0.0 || !radius.is_finite() || radius <= 0.0 {
        return None;
    }
    let value = 0.5 * pressure * radius;
    value.is_finite().then_some(value)
}

/// Cortical tension from a micropipette aspiration pressure.
///
/// Two spherical caps give `Delta P = 2 T (1/R_p - 1/R_c)`, so
/// `T = Delta P / [2 (1/R_p - 1/R_c)]` for `R_p < R_c`.
pub fn micropipette_cortical_tension(
    pressure: f64,
    pipette_radius: f64,
    cell_radius: f64,
) -> Option<f64> {
    if !pressure.is_finite()
        || pressure < 0.0
        || !pipette_radius.is_finite()
        || pipette_radius <= 0.0
        || !cell_radius.is_finite()
        || cell_radius <= pipette_radius
    {
        return None;
    }
    let value = pressure / (2.0 * (1.0 / pipette_radius - 1.0 / cell_radius));
    value.is_finite().then_some(value)
}

/// Reduced Hertz modulus `E* = E / (1 - nu^2)`.
pub fn reduced_modulus(young_modulus: f64, poisson_ratio: f64) -> Option<f64> {
    if !young_modulus.is_finite()
        || young_modulus <= 0.0
        || !poisson_ratio.is_finite()
        || poisson_ratio.abs() >= 1.0
    {
        return None;
    }
    let denominator = 1.0 - poisson_ratio * poisson_ratio;
    let value = young_modulus / denominator;
    value.is_finite().then_some(value)
}

/// Hertz contact force `F = (4/3) E* sqrt(R) delta^(3/2)`.
pub fn hertz_contact_force(reduced_modulus: f64, radius: f64, indentation: f64) -> Option<f64> {
    if !reduced_modulus.is_finite()
        || reduced_modulus <= 0.0
        || !radius.is_finite()
        || radius <= 0.0
        || !indentation.is_finite()
        || indentation < 0.0
    {
        return None;
    }
    let value = (4.0 / 3.0) * reduced_modulus * radius.sqrt() * indentation.powf(1.5);
    value.is_finite().then_some(value)
}

/// Power-law storage modulus `G' = G0 (omega/omega0)^alpha cos(pi alpha/2)`.
///
/// The complex modulus is `G*(omega) = G0 (i omega/omega0)^alpha`, with
/// `0 < alpha <= 1`.
pub fn power_law_storage_modulus(
    plateau_modulus: f64,
    exponent: f64,
    angular_frequency: f64,
    reference_frequency: f64,
) -> Option<f64> {
    if !plateau_modulus.is_finite()
        || plateau_modulus < 0.0
        || !exponent.is_finite()
        || exponent <= 0.0
        || exponent > 1.0
        || !angular_frequency.is_finite()
        || angular_frequency <= 0.0
        || !reference_frequency.is_finite()
        || reference_frequency <= 0.0
    {
        return None;
    }
    let value = plateau_modulus
        * (angular_frequency / reference_frequency).powf(exponent)
        * (0.5 * PI * exponent).cos();
    value.is_finite().then_some(value)
}

/// Power-law loss modulus `G'' = G0 (omega/omega0)^alpha sin(pi alpha/2)`.
pub fn power_law_loss_modulus(
    plateau_modulus: f64,
    exponent: f64,
    angular_frequency: f64,
    reference_frequency: f64,
) -> Option<f64> {
    if !plateau_modulus.is_finite()
        || plateau_modulus < 0.0
        || !exponent.is_finite()
        || exponent <= 0.0
        || exponent > 1.0
        || !angular_frequency.is_finite()
        || angular_frequency <= 0.0
        || !reference_frequency.is_finite()
        || reference_frequency <= 0.0
    {
        return None;
    }
    let value = plateau_modulus
        * (angular_frequency / reference_frequency).powf(exponent)
        * (0.5 * PI * exponent).sin();
    value.is_finite().then_some(value)
}

/// Mean squared displacement of a persistent random walk.
///
/// `MSD(t) = 2 v^2 tau [t - tau (1 - exp(-t/tau))]`. For short times it is
/// `v^2 t^2`; for long times it is `2 v^2 tau t` in any dimension.
pub fn persistent_random_walk_msd(speed: f64, persistence_time: f64, time: f64) -> Option<f64> {
    if !speed.is_finite()
        || speed < 0.0
        || !persistence_time.is_finite()
        || persistence_time <= 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    if time == 0.0 {
        return Some(0.0);
    }
    let value = 2.0
        * speed
        * speed
        * persistence_time
        * (time - persistence_time * (1.0 - (-time / persistence_time).exp()));
    value.is_finite().then_some(value)
}

/// Long-time diffusion coefficient of a persistent random walk,
/// `D = v^2 tau / dimension`.
pub fn persistent_random_walk_diffusion_coefficient(
    speed: f64,
    persistence_time: f64,
    dimension: u32,
) -> Option<f64> {
    if !speed.is_finite()
        || speed < 0.0
        || !persistence_time.is_finite()
        || persistence_time < 0.0
        || !(1..=3).contains(&dimension)
    {
        return None;
    }
    let value = speed * speed * persistence_time / dimension as f64;
    value.is_finite().then_some(value)
}

/// Persistence length `l_p = v tau` of a persistent random walk.
pub fn persistence_length(speed: f64, persistence_time: f64) -> Option<f64> {
    if !speed.is_finite() || speed < 0.0 || !persistence_time.is_finite() || persistence_time < 0.0
    {
        return None;
    }
    let value = speed * persistence_time;
    value.is_finite().then_some(value)
}

/// Exponential cell-cycle growth rate `k = ln(2) / t_doubling`.
pub fn cell_cycle_growth_rate(doubling_time: f64) -> Option<f64> {
    if !doubling_time.is_finite() || doubling_time <= 0.0 {
        return None;
    }
    let value = LN_2 / doubling_time;
    value.is_finite().then_some(value)
}

/// Cell population under exponential growth, `N(t) = N0 2^(t/t_doubling)`.
pub fn cell_cycle_population(
    initial_population: f64,
    doubling_time: f64,
    time: f64,
) -> Option<f64> {
    if !initial_population.is_finite()
        || initial_population < 0.0
        || !doubling_time.is_finite()
        || doubling_time <= 0.0
        || !time.is_finite()
        || time < 0.0
    {
        return None;
    }
    let value = initial_population * 2.0_f64.powf(time / doubling_time);
    value.is_finite().then_some(value)
}
