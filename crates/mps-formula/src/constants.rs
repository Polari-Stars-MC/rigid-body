//! Fundamental physical constants — the single source of truth.
//!
//! Every module in this crate references these values instead of restating a
//! numeric literal. The same literal used to be duplicated tens of times across
//! `astrophysics`, `relativity`, `electromagnetism`, `plasma`, `quantum` and the
//! `scientists` catalogue, so one typo or one partial CODATA revision could make
//! two branches of the crate disagree without any compiler complaint.
//!
//! ## Provenance and units
//!
//! All values are SI, taken from **CODATA 2018** (the 2019 SI redefinition)
//! unless another authority is named on the item. The following are *exact* by
//! definition: `C`, `K_B`, `H_PLANCK`, `G0`, `AU`, `R_GAS`, `N_A`.
//! `SIGMA_SB`, `H_BAR`, `LY`, `K_COULOMB` and `PARSEC` are exact derivatives of
//! exact constants. `G`, `M_ELECTRON`, `M_PROTON`, `M_SUN` and `L_SUN` are
//! measured values; `G` is the least precise constant here (relative
//! uncertainty `2.2e-5`), and it bounds the accuracy of every quantity derived
//! from a mass rather than from a `GM` product.
//!
//! No function in this crate silently assumes AU, km, g/cm³ or degrees; a caller
//! working in astronomical units converts explicitly.

/// Newtonian gravitational constant `G` (m³·kg⁻¹·s⁻²) — CODATA 2018.
///
/// Relative standard uncertainty `2.2e-5`. Prefer a `GM` product when one is
/// available: the ephemerides know `GM` to far better accuracy than `G` times a
/// mass.
pub const G: f64 = 6.674_30e-11;

/// Speed of light in vacuum `c` (m·s⁻¹) — exact.
pub const C: f64 = 299_792_458.0;

/// `c²` (m²·s⁻²) — precomputed because relativistic formulas divide by it on
/// every evaluation.
pub const C2: f64 = C * C;

/// Boltzmann constant `k_B` (J·K⁻¹) — exact.
pub const K_B: f64 = 1.380_649e-23;

/// Planck constant `h` (J·s) — exact.
pub const H_PLANCK: f64 = 6.626_070_15e-34;

/// Reduced Planck constant `ħ = h/2π` (J·s) — defined from `H_PLANCK` so the
/// two can never disagree; a CODATA revision only touches `H_PLANCK`.
pub const H_BAR: f64 = H_PLANCK / std::f64::consts::TAU;

/// Stefan–Boltzmann constant `σ` (W·m⁻²·K⁻⁴).
pub const SIGMA_SB: f64 = 5.670_374_419e-8;

/// Vacuum electric permittivity `ε₀` (F·m⁻¹) — CODATA 2018.
pub const EPS_0: f64 = 8.854_187_812_8e-12;

/// Vacuum magnetic permeability `µ₀` (N·A⁻²) — CODATA 2018.
///
/// CODATA 2018 (the 2019 SI redefinition made µ₀ a measured value; the 2014
/// value differed in the 10th digit). This is the crate's only µ₀: four
/// `scientists` modules used to carry the 2014 literal, which made the single
/// source of truth a lie.
pub const MU_0: f64 = 1.256_637_062_12e-6;

/// Coulomb constant `k_e = 1/(4πε₀)` (N·m²·C⁻²).
///
/// *Defined* from [`EPS_0`] rather than restated, so it can never drift from
/// the permittivity it is derived from. CODATA 2018 gives `8.987 551 792 3e9`;
/// `molecular` and `relativity` already carried that value to 11 digits, while
/// `charles_augustin_de_coulomb` still had the CODATA 2014 figure
/// `8.987 551 787 368 176e9` (differing in the 10th digit).
pub const K_COULOMB: f64 = 1.0 / (4.0 * std::f64::consts::PI * EPS_0);

/// Electron rest mass `m_e` (kg) — CODATA 2018.
///
/// `plasma` used to ship the CODATA 2014 value `9.109 383 56e-31` while
/// `quantum` carried the 2018 one, so the same electron had two masses in the
/// same crate.
pub const M_ELECTRON: f64 = 9.109_383_701_5e-31;

/// Proton rest mass `m_p` (kg) — CODATA 2018.
///
/// Replaces the truncated `1.672 621 9e-27` literals in `heliophysics` and
/// `arthur_eddington` (both CODATA 2014 to 8 digits).
pub const M_PROTON: f64 = 1.672_621_923_69e-27;

/// Molar gas constant `R` (J·mol⁻¹·K⁻¹) — exact by definition.
///
/// Twelve call sites in `thermodynamics`, `albert_einstein`, `james_thomson`,
/// `ludwig_boltzmann` and `peter_debye` wrote `8.314462618` inline. Only the
/// `peter_debye` site was wrong (it needed `K_B`), but all of them were a
/// silent second definition of the same constant.
pub const R_GAS: f64 = 8.314_462_618;

/// Avogadro constant `N_A` (mol⁻¹) — exact by definition.
pub const N_A: f64 = 6.022_140_76e23;

/// Elementary charge `e` (C) — exact by definition.
pub const E_CHARGE: f64 = 1.602_176_634e-19;

/// Faraday constant `F = N_A e` (C·mol⁻¹), derived from the two exact values.
pub const FARADAY: f64 = N_A * E_CHARGE;

/// Solar mass `M_sun` (kg): the mass implied by the DE441 solar `GM` and [`G`].
///
/// Used by `astrophysics` and named in `galactic_dynamics`; because it is
/// `GM/G`, its accuracy is bounded by `G` (see the module note), unlike
/// [`crate::celestial_data::SUN_GM`].
pub const M_SUN: f64 = 1.988_47e30;

/// Solar luminosity `L_sun` (W), IAU 2015 nominal value.
pub const L_SUN: f64 = 3.828e26;

/// Standard gravity `g₀` (m·s⁻²) — exact by definition.
pub const G0: f64 = 9.806_65;

/// Astronomical unit (m) — exact, IAU 2012 Resolution B2.
pub const AU: f64 = 149_597_870_700.0;

/// Julian year (s) — exact: `365.25 × 86400`.
pub const JULIAN_YEAR: f64 = 31_557_600.0;

/// Julian day (s) — exact: `86400`.
pub const DAY: f64 = 86_400.0;

/// Light-year (m) — defined as `c · Julian year`, so it cannot drift from `C`.
pub const LY: f64 = C * JULIAN_YEAR;

/// Parsec (m) — defined as `AU · 648000/π` (the exact IAU definition), so a
/// change to `AU` propagates here instead of leaving two disagreeing values.
pub const PARSEC: f64 = AU * 648_000.0 / std::f64::consts::PI;

// The solar gravitational parameter is celestial-body data, not a fundamental
// constant: `celestial_data` is its single source (DE441 value), and this module
// only re-exports it so all callers have one import site.
pub use crate::celestial_data::SUN_GM;

// No consistency assertions live here on purpose. Every derived constant above
// is *defined* from its primaries (`C2`, `H_BAR`, `LY`, `PARSEC`), so the
// identities hold by construction; a quoted value such as `SIGMA_SB` or `MU_0`
// would need a tolerance that goes stale the moment CODATA is revised, which is
// exactly the kind of fragile check this module exists to remove.
