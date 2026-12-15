//! `spaceflight::perturbation` submodule — orbital perturbations (J2/J3/J4, atmospheric drag, solar radiation pressure, Gauss variational, SGP4 secular, Sagnac, IGRF tilted dipole, solar activity density correction)
//!
//! Split out of the original 2040-line `spaceflight.rs`.
//! See [`super`] for the shared helpers (`finite`, `clamp_unit`,
//! `stumpff_functions`) and numeric constants (`EPS`, `SIGMA`,
//! `SPEED_OF_LIGHT`, `PI`, `TAU`).
//!
//! All public functions keep their `pub fn` names and signatures
//! unchanged; the crate-level `pub use` in `super::mod` keeps the
//! downstream `mps-core::rapier::spaceflight::*` path stable.
//!
//! # Atmospheres
//!
//! Four density models live here: one published **standard** and three
//! **engineering approximations**. They are deliberately different kinds of object,
//! and the code says which is which.
//!
//! * [`standard_atmosphere_density`] is the **US Standard Atmosphere 1976**
//!   profile for Earth: eight analytic layers from sea level to 84 852 m
//!   geopotential (86 km geometric), evaluated with the barometric formula, and
//!   above that the density values the standard publishes, log-linearly
//!   interpolated between the tabulated altitudes 86 km .. 1000 km and
//!   extrapolated (documented, not physical) above 1000 km. Its validity is the
//!   standard's own: −5 km .. 86 km via the layer chain, 86 km .. 1000 km via
//!   the table, above that an extrapolation that stays finite and positive. It
//!   carries no solar-activity (F10.7/ap) dependence, no latitudinal or seasonal
//!   variation and no diurnal bulge, so it is a *mean* profile — real densities
//!   at a given altitude scatter by up to a factor of a few, worst between 100
//!   and 500 km.
//! * [`AtmosphereModel`] is the planet selector: [`AtmosphereModel::Earth`] is the
//!   standard above (unchanged, bit for bit), and
//!   [`AtmosphereModel::Mars`], [`AtmosphereModel::Titan`] and
//!   [`AtmosphereModel::Jupiter`] are the three approximations documented in the
//!   "Engineering atmospheres" section below. The Earth variant exists only to
//!   give the selector one name per planet; it does not redefine the standard.
//! * The three non-terrestrial models are **approximations, not standards**.
//!   Each is a barometric layer fit anchored on the published state at the
//!   model's own datum, derived from the source named in
//!   [`AtmosphereModel::source`]. Where no published table could be transcribed
//!   into this file, the layer is labelled a *fit to (surface pressure, scale
//!   height)* rather than a table: a hand-tuned curve must never be presented as
//!   a standard. Every model documents its datum (the surface for Mars and
//!   Titan; the 1-bar level for Jupiter, because a gas giant has no surface), the
//!   composition it assumes, its validity range and its clamping/extrapolation
//!   policy.
//! * [`atmospheric_density_scale_height`] is the single-layer exponential
//!   `rho = rho0*exp(-(h - h0)/H)`. It is kept **unchanged** as the documented
//!   fallback: the model selector uses it for every body whose name has no
//!   entry in [`AtmosphereModel`] (Venus, and any body a scene invents), and a
//!   caller that supplies its own reference pair can call it directly.
//!
//! # Tabulated tails: the format is here, the data is not
//!
//! One format serves every table in this module. A tail is a
//! `&'static [TailPoint]` of `(altitude in metres, density in kg/m^3)` points on
//! [`PlanetAtmosphere::tail`], with the altitude it takes over at in
//! [`PlanetAtmosphere::tail_handover_altitude_m`], and the points must be
//! **well formed** per [`tail_is_well_formed`] (altitudes strictly increasing,
//! densities strictly positive and finite, hand-over at or below the first
//! point). The standard's own upper table
//! ([`STANDARD_ATMOSPHERE_UPPER_TABLE`]) is the same type and goes through the
//! same interpolation, so there is exactly **one** interpolation implementation
//! in this file, not one for Earth and another for the planets.
//!
//! Semantics, identical for the standard and for a planet row:
//!
//! * **below the first point** the analytic layers still govern - a tail only
//!   extends a model, it never replaces the layers underneath it;
//! * **between two points** the density is the log-linear interpolant
//!   `rho0*(rho1/rho0)^t` (`t` the linear altitude fraction, so `ln rho` is
//!   linear in altitude exactly as it is for an exponential profile). At the
//!   **arithmetic mean altitude** it therefore returns the **geometric mean
//!   density**, which is the property that makes log interpolation the correct
//!   form here;
//! * **above the last point** the last segment's log slope continues (an
//!   extrapolation, documented as such and kept finite and strictly positive);
//! * **an empty tail is a first-class state.** `tail: &[]` means "no table has
//!   been transcribed": the row then behaves exactly as it did before the format
//!   existed - the analytic layers inside the fitted range and the top scale
//!   height continued above the ceiling - bit for bit, which a test pins.
//!
//! [`AtmosphereModel::tail_is_present`] is the query a host uses to tell a
//! table-backed model from a fitted one, and [`AtmosphereModel::source`] states
//! it per row.
//!
//! **The three engineering rows are not table-backed today** - `MARS_ATMOSPHERE`,
//! `TITAN_ATMOSPHERE` and `JUPITER_ATMOSPHERE` all carry `tail: &[]`. The format
//! above is the only missing piece for them: filling a row is a **data-only
//! change** (the `tail` slice plus `tail_handover_altitude_m`), never a code
//! change, and no number may be added from memory. The acceptable sources are
//! exactly these:
//!
//! * **Mars**: a Mars-GRAM density table (the season-, latitude- and
//!   dust-dependent reference engineering model family), or a published Mars
//!   standard-atmosphere table;
//! * **Titan**: the **HASI entry profile** - the Huygens Atmospheric Structure
//!   Instrument's measured descent profile, not a fit to its surface state;
//! * **Jupiter**: a **1-bar-referenced** Jupiter profile (a GRC / NASA Glenn
//!   1-bar-referenced density table), because a gas giant's altitude zero is a
//!   pressure level.
//!
//! A transcription must **cite the table it came from line by line** - in the
//! row's doc comment and in its [`AtmosphereModel::source`] string - so a reader
//! can check each number against the published page. Until then these rows stay
//! labelled approximations.
//!
//! **Titan above 200 km is wrong by orders of magnitude and is not an orbital
//! drag model.** Titan's atmosphere is strongly extended (Cassini still had to
//! model drag at 975 km), while this row continues a single 21.14 km scale height
//! above its 100 km ceiling, which is far too thin there. A table is what fixes
//! that, and the warning is not softened by the format existing: an empty tail is
//! precisely the state the warning describes. Do not use
//! [`AtmosphereModel::Titan`] for orbital drag before a HASI-derived table lands.

use super::*;

pub fn atmospheric_density_scale_height(
    reference_density: f64,
    altitude: f64,
    reference_altitude: f64,
    scale_height: f64,
) -> Option<f64> {
    if !finite(&[
        reference_density,
        altitude,
        reference_altitude,
        scale_height,
    ]) || reference_density < 0.0
        || scale_height <= 0.0
    {
        return None;
    }
    Some(reference_density * (-(altitude - reference_altitude) / scale_height).exp())
}

pub fn atmospheric_drag_acceleration(
    velocity: Vec3,
    atmosphere_velocity: Vec3,
    density: f64,
    drag_coefficient: f64,
    area: f64,
    mass: f64,
) -> Option<Vec3> {
    if !vec3_finite(velocity)
        || !vec3_finite(atmosphere_velocity)
        || !finite(&[density, drag_coefficient, area, mass])
        || density < 0.0
        || drag_coefficient < 0.0
        || area < 0.0
        || mass <= 0.0
    {
        return None;
    }
    let rel = vec3_to_rapier(velocity) - vec3_to_rapier(atmosphere_velocity);
    let speed = rel.length();
    let acc = if speed > EPS {
        -rel * (0.5 * density * speed * drag_coefficient * area / mass)
    } else {
        crate::math::Vector3f64::zeros()
    };
    Some(vec3_from_rapier(acc))
}

// ---------------------------------------------------------------------------
// Tabulated tails: the one density-table format this module evaluates
// ---------------------------------------------------------------------------

/// One point of a tabulated atmospheric tail: an altitude and the density a
/// published table gives there.
///
/// A tail is `&'static [TailPoint]` on [`PlanetAtmosphere::tail`], and the
/// standard's upper region ([`STANDARD_ATMOSPHERE_UPPER_TABLE`]) is the same
/// type, so one interpolation serves every table in this module.
///
/// The points must be **well formed** ([`tail_is_well_formed`]): altitudes
/// strictly increasing, densities strictly positive, both finite. A well-formed
/// table is checked at compile time for every table this module ships; a table a
/// caller assembles by hand is refused at query time instead of being
/// interpolated into garbage.
#[derive(Clone, Copy, Debug)]
pub struct TailPoint {
    /// Altitude above the model's own datum (m): the geometric altitude the
    /// tabulated density belongs to.
    pub altitude_m: f64,
    /// Density at that altitude (kg/m^3), strictly positive and finite.
    pub density_kg_m3: f64,
}

/// Is a tabulated tail usable?
///
/// The single validator for the format, and a `const fn` so the tables this
/// module ships are checked while compiling:
///
/// * an **empty** tail is valid - that is the first-class "no table transcribed
///   yet" state, and it leaves the analytic layers in charge;
/// * a non-empty tail needs at least two points (a single point has no segment
///   to interpolate, and no slope to continue above the top);
/// * `handover_altitude_m` must be finite and must not lie above the first
///   point, otherwise the points below it would be dead data the analytic layers
///   already answered;
/// * every altitude is finite and strictly greater than the previous one;
/// * every density is finite and strictly positive (a zero would make the
///   log-linear form unbounded, and a non-finite value would poison the query).
///
/// NaN is rejected by the finiteness checks rather than by comparison order: a
/// NaN altitude or density fails `is_finite`, so it can never reach a
/// comparison that would silently accept it.
pub const fn tail_is_well_formed(tail: &[TailPoint], handover_altitude_m: f64) -> bool {
    if tail.is_empty() {
        return true;
    }
    if tail.len() < 2 || !handover_altitude_m.is_finite() {
        return false;
    }
    let mut index = 0;
    while index < tail.len() {
        let point = tail[index];
        if !point.altitude_m.is_finite() || !point.density_kg_m3.is_finite() {
            return false;
        }
        if point.density_kg_m3 <= 0.0 {
            return false;
        }
        if index > 0 && point.altitude_m <= tail[index - 1].altitude_m {
            return false;
        }
        index += 1;
    }
    // Both operands are finite by now, so a plain comparison is exact.
    handover_altitude_m <= tail[0].altitude_m
}

/// Density from a tabulated tail (kg/m^3), log-linearly interpolated in
/// `(altitude, ln rho)`.
///
/// The single interpolation implementation of this module: the US Standard
/// Atmosphere 1976 upper region and every engineering row's tail go through it,
/// so there is one place where the log-linear form, the segment search and the
/// above-the-top continuation live.
///
/// * `altitude_m <= points[0].altitude_m`: `first_point_density_kg_m3`. The
///   caller decides whether that point is the analytic hand-over (US76, whose
///   first anchor is the layer chain's own value so the seam stays continuous)
///   or the table's own first density (a planet tail);
/// * between two points: `rho = rho0 * (rho1/rho0)^t` with `t` the *linear*
///   altitude fraction, which is the exponential of the log-linear
///   interpolation. At the **arithmetic mean altitude** this gives the
///   **geometric mean density** - the property that makes the form correct for
///   an exponential profile, and that a test pins. (It is deliberately not a
///   power law in altitude, which would put that property at the geometric mean
///   altitude; the US76 table has always been linear in altitude and the data is
///   exponential, not a power law.)
/// * above `points[len - 1]`: the **last segment's log slope is continued**
///   (`t > 1`). This is an extrapolation, documented as such, kept finite and
///   strictly positive so an out-of-table query cannot poison a trajectory.
///
/// `points` must be non-empty and well formed; both callers guarantee that (the
/// US76 table is a compile-time constant, a planet tail is validated before it
/// is read).
fn log_linear_tail_density(
    points: &[TailPoint],
    first_point_density_kg_m3: f64,
    altitude_m: f64,
) -> f64 {
    debug_assert!(points.len() >= 2);
    let last = points.len() - 1;
    if altitude_m <= points[0].altitude_m {
        return first_point_density_kg_m3;
    }
    // Bracket `[segment, segment + 1]`; at the top the last segment continues.
    let mut segment = 0;
    while segment + 1 < last && altitude_m >= points[segment + 1].altitude_m {
        segment += 1;
    }
    let base_altitude_m = points[segment].altitude_m;
    let base_density_kg_m3 = if segment == 0 {
        first_point_density_kg_m3
    } else {
        points[segment].density_kg_m3
    };
    let top_altitude_m = points[segment + 1].altitude_m;
    let top_density_kg_m3 = points[segment + 1].density_kg_m3;
    let fraction = (altitude_m - base_altitude_m) / (top_altitude_m - base_altitude_m);
    base_density_kg_m3 * (top_density_kg_m3 / base_density_kg_m3).powf(fraction)
}

// ---------------------------------------------------------------------------
// US Standard Atmosphere 1976
// ---------------------------------------------------------------------------

/// Mean radius of Earth used to convert a geometric altitude into a
/// geopotential one (m): the US76 value `R0 = 6 356 766 m`.
const STANDARD_ATMOSPHERE_EARTH_RADIUS_M: f64 = 6_356_766.0;

/// Specific gas constant of dry air (J/(kg*K)), the US76 value.
const STANDARD_ATMOSPHERE_GAS_CONSTANT: f64 = 287.053;

/// Standard gravitational acceleration at mean sea level (m/s^2).
const STANDARD_ATMOSPHERE_GRAVITY: f64 = 9.806_65;

/// Top of the analytic layer region (geopotential altitude, m). Above this the
/// standard publishes tabulated densities instead of a layer formula.
const STANDARD_ATMOSPHERE_LAYER_CEILING_M: f64 = 84_852.0;

/// Lowest geometric altitude the model accepts (m): the standard's own lower
/// validity bound. Below it the layer chain would extrapolate the troposphere
/// far outside its fit, so the model rejects the input instead.
const STANDARD_ATMOSPHERE_FLOOR_M: f64 = -5_000.0;

/// Sea-level density of the standard atmosphere (kg/m^3), the anchor
/// `mps-cosmos` scales a body's own `surface_density` against.
pub const STANDARD_ATMOSPHERE_SEA_LEVEL_DENSITY: f64 = 1.225;

/// One analytic layer of the US Standard Atmosphere 1976: the base state plus
/// the constant temperature gradient inside the layer.
///
/// `lapse_rate_k_per_m` is `dT/dH'` (temperature per *geopotential* metre) and
/// is zero for the isothermal layers. The base pressure is the tabulated value
/// the barometric formula of [`standard_atmosphere_density`] integrates from.
#[derive(Clone, Copy, Debug)]
pub struct AtmosphereLayer {
    /// Geopotential altitude of the layer base (m) for the US76 chain; the
    /// **geometric** altitude for the engineering planet models below, which do
    /// not apply the `H' = R0*h/(R0 + h)` reduction (their layers are at most
    /// 90 km thick, i.e. below 0.13 % of the body radius, where the two
    /// altitudes differ by less than the model's own uncertainty).
    pub base_geopotential_altitude_m: f64,
    /// Temperature at the layer base (K).
    pub base_temperature_k: f64,
    /// Lapse rate inside the layer (K/m); 0 = isothermal.
    pub lapse_rate_k_per_m: f64,
    /// Pressure at the layer base (Pa).
    pub base_pressure_pa: f64,
}

/// The eight analytic layers of the US Standard Atmosphere 1976, bottom up.
///
/// Geopotential altitudes 0 .. 84 852 m (0 .. 86 km geometric). The pressure
/// column is the standard's own, so the layers are continuous at their bases by
/// construction.
pub const STANDARD_ATMOSPHERE_LAYERS: [AtmosphereLayer; 8] = [
    AtmosphereLayer {
        // Troposphere: the layer the atmosphere's weather lives in.
        base_geopotential_altitude_m: 0.0,
        base_temperature_k: 288.15,
        lapse_rate_k_per_m: -0.0065,
        base_pressure_pa: 101_325.0,
    },
    AtmosphereLayer {
        // Tropopause: isothermal lid of the troposphere.
        base_geopotential_altitude_m: 11_000.0,
        base_temperature_k: 216.65,
        lapse_rate_k_per_m: 0.0,
        base_pressure_pa: 22_632.06,
    },
    AtmosphereLayer {
        // Lower stratosphere: temperature rises again (ozone absorption).
        base_geopotential_altitude_m: 20_000.0,
        base_temperature_k: 216.65,
        lapse_rate_k_per_m: 0.001,
        base_pressure_pa: 5_474.889,
    },
    AtmosphereLayer {
        // Upper stratosphere.
        base_geopotential_altitude_m: 32_000.0,
        base_temperature_k: 228.65,
        lapse_rate_k_per_m: 0.0028,
        base_pressure_pa: 868.0187,
    },
    AtmosphereLayer {
        // Stratopause: isothermal layer at the temperature maximum.
        base_geopotential_altitude_m: 47_000.0,
        base_temperature_k: 270.65,
        lapse_rate_k_per_m: 0.0,
        base_pressure_pa: 110.9063,
    },
    AtmosphereLayer {
        // Lower mesosphere: temperature falls again.
        base_geopotential_altitude_m: 51_000.0,
        base_temperature_k: 270.65,
        lapse_rate_k_per_m: -0.0028,
        base_pressure_pa: 66.93887,
    },
    AtmosphereLayer {
        // Upper mesosphere.
        base_geopotential_altitude_m: 71_000.0,
        base_temperature_k: 214.65,
        lapse_rate_k_per_m: -0.002,
        base_pressure_pa: 3.956_420,
    },
    AtmosphereLayer {
        // Mesopause: isothermal lid, and the last analytic layer.
        base_geopotential_altitude_m: 84_852.0,
        base_temperature_k: 186.946,
        lapse_rate_k_per_m: 0.0,
        base_pressure_pa: 0.373_4,
    },
];

/// `(geometric altitude in m, density in kg/m^3)` pairs the US76 publishes above
/// the analytic layers.
///
/// From 86 km up the standard models molecular diffusion, so it stops giving a
/// layer formula and reports a table instead. These are the tabulated densities;
/// [`standard_atmosphere_density`] interpolates them log-linearly, which is the
/// form the standard's own tables support (the profile is exponential in between
/// and a linear interpolation in density would under-read by tens of percent per
/// segment).
///
/// The entries are [`TailPoint`]s - the same type, and the same interpolation
/// ([`log_linear_tail_density`]), the engineering rows use for a tail - so this
/// table and a planet tail cannot drift apart. It is what makes
/// [`AtmosphereModel::Earth`] the one model that is already table-backed
/// ([`AtmosphereModel::tail_is_present`] answers `true` for it).
const STANDARD_ATMOSPHERE_UPPER_TABLE: [TailPoint; 12] = [
    TailPoint {
        altitude_m: 86_000.0,
        density_kg_m3: 6.958e-6,
    },
    TailPoint {
        altitude_m: 90_000.0,
        density_kg_m3: 3.416e-6,
    },
    TailPoint {
        altitude_m: 100_000.0,
        density_kg_m3: 5.604e-7,
    },
    TailPoint {
        altitude_m: 110_000.0,
        density_kg_m3: 9.708e-8,
    },
    TailPoint {
        altitude_m: 120_000.0,
        density_kg_m3: 2.222e-8,
    },
    TailPoint {
        altitude_m: 150_000.0,
        density_kg_m3: 2.076e-9,
    },
    TailPoint {
        altitude_m: 200_000.0,
        density_kg_m3: 2.541e-10,
    },
    TailPoint {
        altitude_m: 300_000.0,
        density_kg_m3: 1.916e-11,
    },
    TailPoint {
        altitude_m: 400_000.0,
        density_kg_m3: 4.628e-12,
    },
    TailPoint {
        altitude_m: 500_000.0,
        density_kg_m3: 1.482e-12,
    },
    TailPoint {
        altitude_m: 700_000.0,
        density_kg_m3: 3.07e-13,
    },
    TailPoint {
        altitude_m: 1_000_000.0,
        density_kg_m3: 3.561e-15,
    },
];

// The standard's table is the one table this module ships non-empty today, so
// the format check is a compile-time assertion rather than a test: an altitude
// that is not strictly increasing, a non-positive density, or a hand-over above
// the first point cannot reach a trajectory.
const _: () = assert!(tail_is_well_formed(
    &STANDARD_ATMOSPHERE_UPPER_TABLE,
    STANDARD_ATMOSPHERE_UPPER_TABLE[0].altitude_m,
));

/// Density of one analytic layer evaluated at a geopotential altitude (kg/m^3).
///
/// `geopotential_altitude_m` must lie in `0 ..= 84 852 m`; the caller owns that
/// range check. Implements the barometric formula
/// `T = Tb + L*(H - Hb)` and, for the pressure,
/// `L != 0 -> P = Pb*(Tb/T)^(g0/(R*L))`, `L == 0 -> P = Pb*exp(-g0*(H - Hb)/(R*Tb))`,
/// then `rho = P/(R*T)`.
fn standard_atmosphere_layer_density(geopotential_altitude_m: f64) -> f64 {
    let layer = select_atmosphere_layer(&STANDARD_ATMOSPHERE_LAYERS, geopotential_altitude_m);
    barometric_layer_density(
        STANDARD_ATMOSPHERE_GAS_CONSTANT,
        STANDARD_ATMOSPHERE_GRAVITY,
        layer,
        geopotential_altitude_m,
    )
}

/// The layer of an ascending base-altitude chain that contains `altitude_m`:
/// the last layer whose base is at or below it (the chain's bottom layer below
/// the first base).
fn select_atmosphere_layer(layers: &[AtmosphereLayer], altitude_m: f64) -> AtmosphereLayer {
    let mut layer = layers[0];
    for candidate in &layers[1..] {
        if altitude_m < candidate.base_geopotential_altitude_m {
            break;
        }
        layer = *candidate;
    }
    layer
}

/// One barometric layer evaluated at an altitude (kg/m^3).
///
/// The single implementation of the barometric formula in this crate: the US76
/// chain and the three engineering planet models below all go through it, so
/// there is one place where `g0`, `R` and the lapse-rate sign convention live.
/// `gas_constant` is the specific gas constant (J/(kg*K)) and `gravity` the
/// constant gravity (m/s^2) the layer is integrated with; `altitude_m` is
/// whatever the chain's bases are defined on (geopotential for US76, geometric
/// for the planet models).
///
/// A layer whose temperature reaches zero (only reachable by extrapolating a
/// lapse layer far outside its fit) returns a non-finite or negative value; the
/// callers reject that instead of handing it to a trajectory.
fn barometric_layer_density(
    gas_constant: f64,
    gravity: f64,
    layer: AtmosphereLayer,
    altitude_m: f64,
) -> f64 {
    let height_above_base = altitude_m - layer.base_geopotential_altitude_m;
    let temperature = layer.base_temperature_k + layer.lapse_rate_k_per_m * height_above_base;
    let pressure = if layer.lapse_rate_k_per_m != 0.0 {
        let exponent = gravity / (gas_constant * layer.lapse_rate_k_per_m);
        layer.base_pressure_pa * (layer.base_temperature_k / temperature).powf(exponent)
    } else {
        layer.base_pressure_pa
            * (-gravity * height_above_base / (gas_constant * layer.base_temperature_k)).exp()
    };
    pressure / (gas_constant * temperature)
}

/// Density from the tabulated US76 upper region (kg/m^3), log-linearly
/// interpolated in `(altitude, ln rho)` by [`log_linear_tail_density`] - the
/// same interpolation the engineering rows' tails use.
///
/// Between 86 km and 1000 km the bracketing table entries are interpolated
/// exactly. Above 1000 km the **slope of the last segment is continued**: that
/// part of the profile is an extrapolation (the standard stops at 1000 km), kept
/// finite and strictly positive so an out-of-table query cannot poison a
/// trajectory with a NaN or a zero.
///
/// The first anchor is the analytic layer chain's value at its 84 852 m
/// geopotential ceiling (6.95819e-6 kg/m^3) rather than the published 6.958e-6,
/// because the standard's upper region is a separate molecular-diffusion model
/// and the two anchors disagree by 2.7e-5 relative (the standard's own 86 km
/// temperature is 186.87 K, the layer chain's is 186.946 K). Taking the analytic
/// value at the hand-over keeps the sampled profile continuous and monotone
/// non-increasing across the 86 km seam; the deviation from the published table
/// is 0.003 %, three orders of magnitude inside the accuracy the table itself is
/// used at.
fn standard_atmosphere_upper_density(altitude_m: f64) -> f64 {
    let seam_density = standard_atmosphere_layer_density(STANDARD_ATMOSPHERE_LAYER_CEILING_M);
    log_linear_tail_density(&STANDARD_ATMOSPHERE_UPPER_TABLE, seam_density, altitude_m)
}

/// Atmospheric density of the US Standard Atmosphere 1976 (kg/m^3).
///
/// `altitude_m` is a **geometric** altitude above mean sea level (m), the
/// altitude a vehicle actually has; the model converts it to the geopotential
/// altitude the standard's layers are defined on with `H' = R0*h/(R0 + h)`,
/// `R0 = 6 356 766 m`.
///
/// * `-5 000 m ..= 86 km` (geometric): the eight analytic layers of
///   [`STANDARD_ATMOSPHERE_LAYERS`] with the barometric formula
///   (`R_specific = 287.053 J/(kg*K)`, `g0 = 9.80665 m/s^2`).
/// * `86 km ..= 1000 km`: log-linear interpolation of the US76 tabulated
///   densities in [`STANDARD_ATMOSPHERE_UPPER_TABLE`].
/// * above 1000 km: the last table segment's log-linear slope continued - a
///   documented **extrapolation**, finite and positive, not a physical model.
///
/// Returns `Some(rho)` with `rho` finite and `>= 0`, monotone non-increasing in
/// `altitude_m` over `[-5 000 m, 2 000 km]`, or `None` when the input is not
/// finite or lies below `-5 000 m` (outside the standard's validity).
///
/// The Earth row of `celestial_data` pairs this with
/// `surface_density = 1.225`/`scale_height = 8 500 m`; the exponential
/// [`atmospheric_density_scale_height`] remains the model for every other body.
pub fn standard_atmosphere_density(altitude_m: f64) -> Option<f64> {
    if !altitude_m.is_finite() || altitude_m < STANDARD_ATMOSPHERE_FLOOR_M {
        return None;
    }
    let geopotential_altitude_m = STANDARD_ATMOSPHERE_EARTH_RADIUS_M * altitude_m
        / (STANDARD_ATMOSPHERE_EARTH_RADIUS_M + altitude_m);
    let density = if geopotential_altitude_m <= STANDARD_ATMOSPHERE_LAYER_CEILING_M {
        standard_atmosphere_layer_density(geopotential_altitude_m)
    } else {
        standard_atmosphere_upper_density(altitude_m)
    };
    if !density.is_finite() || density < 0.0 {
        return None;
    }
    Some(density)
}

// ---------------------------------------------------------------------------
// Engineering atmospheres: Mars, Titan, Jupiter
// ---------------------------------------------------------------------------
//
// The Earth model above is a *standard*: a document that fixes the numbers. The
// three models below are **engineering approximations** in the same barometric
// form, and this module says so in three places - this comment, the module
// documentation, and the doc comment of every table. Each model is anchored on
// the published state at its own datum, names the source of every number it
// uses, and where the source provides a datum state but no layer table the layer
// is labelled a fit to that state. Do not cite one of these as a standard, and do
// not add a number here that cannot be traced to the source named in its row.

/// Universal gas constant (J/(kmol*K)): CODATA's `8.314 462 618 ... J/(mol*K)`.
///
/// Written per kilomole so that a published mean molar mass in kg/kmol divides
/// straight into a specific gas constant in J/(kg*K), the form the barometric
/// formula wants.
const UNIVERSAL_GAS_CONSTANT: f64 = 8_314.462_618_153_24;

/// Specific gas constant of the Mars model's assumed atmosphere (J/(kg*K)): the
/// fact sheet's mean molar mass, 43.49 kg/kmol.
const MARS_SPECIFIC_GAS_CONSTANT: f64 = UNIVERSAL_GAS_CONSTANT / 43.49;

/// Specific gas constant of the Titan model's assumed atmosphere (J/(kg*K)): the
/// entry-profile composition's mean molar mass, 27.299 kg/kmol.
const TITAN_SPECIFIC_GAS_CONSTANT: f64 = UNIVERSAL_GAS_CONSTANT / 27.299;

/// Specific gas constant of the Jupiter model's assumed atmosphere (J/(kg*K)): the
/// fact sheet's mean molar mass, 2.22 kg/kmol.
const JUPITER_SPECIFIC_GAS_CONSTANT: f64 = UNIVERSAL_GAS_CONSTANT / 2.22;

/// One of the atmosphere profiles this module evaluates.
///
/// [`AtmosphereModel::Earth`] is the published **standard** above. The other three
/// are **engineering approximations** - barometric fits anchored on the published
/// datum state, not transcribed tables - and each documents its datum,
/// composition and source through [`AtmosphereModel::datum`],
/// [`AtmosphereModel::composition`] and [`AtmosphereModel::source`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AtmosphereModel {
    /// Earth: US Standard Atmosphere 1976, datum = mean sea level.
    Earth,
    /// Mars: datum = the mean surface (areoid, zero elevation).
    Mars,
    /// Titan: datum = the surface.
    Titan,
    /// Jupiter: datum = the 1-bar pressure level, **not** a surface.
    Jupiter,
}

impl AtmosphereModel {
    /// Every model, in the order the sweeps in `mps-test` walk them.
    pub const ALL: [AtmosphereModel; 4] = [
        AtmosphereModel::Earth,
        AtmosphereModel::Mars,
        AtmosphereModel::Titan,
        AtmosphereModel::Jupiter,
    ];

    /// The model a central body's name selects, or `None` when that body has none
    /// of its own (the caller then keeps the exponential fallback).
    ///
    /// Only the four names below match. A scene's invented body ("Testia") and a
    /// body with an atmosphere but no published profile (Venus) must keep the
    /// model they had, not silently acquire a planet's profile.
    pub fn from_body_name(name: &str) -> Option<Self> {
        match name {
            "Earth" => Some(Self::Earth),
            "Mars" => Some(Self::Mars),
            "Titan" => Some(Self::Titan),
            "Jupiter" => Some(Self::Jupiter),
            _ => None,
        }
    }

    /// Density (kg/m^3) at `altitude_m` above this model's **own datum**.
    ///
    /// * [`AtmosphereModel::Earth`]: [`standard_atmosphere_density`], unchanged -
    ///   geometric altitude above mean sea level, `None` below −5 km.
    /// * [`AtmosphereModel::Mars`], [`AtmosphereModel::Titan`],
    ///   [`AtmosphereModel::Jupiter`]: the engineering approximations documented
    ///   on [`MARS_ATMOSPHERE`], [`TITAN_ATMOSPHERE`] and [`JUPITER_ATMOSPHERE`].
    ///   They are continuous and non-increasing in altitude, clamp at their floor
    ///   and continue the top layer's scale height exponentially above their
    ///   ceiling, so an out-of-range query is answered with a documented value
    ///   rather than a zero. Once a row carries a tabulated
    ///   [`PlanetAtmosphere::tail`], the table governs above its first point
    ///   instead; today all three tails are empty and the answer is the fit.
    ///
    /// `None` only for a non-finite altitude or a non-physical result (the layer
    /// chain cannot reach either inside its range; a malformed hand-built tail is
    /// refused the same way).
    pub fn density(self, altitude_m: f64) -> Option<f64> {
        match self {
            Self::Earth => standard_atmosphere_density(altitude_m),
            Self::Mars => MARS_ATMOSPHERE.density(altitude_m),
            Self::Titan => TITAN_ATMOSPHERE.density(altitude_m),
            Self::Jupiter => JUPITER_ATMOSPHERE.density(altitude_m),
        }
    }

    /// `true` when this model's high-altitude densities come from a published
    /// table rather than from an extrapolated fit.
    ///
    /// **Earth is table-backed** ([`STANDARD_ATMOSPHERE_UPPER_TABLE`], 86 km ..
    /// 1000 km). **Mars, Titan and Jupiter are not** - their tails are empty, so
    /// their above-ceiling behaviour is a documented continuation of the top scale
    /// height. That is the distinction a host needs before trusting a flavour as
    /// an orbital drag model: `false` means the high-altitude numbers are a fit.
    /// **Titan above 200 km is wrong by orders of magnitude** and must not be
    /// flown on until its tail exists.
    pub fn tail_is_present(self) -> bool {
        match self.profile() {
            Some(profile) => profile.tail_is_present(),
            None => !STANDARD_ATMOSPHERE_UPPER_TABLE.is_empty(),
        }
    }

    /// The tabulated tail this model is backed by, or `None` when it has none.
    ///
    /// Earth's tail is the standard's own upper table; the three engineering rows
    /// answer `None` today. The slice is what a caller would inspect to see the
    /// highest altitude the model has published data for (the last point) and
    /// where the table takes over ([`PlanetAtmosphere::tail_handover_altitude_m`]).
    pub fn tabulated_tail(self) -> Option<&'static [TailPoint]> {
        match self.profile() {
            Some(profile) => profile.tabulated_tail(),
            None => Some(&STANDARD_ATMOSPHERE_UPPER_TABLE),
        }
    }

    /// The model's engineering profile, or `None` for
    /// [`AtmosphereModel::Earth`], which is the *standard* in
    /// [`STANDARD_ATMOSPHERE_LAYERS`] plus [`STANDARD_ATMOSPHERE_UPPER_TABLE`]
    /// rather than a `PlanetAtmosphere` fit.
    pub fn profile(self) -> Option<&'static PlanetAtmosphere> {
        match self {
            Self::Earth => None,
            Self::Mars => Some(&MARS_ATMOSPHERE),
            Self::Titan => Some(&TITAN_ATMOSPHERE),
            Self::Jupiter => Some(&JUPITER_ATMOSPHERE),
        }
    }

    /// Density at the model's datum (kg/m^3).
    ///
    /// This is the anchor a body row's own `surface_density` is scaled against
    /// (see `mps_cosmos::perturbation`): for Earth it is the US76 sea-level value
    /// [`STANDARD_ATMOSPHERE_SEA_LEVEL_DENSITY`], so the shipped Earth row scales
    /// by exactly `1.0` and nothing changes.
    pub fn datum_density_kg_m3(self) -> f64 {
        match self.profile() {
            Some(profile) => profile.datum_density_kg_m3,
            None => STANDARD_ATMOSPHERE_SEA_LEVEL_DENSITY,
        }
    }

    /// Bounds of the implemented reference table or engineering fit, in metres
    /// above [`Self::datum`]. Densities outside this interval are extrapolated
    /// or clamped. These bounds describe the implementation's input interval.
    /// Engineering profiles retain their documented model uncertainties.
    pub fn density_reference_range_m(self) -> (f64, f64) {
        match self.profile() {
            None => (STANDARD_ATMOSPHERE_FLOOR_M, 1_000_000.0),
            Some(profile) => (
                profile.floor_altitude_m,
                profile
                    .tail
                    .last()
                    .map_or(profile.ceiling_altitude_m, |point| point.altitude_m),
            ),
        }
    }

    /// Whether a finite altitude is inside the declared reference interval.
    /// This does not account for solar activity, latitude, season or local time.
    pub fn density_is_within_reference_range(self, altitude_m: f64) -> bool {
        let (floor, ceiling) = self.density_reference_range_m();
        altitude_m.is_finite() && (floor..=ceiling).contains(&altitude_m)
    }

    /// What the zero of the altitude is, in one sentence.
    pub fn datum(self) -> &'static str {
        match self {
            Self::Earth => "mean sea level of the US Standard Atmosphere 1976",
            Self::Mars => "mean surface (areoid, zero elevation)",
            Self::Titan => "solid surface",
            Self::Jupiter => "1-bar pressure level (a gas giant has no surface)",
        }
    }

    /// The composition the model's gas constant and density assume.
    pub fn composition(self) -> &'static str {
        match self {
            Self::Earth => "dry air, 78.08 % N2 / 20.95 % O2 / 0.93 % Ar / 0.04 % CO2",
            Self::Mars => {
                "95.1 % CO2, 2.59 % N2, 1.94 % Ar, 0.16 % O2, 0.06 % CO; mean molar mass \
                 43.49 kg/kmol"
            }
            Self::Titan => {
                "94.2 % N2, 5.65 % CH4, 0.099 % H2, 0.0043 % Ar; mean molar mass 27.30 kg/kmol"
            }
            Self::Jupiter => "89.8 % H2, 10.2 % He; mean molar mass 2.22 kg/kmol",
        }
    }

    /// Where the numbers come from, and what kind of object the model is.
    ///
    /// The string also states the model's **tail state**, because that is the
    /// difference between a published table and a fit: Earth names its table,
    /// and each of the other three says that its tail is empty (no table
    /// transcribed) and which published source would fill it. A test keeps the
    /// two facts in step - adding a tail without updating this string fails.
    pub fn source(self) -> &'static str {
        match self {
            Self::Earth => {
                "US Standard Atmosphere 1976 (published standard: eight analytic layers to \
                 84 852 m geopotential, then the standard's own tabulated densities log-linearly \
                 interpolated from 86 km to 1000 km and the last segment's log slope continued \
                 above 1000 km)"
            }
            Self::Mars => {
                "NASA NSSDCA Mars Fact Sheet (surface pressure 6.36 mbar, mean temperature \
                 214 K, mean gravity 3.73 m/s^2, mean molar mass 43.49, surface density \
                 ~0.016 +/- 0.006 kg/m^3, scale height 11.0 km); engineering approximation \
                 fitted to (surface pressure, scale height); tabulated tail: none transcribed \
                 (the tail slice is empty), so this is not a published table and must not be \
                 cited as one. The acceptable source for a tail is a Mars-GRAM density table or \
                 a published Mars standard-atmosphere table, cited line by line"
            }
            Self::Titan => {
                "Titan's observed surface state (1.5 bar, ~94 K mean surface temperature, \
                 the composition this string lists, gravity 1.354 m/s^2); engineering \
                 approximation fitted to (surface pressure, scale height); tabulated tail: none \
                 transcribed (the tail slice is empty), so this is not a published table and is \
                 not the HASI entry profile itself. The acceptable source for a tail is the HASI \
                 entry profile, cited line by line; above 200 km this fit is wrong by orders of \
                 magnitude and must not be used for orbital drag until that table lands"
            }
            Self::Jupiter => {
                "NASA NSSDCA Jupiter Fact Sheet (density at 1 bar 0.16 kg/m^3, temperature at \
                 1 bar 165 K and at 0.1 bar 112 K, mean molar mass 2.22, scale height 27 km, \
                 equatorial gravity at 1 bar 23.12 m/s^2) plus the 10-bar level ~90 km below \
                 the 1-bar level (~340 K); engineering approximation, not a published table; \
                 tabulated tail: none transcribed (the tail slice is empty). The acceptable \
                 source for a tail is a 1-bar-referenced Jupiter profile (a GRC / NASA Glenn \
                 1-bar-referenced density table), cited line by line"
            }
        }
    }

    /// `(floor, ceiling)` of the fitted range, in metres above the model's datum.
    ///
    /// Inside it the model is the fit its row documents; outside it the behaviour
    /// is stated per model: Earth rejects an altitude below its floor (the
    /// standard's own −5 km bound), the three engineering models clamp at their
    /// floor and continue the top scale height above their ceiling.
    pub fn valid_altitude_range_m(self) -> (f64, f64) {
        match self.profile() {
            Some(profile) => (profile.floor_altitude_m, profile.ceiling_altitude_m),
            None => (STANDARD_ATMOSPHERE_FLOOR_M, 1_000_000.0),
        }
    }
}

/// One non-terrestrial engineering atmosphere: the published datum state plus the
/// analytic layers fitted to it.
///
/// All three rows in this module are **fits, not standards**. Their layers are
/// integrated with a constant gravity and a constant specific gas constant (the
/// barometric approximation), so a row is a single mean profile at one
/// composition; a real descent sees the diurnal, seasonal, latitudinal and
/// dust-load variation the model omits entirely.
///
/// # The tail fields
///
/// [`Self::tail`] and [`Self::tail_handover_altitude_m`] carry the optional
/// tabulated tail described in the module documentation. `tail: &[]` is the
/// first-class "no table transcribed" state all three rows are in today; a
/// non-empty tail must satisfy [`tail_is_well_formed`] and is then
/// log-linearly interpolated above its first point, with the last segment's log
/// slope continued above the last point and the analytic layers still governing
/// below. Filling it is a **data-only** change: no function here needs to move.
pub struct PlanetAtmosphere {
    /// Specific gas constant (J/(kg*K)) implied by the row's composition.
    pub specific_gas_constant: f64,
    /// Gravity at the datum (m/s^2) the layers are integrated with.
    pub gravity_m_s2: f64,
    /// Density at the datum (kg/m^3): the fit's anchor.
    pub datum_density_kg_m3: f64,
    /// Lowest altitude the model answers for (m). Below it the floor value is
    /// clamped, so a vehicle below the datum still flies through a real density.
    pub floor_altitude_m: f64,
    /// Top of the fitted range (m). Above it the top layer's scale height is
    /// continued exponentially - a documented extrapolation that keeps the
    /// profile continuous, strictly positive and monotone. When a non-empty
    /// [`Self::tail`] is present, the tail governs above its first point and this
    /// continuation only answers the gap between the ceiling and that point (the
    /// two are normally the same altitude).
    pub ceiling_altitude_m: f64,
    /// The analytic layers, bottom up.
    pub layers: &'static [AtmosphereLayer],
    /// The tabulated tail above the analytic layers, or `&[]` when the row has no
    /// transcribed table (the state of every engineering row today).
    ///
    /// Must be well formed per [`tail_is_well_formed`]: at least two points with
    /// strictly increasing, finite altitudes and finite, strictly positive
    /// densities. The shipped rows are checked by a `const` assertion; a row
    /// assembled by hand and malformed is refused at query time
    /// ([`Self::density`] answers `None`) rather than interpolated into garbage.
    pub tail: &'static [TailPoint],
    /// Lowest altitude at which the row trusts [`Self::tail`] (m above the row's
    /// datum).
    ///
    /// The table is read only above this altitude **and** above its first point;
    /// because the hand-over must not lie above that point, the point is where
    /// the tabulated data actually starts and this field documents the seam the
    /// row is built around (for a climb profile the two are the same altitude).
    /// With an empty tail the field is still the altitude a table would take over
    /// at, which is what makes a row state its own seam honesty.
    pub tail_handover_altitude_m: f64,
}

impl PlanetAtmosphere {
    /// `true` when a tabulated tail backs this row above its analytic layers.
    ///
    /// The distinction a host needs before it trusts a planet profile as an
    /// orbital drag model: `false` means the row is a barometric fit and its
    /// high-altitude behaviour is a documented extrapolation, not a table.
    pub fn tail_is_present(&self) -> bool {
        !self.tail.is_empty()
    }

    /// The tabulated tail, or `None` when the row is fit-only.
    pub fn tabulated_tail(&self) -> Option<&'static [TailPoint]> {
        if self.tail.is_empty() {
            None
        } else {
            Some(self.tail)
        }
    }

    /// Density (kg/m^3) at `altitude_m` above this row's datum.
    ///
    /// The same evaluation [`AtmosphereModel::density`] performs for the row:
    /// clamped at [`Self::floor_altitude_m`], the analytic layers answer inside
    /// the fitted range, a well-formed tail governs above its first point, and
    /// otherwise the top layer's scale height continues exponentially above
    /// [`Self::ceiling_altitude_m`]. `None` only for a non-finite altitude or a
    /// non-physical result (including a malformed tail).
    pub fn density(&self, altitude_m: f64) -> Option<f64> {
        planet_atmosphere_density(self, altitude_m)
    }
}

/// Mars: **engineering approximation**, fitted to the
/// (surface pressure, scale height) pair of the Mars Fact Sheet - not a published
/// layer table.
///
/// * **Datum**: the mean surface (the areoid, zero elevation).
/// * **Composition**: 95.1 % CO2, 2.59 % N2, 1.94 % Ar, 0.16 % O2, 0.06 % CO;
///   mean molar mass 43.49 kg/kmol, so `R = 8314.462618 / 43.49 = 191.18 J/(kg*K)`.
/// * **Source**: NASA NSSDCA "Mars Fact Sheet" (D. R. Williams, updated
///   2025-05-19): surface pressure 6.36 mbar at the mean radius, mean temperature
///   214 K, mean surface gravity 3.73 m/s^2, mean molar mass 43.49, surface
///   density "~0.016 +/- 0.006 kg/m^3", scale height 11.0 km.
///
/// The single isothermal layer is the barometric profile those numbers imply:
/// `rho(0) = 636 Pa / (191.18 J/(kg*K) * 214 K) = 0.01555 kg/m^3` and
/// `H = 191.18 * 214 / 3.73 = 10.97 km`. It lands 0.3 % from the fact sheet's own
/// 11.0 km scale height and 2.9 % from its ~0.016 kg/m^3 surface density, which is
/// the self-consistency the fit is worth - and it is the reason the row is
/// labelled **fitted to (surface pressure, scale height), not a published table**.
/// Mars has no published *standard* atmosphere; the season-, latitude- and
/// dust-dependent Mars-GRAM family is the reference engineering model, and this
/// row is deliberately not it.
///
/// **Valid −10 .. 100 km.** The ceiling is a modelling choice, not a published
/// boundary: above ~100 km the Mars thermosphere's scale height grows (molecular
/// diffusion and EUV heating), so one isothermal layer reads low there. Below the
/// datum the fit is continued down to −10 km - Hellas Planitia, the deepest point
/// on Mars, is about 8 km below the datum, so a basin-floor vehicle is a legal
/// input - and clamped at that floor. Above the ceiling the 10.97 km scale height
/// continues exponentially.
///
/// **Tabulated tail: none yet** (`tail: &[]`, hand-over would be the 100 km
/// ceiling). The format described in [`TailPoint`] is in place, so giving Mars a
/// table is a **data-only** change: fill `tail` and `tail_handover_altitude_m`
/// and nothing else. The acceptable source is a **Mars-GRAM density table** (the
/// season-, latitude- and dust-dependent reference engineering model family) or a
/// **published Mars standard-atmosphere table**; a transcription must cite the
/// table it came from line by line. Until one lands, this row is a fit to
/// (surface pressure, scale height) and must not be presented as a table - which
/// is exactly what [`AtmosphereModel::source`] says and
/// [`AtmosphereModel::tail_is_present`] reports.
pub const MARS_ATMOSPHERE: PlanetAtmosphere = PlanetAtmosphere {
    specific_gas_constant: MARS_SPECIFIC_GAS_CONSTANT,
    gravity_m_s2: 3.73,
    datum_density_kg_m3: 636.0 / (MARS_SPECIFIC_GAS_CONSTANT * 214.0),
    floor_altitude_m: -10_000.0,
    ceiling_altitude_m: 100_000.0,
    layers: &[AtmosphereLayer {
        base_geopotential_altitude_m: 0.0,
        base_temperature_k: 214.0,
        lapse_rate_k_per_m: 0.0,
        base_pressure_pa: 636.0,
    }],
    tail: &[],
    tail_handover_altitude_m: 100_000.0,
};

/// Titan: **engineering approximation**, fitted to the
/// (surface pressure, scale height) pair of Titan's observed surface state - not a
/// published layer table.
///
/// * **Datum**: the surface. Titan has one, so the zero is a real ground level
///   and not a pressure level.
/// * **Composition**: 94.2 % N2, 5.65 % CH4, 0.099 % H2, 0.0043 % Ar; mean molar
///   mass 27.30 kg/kmol, so `R = 8314.462618 / 27.299 = 304.57 J/(kg*K)`.
/// * **Source**: the published surface state of Titan's atmosphere - 1.5 bar
///   (150 kPa) surface pressure (Voyager radio occultation, Lindal et al. 1983)
///   and a mean surface temperature of about 94 K (Cassini/Huygens era), the
///   composition above from the same entry-profile literature, and the surface
///   gravity 1.354 m/s^2 from Titan's GM and radius.
///
/// The isothermal layer those numbers imply is
/// `rho(0) = 150 000 Pa / (304.57 * 94 K) = 5.24 kg/m^3` and
/// `H = 304.57 * 94 / 1.354 = 21.14 km`, inside the 15-50 km scale-height range
/// published for Titan. It is **fitted to (surface pressure, scale height), not a
/// published table**: the HASI entry profile is a measured curve, and no
/// transcribed table of it lives here.
///
/// **Valid 0 .. 100 km.** Below the datum the surface value is clamped (there is
/// no terrain below Titan's surface). Above the ceiling the 21.14 km scale height
/// continues exponentially, which is a *severe* under-read: Titan's atmosphere is
/// strongly extended (Cassini still had to model drag at 975 km), so this model is
/// a lower-atmosphere model and must not be read as a Titan orbit-drag model.
///
/// **Tabulated tail: none yet** (`tail: &[]`, hand-over would be the 100 km
/// ceiling), and that is the whole reason the warning above stands. The format
/// described in [`TailPoint`] is in place, so giving Titan a table is a
/// **data-only** change: fill `tail` and `tail_handover_altitude_m` and nothing
/// else. The acceptable source is the **HASI entry profile** - the Huygens
/// Atmospheric Structure Instrument's measured descent profile, not a fit to the
/// surface state this row is anchored on - and a transcription must cite that
/// table line by line.
///
/// **Titan above 200 km is wrong by orders of magnitude and must not be used for
/// orbital drag** until a HASI-derived table lands. The existing tail format does
/// not soften this: an empty tail is precisely the state it describes, and
/// [`AtmosphereModel::tail_is_present`] answers `false` so a host can refuse the
/// model instead of flying a decay prediction on it.
pub const TITAN_ATMOSPHERE: PlanetAtmosphere = PlanetAtmosphere {
    specific_gas_constant: TITAN_SPECIFIC_GAS_CONSTANT,
    gravity_m_s2: 1.354,
    datum_density_kg_m3: 150_000.0 / (TITAN_SPECIFIC_GAS_CONSTANT * 94.0),
    floor_altitude_m: 0.0,
    ceiling_altitude_m: 100_000.0,
    layers: &[AtmosphereLayer {
        base_geopotential_altitude_m: 0.0,
        base_temperature_k: 94.0,
        lapse_rate_k_per_m: 0.0,
        base_pressure_pa: 150_000.0,
    }],
    tail: &[],
    tail_handover_altitude_m: 100_000.0,
};

/// Jupiter: **engineering approximation** anchored on the 1-bar level, because a
/// gas giant has no surface to anchor on.
///
/// * **Datum**: the 1-bar pressure level - the conventional altitude zero of the
///   Jovian atmosphere.
/// * **Composition**: 89.8 % H2, 10.2 % He; mean molar mass 2.22 kg/kmol, so
///   `R = 8314.462618 / 2.22 = 3745.25 J/(kg*K)`.
/// * **Source**: NASA NSSDCA "Jupiter Fact Sheet" (D. R. Williams, updated
///   2024-10-02): density at 1 bar 0.16 kg/m^3, temperature at 1 bar 165 K and at
///   0.1 bar 112 K, mean molecular weight 2.22, scale height 27 km, equatorial
///   gravity at 1 bar 23.12 m/s^2. The 10-bar level about 90 km below the 1-bar
///   level (at about 340 K) is the published base of the troposphere and fixes the
///   lower layer.
///
/// Two layers, one on each side of the datum:
///
/// * `-90 km .. 0`: the troposphere below the 1-bar level, from 340 K at the
///   10-bar level up to the 165 K datum. Its base pressure is the barometric
///   continuation of the datum state and comes out at 9.93 bar instead of 10 bar
///   (a 0.72 % residual): the two published anchors - (1 bar, 165 K) and
///   (10 bar, 340 K) 90 km below - cannot both be satisfied exactly, and the datum
///   keeps the exact anchor because it is the datum.
/// * `0 .. 50 km`: isothermal at the 1-bar temperature (165 K) up to the
///   tropopause-like 0.1-bar level, which the fact sheet puts at 112 K.
///
/// The isothermal fit is a density model, not a temperature model: at 50 km it
/// reads 0.0249 kg/m^3 against the 0.0238 kg/m^3 the published (0.1 bar, 112 K)
/// state implies, i.e. 4.6 % high, even though its pressure (0.154 bar) and
/// temperature (165 K) are individually far from the published ones - the density
/// is carried by the pressure scale height, which the fit reproduces
/// (`H = 3745.25 * 165 / 23.12 = 26.73 km` against the fact sheet's 27 km).
///
/// **Valid −90 .. +50 km.** Below the 10-bar level the model clamps: deeper still
/// hydrogen is supercritical and the barometric form has no meaning. Above the
/// ceiling the 26.73 km scale height continues exponentially; the real
/// stratosphere warms with altitude, so the continuation reads low.
///
/// **Tabulated tail: none yet** (`tail: &[]`, hand-over would be the 50 km
/// ceiling). The format described in [`TailPoint`] is in place, so giving Jupiter
/// a table is a **data-only** change: fill `tail` and `tail_handover_altitude_m`
/// and nothing else. The acceptable source is a **1-bar-referenced Jupiter
/// profile** (a GRC / NASA Glenn 1-bar-referenced density table), which is the
/// only altitude zero that means anything on a gas giant; a transcription must
/// cite that table line by line.
pub const JUPITER_ATMOSPHERE: PlanetAtmosphere = PlanetAtmosphere {
    specific_gas_constant: JUPITER_SPECIFIC_GAS_CONSTANT,
    gravity_m_s2: 23.12,
    datum_density_kg_m3: 100_000.0 / (JUPITER_SPECIFIC_GAS_CONSTANT * 165.0),
    floor_altitude_m: -90_000.0,
    ceiling_altitude_m: 50_000.0,
    layers: &[
        // The 10-bar level, 90 km below the datum: the published tropospheric base
        // (about 340 K). The base pressure is the barometric continuation of the
        // (1 bar, 165 K) datum state, 9.928 bar rather than the published 10 bar -
        // see the row documentation for the 0.72 % residual.
        AtmosphereLayer {
            base_geopotential_altitude_m: -90_000.0,
            base_temperature_k: 340.0,
            lapse_rate_k_per_m: -0.001_944_444_444_444_444_4,
            // The datum pressure pushed down one layer with the barometric
            // formula: `100 kPa * (165 K / 340 K)^(g/(R*L))`. Solving it this way
            // (rather than anchoring on the published 10 bar) makes the chain
            // continuous at the datum; the residual from the published 10-bar
            // anchor is the 0.72 % the row documentation states.
            base_pressure_pa: 992_793.884_4,
        },
        // The 1-bar datum itself, isothermal at the fact sheet's 1-bar
        // temperature up to the model's ceiling.
        AtmosphereLayer {
            base_geopotential_altitude_m: 0.0,
            base_temperature_k: 165.0,
            lapse_rate_k_per_m: 0.0,
            base_pressure_pa: 100_000.0,
        },
    ],
    tail: &[],
    tail_handover_altitude_m: 50_000.0,
};

// The three engineering rows are `tail: &[]` today, so the const checks are
// vacuous - but they are the same predicate a filled row must pass, and they make
// the day a table is added a compile error if the table is malformed. A filled
// row changes these assertions from trivially true to real checks without any
// other edit.
const _: () = assert!(tail_is_well_formed(
    MARS_ATMOSPHERE.tail,
    MARS_ATMOSPHERE.tail_handover_altitude_m,
));
const _: () = assert!(tail_is_well_formed(
    TITAN_ATMOSPHERE.tail,
    TITAN_ATMOSPHERE.tail_handover_altitude_m,
));
const _: () = assert!(tail_is_well_formed(
    JUPITER_ATMOSPHERE.tail,
    JUPITER_ATMOSPHERE.tail_handover_altitude_m,
));

/// Density of one engineering profile at an altitude (kg/m^3).
///
/// The altitude is clamped at the profile's floor, a **well-formed** tabulated
/// tail governs above its first point, the layer chain answers inside the fitted
/// range, and above the ceiling the top layer's scale height
/// `H = R*T(ceiling)/g` continues exponentially from the ceiling value. The
/// continuation is exact at the ceiling (relative jump 0), strictly positive and
/// monotone, so the profile cannot produce a step a trajectory could feel.
///
/// With `tail: &[]` - the state of every row today - this is exactly the
/// pre-existing fit: the tail branch is skipped, so the result is bit for bit the
/// analytic answer (a test sweeps `f64::to_bits` against that).
///
/// A **malformed** tail (not strictly increasing, a non-positive or non-finite
/// density, a hand-over above the first point) is refused with `None` rather than
/// interpolated: the shipped rows pass the same predicate as a `const` assertion,
/// and a row assembled by hand gets a loud refusal instead of plausible garbage.
fn planet_atmosphere_density(profile: &PlanetAtmosphere, altitude_m: f64) -> Option<f64> {
    if !altitude_m.is_finite() {
        return None;
    }
    let altitude_m = altitude_m.max(profile.floor_altitude_m);
    let density = match profile.tabulated_tail() {
        Some(tail) => {
            if !tail_is_well_formed(tail, profile.tail_handover_altitude_m) {
                return None;
            }
            if altitude_m > profile.tail_handover_altitude_m && altitude_m > tail[0].altitude_m {
                // Above the table's first point the table governs: log-linear
                // between the points, the last segment's log slope above the top.
                log_linear_tail_density(tail, tail[0].density_kg_m3, altitude_m)
            } else {
                // Below the first point the analytic layers still govern, exactly
                // as they do with no tail at all.
                analytic_planet_density(profile, altitude_m)
            }
        }
        None => analytic_planet_density(profile, altitude_m),
    };
    if density.is_finite() && density >= 0.0 {
        Some(density)
    } else {
        None
    }
}

/// The analytic half of [`planet_atmosphere_density`]: the layer chain inside the
/// fitted range, the top scale height continued above the ceiling.
///
/// Split out so the tail branch cannot change the arithmetic of the no-tail path:
/// every expression below is the one the function had before tails existed, in
/// the same order, which is what makes `tail: &[]` bit-for-bit identical.
fn analytic_planet_density(profile: &PlanetAtmosphere, altitude_m: f64) -> f64 {
    if altitude_m <= profile.ceiling_altitude_m {
        barometric_layer_density(
            profile.specific_gas_constant,
            profile.gravity_m_s2,
            select_atmosphere_layer(profile.layers, altitude_m),
            altitude_m,
        )
    } else {
        let ceiling_layer = select_atmosphere_layer(profile.layers, profile.ceiling_altitude_m);
        let ceiling_density = barometric_layer_density(
            profile.specific_gas_constant,
            profile.gravity_m_s2,
            ceiling_layer,
            profile.ceiling_altitude_m,
        );
        let ceiling_temperature = ceiling_layer.base_temperature_k
            + ceiling_layer.lapse_rate_k_per_m
                * (profile.ceiling_altitude_m - ceiling_layer.base_geopotential_altitude_m);
        let scale_height =
            profile.specific_gas_constant * ceiling_temperature / profile.gravity_m_s2;
        ceiling_density * (-(altitude_m - profile.ceiling_altitude_m) / scale_height).exp()
    }
}

/// Gauss variational equations in RSW frame.
/// Returns (da/dt, de/dt, di/dt, dRAAN/dt, domega/dt, dM/dt)
pub fn gauss_variational_equations(
    elements: OrbitalElements,
    mu: f64,
    perturbing_accel_rsw: Vec3,
) -> Option<(f64, f64, f64, f64, f64, f64)> {
    let a = elements.semi_major_axis;
    let e = elements.eccentricity;
    let i = elements.inclination;
    let omega = elements.argument_of_periapsis;
    let nu = elements.true_anomaly;
    if !finite(&[a, e, i, omega, nu, mu])
        || mu <= 0.0
        || a <= 0.0
        || !(0.0..1.0).contains(&e)
        || !vec3_finite(perturbing_accel_rsw)
    {
        return None;
    }
    let ar = perturbing_accel_rsw.x;
    let as_ = perturbing_accel_rsw.y;
    let aw = perturbing_accel_rsw.z;
    let n = (mu / (a * a * a)).sqrt();
    let p = a * (1.0 - e * e);
    if p <= 0.0 {
        return None;
    }
    let r = p / (1.0 + e * nu.cos());
    let h = (mu * p).sqrt();
    let b = a * (1.0 - e * e).sqrt();
    let theta = omega + nu;
    let da_dt = 2.0 * a * a / h * (e * nu.sin() * ar + (1.0 + e * nu.cos()) * as_);
    let de_dt = 1.0 / h * (p * nu.sin() * ar + ((p + r) * nu.cos() + r * e) * as_);
    let di_dt = r * theta.cos() / h * aw;
    let raan_dot = if i.sin().abs() < EPS {
        0.0
    } else {
        r * theta.sin() / (h * i.sin()) * aw
    };
    let domega_dt = if e < EPS {
        0.0
    } else {
        1.0 / (h * e) * (-p * nu.cos() * ar + (p + r) * nu.sin() * as_)
    } - (if i.sin().abs() < EPS {
        0.0
    } else {
        r * theta.sin() * i.cos() / (h * i.sin()) * aw
    });
    let dm_dt = if e < EPS {
        n + b / (h * a) * (-2.0 * r * ar + (p + r) * as_)
    } else {
        n + b / (h * a * e) * ((p * nu.cos() - 2.0 * r * e) * ar - (p + r) * nu.sin() * as_)
    };
    Some((da_dt, de_dt, di_dt, raan_dot, domega_dt, dm_dt))
}

/// Simplified tilted-dipole geomagnetic field in ECEF coordinates.
/// Returns B in Tesla. Uses IGRF-13 approximate dipole coefficients.
pub fn igrf_tilted_dipole(position_ecef: Vec3, epoch_year: f64) -> Option<Vec3> {
    if !vec3_finite(position_ecef)
        || !epoch_year.is_finite()
        || !(1900.0..=2100.0).contains(&epoch_year)
    {
        return None;
    }
    let r = vec3_to_rapier(position_ecef);
    let r_mag = r.length();
    if r_mag < EPS {
        return None;
    }
    let g10 = -29404.5e-9 + 10.5e-9 * (epoch_year - 2020.0);
    let g11 = -1450.7e-9 + 7.7e-9 * (epoch_year - 2020.0);
    let h11 = 4652.9e-9 + (-25.1e-9) * (epoch_year - 2020.0);
    let a_e3 = 6_371_200.0_f64.powi(3);
    let m = crate::math::Vector3f64::new(g11 * a_e3, h11 * a_e3, g10 * a_e3);
    let r_hat = r / r_mag;
    let m_dot_r = m.dot(r_hat);
    let b = (r_hat * (3.0 * m_dot_r) - m) / (r_mag * r_mag * r_mag);
    Some(vec3_from_rapier(b))
}

pub fn j2_acceleration(position: Vec3, mu: f64, equatorial_radius: f64, j2: f64) -> Option<Vec3> {
    if !vec3_finite(position)
        || !finite(&[mu, equatorial_radius, j2])
        || mu <= 0.0
        || equatorial_radius <= 0.0
    {
        return None;
    }
    let r = vec3_to_rapier(position);
    let radius = r.length();
    if radius <= EPS {
        return None;
    }
    let z2_r2 = (r.z * r.z) / (radius * radius);
    let factor = 1.5 * j2 * mu * equatorial_radius * equatorial_radius / radius.powi(5);
    Some(Vec3 {
        x: factor * r.x * (5.0 * z2_r2 - 1.0),
        y: factor * r.y * (5.0 * z2_r2 - 1.0),
        z: factor * r.z * (5.0 * z2_r2 - 3.0),
    })
}

pub fn j2_j3_j4_acceleration(
    position: Vec3,
    mu: f64,
    equatorial_radius: f64,
    j2: f64,
    j3: f64,
    j4: f64,
) -> Option<Vec3> {
    let a_j2 = j2_acceleration(position, mu, equatorial_radius, j2)?;
    let a_j3 = j3_acceleration(position, mu, equatorial_radius, j3)?;
    let a_j4 = j4_acceleration(position, mu, equatorial_radius, j4)?;
    Some(Vec3 {
        x: a_j2.x + a_j3.x + a_j4.x,
        y: a_j2.y + a_j3.y + a_j4.y,
        z: a_j2.z + a_j3.z + a_j4.z,
    })
}

/// Third zonal harmonic (pear-shape) perturbation of the two-body acceleration.
///
/// With `s = z/r`, `r = |r|` and `Re = equatorial_radius`, the J3 term of the
/// geopotential is `U3 = -mu*J3*Re^3*r^-4*P3(s)` with `P3(s) = (5s^3 - 3s)/2`.
/// The acceleration is `grad(U3)`, the same convention `j2_acceleration` and
/// `j4_acceleration` use in this file (a finite-difference check of
/// `grad(U2)`/`grad(U3)`/`grad(U4)` against these three functions is the
/// reference; the J2 and J4 terms reproduce the standard textbook forms).
///
/// ```text
/// factor = 0.5 * J3 * mu * Re^3 / r^5
/// a_x    = factor * (x/r) * s * (35 s^2 - 15)
/// a_y    = factor * (y/r) * s * (35 s^2 - 15)
/// a_z    = factor * (3 - 30 s^2 + 35 s^4)
/// ```
///
/// `J3` keeps the caller's sign: Earth's `J3` is negative, and a negative `J3`
/// must pull a northern test mass towards the (more massive) southern
/// hemisphere, which the `a_z` form above does at `s = 1`.
pub fn j3_acceleration(position: Vec3, mu: f64, equatorial_radius: f64, j3: f64) -> Option<Vec3> {
    if !vec3_finite(position)
        || !finite(&[mu, equatorial_radius, j3])
        || mu <= 0.0
        || equatorial_radius <= 0.0
    {
        return None;
    }
    let r = vec3_to_rapier(position);
    let radius = r.length();
    if radius <= EPS {
        return None;
    }
    let s = r.z / radius;
    let s2 = s * s;
    let factor = 0.5 * j3 * mu * equatorial_radius.powi(3) / radius.powi(5);
    Some(Vec3 {
        x: factor * (r.x / radius) * s * (35.0 * s2 - 15.0),
        y: factor * (r.y / radius) * s * (35.0 * s2 - 15.0),
        z: factor * (3.0 - 30.0 * s2 + 35.0 * s2 * s2),
    })
}

pub fn j4_acceleration(position: Vec3, mu: f64, equatorial_radius: f64, j4: f64) -> Option<Vec3> {
    if !vec3_finite(position)
        || !finite(&[mu, equatorial_radius, j4])
        || mu <= 0.0
        || equatorial_radius <= 0.0
    {
        return None;
    }
    let r = vec3_to_rapier(position);
    let radius = r.length();
    if radius <= EPS {
        return None;
    }
    let z2_r2 = (r.z * r.z) / (radius * radius);
    let z4_r4 = z2_r2 * z2_r2;
    let factor = 0.625 * j4 * mu * equatorial_radius.powi(4) / radius.powi(7);
    Some(Vec3 {
        x: factor * r.x * (3.0 - 42.0 * z2_r2 + 63.0 * z4_r4),
        y: factor * r.y * (3.0 - 42.0 * z2_r2 + 63.0 * z4_r4),
        z: factor * r.z * (15.0 - 70.0 * z2_r2 + 63.0 * z4_r4),
    })
}

pub fn sagnac_phase_rate(area: f64, angular_rate: f64, wavelength: f64) -> Option<f64> {
    if !finite(&[area, angular_rate, wavelength]) || wavelength <= 0.0 {
        return None;
    }
    Some(8.0 * PI * area * angular_rate / (wavelength * SPEED_OF_LIGHT))
}

/// Secular J2 rates of the node and the argument of perigee (rad/s):
/// `raan_dot = -1.5·J2·n·(Re/p)²·cos i` and
/// `argp_dot = 0.75·J2·n·(Re/p)²·(5cos²i - 1)`, with `p = a(1 - e²)`.
///
/// `mean_motion_dot` is **always returned as `0.0`**: the J2 secular drift of
/// the mean motion is not modelled here (it is a reserved ABI report field, see
/// `ffi::types::physics::Sgp4SecularRates`).
pub fn sgp4_j2_secular_rates(
    semi_major_axis: f64,
    eccentricity: f64,
    inclination: f64,
    mean_motion: f64,
    equatorial_radius: f64,
    j2: f64,
) -> Option<Sgp4SecularRates> {
    if !finite(&[
        semi_major_axis,
        eccentricity,
        inclination,
        mean_motion,
        equatorial_radius,
        j2,
    ]) || semi_major_axis <= 0.0
        || !(0.0..1.0).contains(&eccentricity)
    {
        return None;
    }
    let p = semi_major_axis * (1.0 - eccentricity * eccentricity);
    let factor = 1.5 * j2 * mean_motion * (equatorial_radius / p).powi(2);
    Some(Sgp4SecularRates {
        mean_motion_dot: 0.0,
        raan_dot: -factor * inclination.cos(),
        argument_of_perigee_dot: 0.5 * factor * (5.0 * inclination.cos().powi(2) - 1.0),
    })
}

/// Default solar-activity sensitivity of the atmospheric density, per sfu (solar
/// flux unit): the default `alpha` of [`solar_activity_density_correction`].
///
/// What it reproduces: a swing from a quiet 70 sfu
/// ([`SOLAR_ACTIVITY_QUIET_F107`]) to an active 200 sfu multiplies the density by
/// `exp(0.018 * 130) = 10.4`, which is the order of the density response a
/// Jacchia-style model gives at 400 km. It is a **crude single-alpha proxy** for
/// such a model, not one: the real response grows with altitude (a Jacchia/DTM
/// profile moves a few tens of percent at 200 km and about an order of magnitude
/// at 400 km), while one scalar alpha applies the *same* factor at every
/// altitude. The value is therefore calibrated at 400 km and over-predicts the
/// response below it.
///
/// It is only a default: a caller may override it - with an altitude-weighted
/// alpha, a per-scene fit, or `0.0` for "no solar modulation" - instead of
/// editing this constant.
pub const SOLAR_ACTIVITY_ALPHA_PER_SFU: f64 = 0.018;

/// Quiet-Sun reference solar flux (sfu) the default alpha of
/// [`SOLAR_ACTIVITY_ALPHA_PER_SFU`] is calibrated against.
///
/// 70 sfu is the conventional quiet-Sun value (F10.7 runs from roughly 65 sfu at
/// solar minimum to roughly 250 sfu at solar maximum), so a scene that only cares
/// about "how active is the Sun today" can call
/// [`solar_activity_density_correction`] with `f107_ref = SOLAR_ACTIVITY_QUIET_F107`.
pub const SOLAR_ACTIVITY_QUIET_F107: f64 = 70.0;

/// Atmospheric density correction for solar activity (F10.7 proxy).
/// Simplified: density = rho_0 * exp(alpha * (F10.7 - F10.7_ref))
///
/// `alpha` is the density sensitivity in `1/sfu`;
/// [`SOLAR_ACTIVITY_ALPHA_PER_SFU`] is the documented default. `alpha == 0.0` (or
/// `f107 == f107_ref`) returns the base density exactly, and non-finite input is
/// rejected with `None`.
pub fn solar_activity_density_correction(
    base_density: f64,
    f107: f64,
    f107_ref: f64,
    alpha: f64,
) -> Option<f64> {
    if !finite(&[base_density, f107, f107_ref, alpha]) || base_density < 0.0 {
        return None;
    }
    Some(base_density * (alpha * (f107 - f107_ref)).exp())
}

pub fn solar_radiation_pressure_acceleration(
    sun_direction: Vec3,
    solar_flux: f64,
    reflectivity: f64,
    area: f64,
    mass: f64,
) -> Option<Vec3> {
    if !vec3_finite(sun_direction)
        || !finite(&[solar_flux, reflectivity, area, mass])
        || solar_flux < 0.0
        || reflectivity < 0.0
        || area < 0.0
        || mass <= 0.0
    {
        return None;
    }
    let dir = vec3_to_rapier(sun_direction).try_normalize()?;
    Some(vec3_from_rapier(
        dir * (solar_flux / SPEED_OF_LIGHT * reflectivity * area / mass),
    ))
}
