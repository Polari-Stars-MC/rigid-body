//! `spaceflight::perturbation` submodule — orbital perturbations (J2/J3/J4, atmospheric drag, solar radiation pressure, Gauss variational, SGP4 secular, Sagnac, IGRF tilted dipole, solar activity density correction)
//!
//! Split out of the original 2040-line `spaceflight.rs` per OPTIMIZATION.md §N8.
//! See [`super`] for the shared helpers (`finite`, `clamp_unit`,
//! `stumpff_functions`) and numeric constants (`EPS`, `SIGMA`,
//! `SPEED_OF_LIGHT`, `PI`, `TAU`).
//!
//! All public functions keep their `pub fn` names and signatures
//! unchanged; the crate-level `pub use` in `super::mod` keeps the
//! downstream `mps-core::rapier::spaceflight::*` path stable.
//!
//! # Terrestrial atmosphere
//!
//! Two density models live here, and they are deliberately different things:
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
//! * [`atmospheric_density_scale_height`] is the single-layer exponential
//!   `rho = rho0*exp(-(h - h0)/H)`. It is kept **unchanged** for every
//!   non-terrestrial body (Mars, Venus, Titan, ... - whoever has a
//!   `surface_density`/`scale_height` pair in `celestial_data`) and for callers
//!   that supply their own reference pair; a body-specific standard table for
//!   those is future work, not this function's job.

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
    /// Geopotential altitude of the layer base (m).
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
const STANDARD_ATMOSPHERE_UPPER_TABLE: [(f64, f64); 12] = [
    (86_000.0, 6.958e-6),
    (90_000.0, 3.416e-6),
    (100_000.0, 5.604e-7),
    (110_000.0, 9.708e-8),
    (120_000.0, 2.222e-8),
    (150_000.0, 2.076e-9),
    (200_000.0, 2.541e-10),
    (300_000.0, 1.916e-11),
    (400_000.0, 4.628e-12),
    (500_000.0, 1.482e-12),
    (700_000.0, 3.07e-13),
    (1_000_000.0, 3.561e-15),
];

/// Density of one analytic layer evaluated at a geopotential altitude (kg/m^3).
///
/// `geopotential_altitude_m` must lie in `0 ..= 84 852 m`; the caller owns that
/// range check. Implements the barometric formula
/// `T = Tb + L*(H - Hb)` and, for the pressure,
/// `L != 0 -> P = Pb*(Tb/T)^(g0/(R*L))`, `L == 0 -> P = Pb*exp(-g0*(H - Hb)/(R*Tb))`,
/// then `rho = P/(R*T)`.
fn standard_atmosphere_layer_density(geopotential_altitude_m: f64) -> f64 {
    let mut layer = STANDARD_ATMOSPHERE_LAYERS[0];
    for candidate in &STANDARD_ATMOSPHERE_LAYERS[1..] {
        if geopotential_altitude_m < candidate.base_geopotential_altitude_m {
            break;
        }
        layer = *candidate;
    }
    let height_above_base = geopotential_altitude_m - layer.base_geopotential_altitude_m;
    let temperature = layer.base_temperature_k + layer.lapse_rate_k_per_m * height_above_base;
    let pressure = if layer.lapse_rate_k_per_m != 0.0 {
        let exponent = STANDARD_ATMOSPHERE_GRAVITY
            / (STANDARD_ATMOSPHERE_GAS_CONSTANT * layer.lapse_rate_k_per_m);
        layer.base_pressure_pa * (layer.base_temperature_k / temperature).powf(exponent)
    } else {
        layer.base_pressure_pa
            * (-STANDARD_ATMOSPHERE_GRAVITY * height_above_base
                / (STANDARD_ATMOSPHERE_GAS_CONSTANT * layer.base_temperature_k))
                .exp()
    };
    pressure / (STANDARD_ATMOSPHERE_GAS_CONSTANT * temperature)
}

/// Density from the tabulated US76 upper region (kg/m^3), log-linearly
/// interpolated in `(altitude, ln rho)`.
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
    let table = STANDARD_ATMOSPHERE_UPPER_TABLE;
    let last = table.len() - 1;
    let seam_density = standard_atmosphere_layer_density(STANDARD_ATMOSPHERE_LAYER_CEILING_M);
    if altitude_m <= table[0].0 {
        return seam_density;
    }
    // Bracket [segment, segment + 1]; at the top the last segment is continued.
    let mut segment = 0;
    while segment < last - 1 && altitude_m >= table[segment + 1].0 {
        segment += 1;
    }
    let base_altitude = table[segment].0;
    let base_density = if segment == 0 {
        seam_density
    } else {
        table[segment].1
    };
    let top_altitude = table[segment + 1].0;
    let top_density = table[segment + 1].1;
    let fraction = (altitude_m - base_altitude) / (top_altitude - base_altitude);
    base_density * (top_density / base_density).powf(fraction)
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
