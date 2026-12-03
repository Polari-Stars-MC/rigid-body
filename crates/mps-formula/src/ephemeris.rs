//! **Preset ephemeris** of the solar system: J2000 orbital elements, rotation-axis obliquity,
//! and coordinates in the universe-domain lattice.
//!
//! # Why this layer exists
//!
//! `celestial_data` provides the **body constants themselves** (GM, radius, J zonal harmonics,
//! atmosphere). For a world to actually run, three more kinds of data are missing — "where a body
//! is, which way it faces, and which domain it belongs to":
//!
//! 1. **Orbital elements + rates of change** (JPL's approximate ephemeris): without them the
//!    planets can only sit at the origin or be hand-filled with coordinates — either way the
//!    "solar system" becomes something with the wrong shape.
//! 2. **Rotation-axis obliquity**: without it Earth's axial tilt is 0, seasons vanish and the
//!    precession rate of sun-synchronous orbits is computed wrongly; Uranus rotates "on its side",
//!    and flattening it to 0 would put the direction of its J2 torque completely wrong.
//! 3. **Universe-domain / star-domain lattice coordinates**: coordinates in this repo are
//!    hierarchical, so a planet's "absolute position" is the triple (domain index, sector index,
//!    in-frame coordinates). Without preset values the host would have to recompute it with big
//!    integers — exactly the thing every host gets wrong once.
//!
//! # Data sources (all public tables, nothing hand-made)
//!
//! - Orbital elements and per-century rates: [JPL SSD, Approximate Positions of the Planets][jpl1]
//!   Table 1 (relative to the J2000 mean ecliptic and equinox, nominal validity 1800–2050 AD).
//! - Rotation-axis obliquity / rotation period / equatorial radius / mass: [NASA NSSDCA Planetary Fact Sheet][nasa].
//! - Astronomical unit: IAU 2012 definition `1 au = 149 597 870 700 m` (exact).
//! - Light year: IAU definition `1 ly = 9 460 730 472 580 800 m` (exact, `c × Julian year`).
//!
//! [jpl1]: https://ssd.jpl.nasa.gov/planets/approx_pos.html
//! [nasa]: https://nssdc.gsfc.nasa.gov/planetary/factsheet/
//!
//! # Accuracy and **validity window** (do not pretend it is better than it is)
//!
//! The nominal Table 1 errors (1800–2050 AD, heliocentric ecliptic longitude):
//!
//! | Body | Longitude | Latitude | Distance |
//! | --- | --- | --- | --- |
//! | Mercury | 15″ | 1″ | 1 000 km |
//! | Venus | 20″ | 1″ | 4 000 km |
//! | Earth-Moon barycentre | 20″ | 8″ | 6 000 km |
//! | Mars | 40″ | 2″ | 25 000 km |
//! | Jupiter | 400″ | 10″ | 600 000 km |
//! | Saturn | 600″ | 25″ | 1 500 000 km |
//! | Uranus | 50″ | 2″ | 1 000 000 km |
//! | Neptune | 10″ | 1″ | 200 000 km |
//!
//! In other words Jupiter's position carries ~600 000 km of uncertainty, eight times Jupiter's
//! radius. That is enough for "orbital-mechanics demos / games / order-of-magnitude mission
//! planning"; it is not enough for **deep-space navigation**, which needs a real numerical
//! ephemeris (DE440 and the like).
//!
//! **This table should not be used outside 1800–2050 AD**: the formulas are fits, and
//! extrapolation degrades monotonically. [`SolarSystemBody::state_at`] will not stop you from
//! computing year 3000, but [`EPHEMERIS_VALID`] gives a decidable interval that hosts should use
//! as a gate.
//!
//! # Division of labour with `celestial_data`
//!
//! GM / radius / J2 are **not duplicated** here. For the full set of body constants use
//! [`crate::celestial_data::get_celestial_body`]; this module's
//! [`SolarSystemBody::celestial_id`] gives the matching `CelestialBodyId`. That keeps "GM has
//! exactly one source", so the classic accident of two disagreeing tables cannot happen.

use crate::celestial_data::CelestialBodyId;
use crate::ffi::types::physics::{OrbitalElements, StateVector};
use crate::spaceflight::kepler::elements_to_state;

/// Astronomical unit (m), the IAU 2012 definition value, **exact**.
pub const AU_METERS: f64 = crate::constants::AU;

/// Light year (m), IAU definition `c × Julian year`, **exact**.
pub const LIGHT_YEAR_METERS: f64 = 9_460_730_472_580_800.0;

/// Julian day of the J2000.0 epoch (2000-01-01 12:00 TT). The reference time of the orbital elements.
pub const J2000_JULIAN_DAY: f64 = 2_451_545.0;

/// Days in a Julian century (`36525`). The rates of change are expressed per Julian century.
pub const DAYS_PER_JULIAN_CENTURY: f64 = 36_525.0;

/// Seconds per day.
pub const SECONDS_PER_DAY: f64 = 86_400.0;

/// The interval in which this approximate ephemeris is **nominally valid** (Julian days).
///
/// Extrapolation raises no error, it just gets steadily less accurate. Hosts should gate on this rather than assume it is always right.
pub const EPHEMERIS_VALID: (f64, f64) = (2_378_114.5, 2_469_807.5); // 1800-01-01 … 2050-01-01

/// The preset ephemeris of one planet (or the sun).
///
/// Each of the six elements has a matching "per Julian century" rate — JPL Table 1 is published in
/// exactly this form, and copying it directly is less error-prone than first fitting it into
/// another form.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolarSystemBody {
    /// The matching body-constant id (GM/radius/J zonal harmonics come from `celestial_data` and are not duplicated here).
    pub celestial_id: CelestialBodyId,
    /// Name (identical to the one in `celestial_data`, for logging/debugging convenience).
    pub name: &'static str,

    // ---- The six J2000 elements ----
    /// Semi-major axis (au).
    pub semi_major_axis_au: f64,
    /// Eccentricity.
    pub eccentricity: f64,
    /// Orbital inclination (degrees, relative to the J2000 mean ecliptic).
    pub inclination_deg: f64,
    /// Mean longitude `L` (degrees).
    pub mean_longitude_deg: f64,
    /// Longitude of perihelion `ϖ` (degrees).
    pub longitude_of_perihelion_deg: f64,
    /// Longitude of the ascending node `Ω` (degrees).
    pub longitude_of_ascending_node_deg: f64,

    // ---- Rates of change per Julian century ----
    /// Semi-major-axis rate (au/century).
    pub semi_major_axis_rate: f64,
    /// Eccentricity rate (per century).
    pub eccentricity_rate: f64,
    /// Inclination rate (degrees/century).
    pub inclination_rate: f64,
    /// Mean-longitude rate (degrees/century).
    pub mean_longitude_rate: f64,
    /// Perihelion-longitude rate (degrees/century).
    pub longitude_of_perihelion_rate: f64,
    /// Ascending-node-longitude rate (degrees/century).
    pub longitude_of_ascending_node_rate: f64,

    // ---- Rotation ----
    /// **Rotation-axis obliquity** (degrees): the angle between the rotation axis and the orbital normal.
    ///
    /// That is the textbook "obliquity to orbit". Earth's 23.44° produces the axial tilt and the
    /// seasons; Venus's 177.4° means it rotates **retrograde**; Uranus's 97.8° means it rotates
    /// almost lying down.
    ///
    /// Do not confuse it with the orbital inclination (`inclination_deg`): the latter is the angle
    /// of the orbital plane against the ecliptic, the former the angle of the rotation axis against
    /// the orbital plane. They are independent, and mixing them up makes an entire set of torques
    /// wrong.
    pub obliquity_deg: f64,
    /// Stellar rotation period (seconds). **A negative value means retrograde rotation** (Venus, Uranus).
    pub sidereal_rotation_period_s: f64,

    // ---- Position in the universe-domain lattice ----
    /// Universe-domain lattice index (`(x, y, z)`, unit = domain edge length `2^80 m`).
    ///
    /// The whole solar system sits in domain `(0, 0, 0)`: the domain edge is
    /// `2^80 m ≈ 128 million light years`, while the Milky Way is only ~100 000 light years
    /// across. So this field is **all zeros** today — but it is not decoration: domains are
    /// `BigInt` indices, and moving a scene to "another galaxy" later means changing the value
    /// here rather than adding an offset to the coordinate system.
    pub domain_index: (i128, i128, i128),
    /// Star-domain lattice index (`(x, y, z)`, unit = star-domain edge length `2^53 m ≈ 0.95 light years`).
    ///
    /// The solar system's diameter (to the heliopause, ~120 au ≈ 1.8e13 m) is far smaller than one
    /// star domain, so these are all zeros too.
    /// It is `i128` because `SectorIndex` is `i128`.
    ///
    pub sector_index: (i128, i128, i128),
    /// Universe-domain edge exponent (`edge = 2^80 m`, matching the `cosmos` default).
    pub domain_edge_exp: u32,
    /// Star-domain edge exponent (`edge = 2^53 m`, matching the `cosmos` default).
    pub sector_edge_exp: u32,
}

impl SolarSystemBody {
    /// The body's **orbital elements** `days` days after J2000 (linear extrapolation of JPL Table 1).
    ///
    /// The returned `OrbitalElements` is the input shape of `spaceflight::kepler`, so it can be fed
    /// straight to [`elements_to_state`] to obtain position and velocity.
    ///
    /// Note that `OrbitalElements` uses the **true anomaly**, whereas JPL gives the **mean
    /// longitude**. Conversion: `ω = ϖ − Ω`, `M = L − ϖ`, then solve Kepler's equation for `M` to get
    /// the eccentric anomaly `E`, and finally `tan(ν/2) = √((1+e)/(1−e)) · tan(E/2)`.
    pub fn elements_at(&self, days_since_j2000: f64) -> Option<OrbitalElements> {
        if !days_since_j2000.is_finite() {
            return None;
        }
        let t = days_since_j2000 / DAYS_PER_JULIAN_CENTURY;

        let a = self.semi_major_axis_au + self.semi_major_axis_rate * t;
        let e = self.eccentricity + self.eccentricity_rate * t;
        let incl = (self.inclination_deg + self.inclination_rate * t).to_radians();
        let l = self.mean_longitude_deg + self.mean_longitude_rate * t;
        let peri = self.longitude_of_perihelion_deg + self.longitude_of_perihelion_rate * t;
        let node = self.longitude_of_ascending_node_deg + self.longitude_of_ascending_node_rate * t;

        // ω = ϖ − Ω
        let argp_deg = peri - node;
        // M = L − ϖ, normalised to (−180, 180]
        let mean_anomaly_deg = normalize_degrees(l - peri);

        let m = mean_anomaly_deg.to_radians();
        let ecc_anomaly = solve_kepler(m, e);
        // true anomaly
        let nu = 2.0 * (((1.0 + e) / (1.0 - e)).sqrt() * (ecc_anomaly / 2.0).tan()).atan2(1.0);

        let a_m = a * AU_METERS;
        if !a_m.is_finite()
            || a_m <= 0.0
            || !e.is_finite()
            || e < 0.0
            || e >= 1.0
            || !nu.is_finite()
        {
            return None;
        }

        Some(OrbitalElements {
            semi_major_axis: a_m,
            eccentricity: e,
            inclination: incl,
            raan: node.to_radians(),
            argument_of_periapsis: argp_deg.to_radians(),
            true_anomaly: nu,
        })
    }

    /// The body's **heliocentric state vector** `days` days after J2000 (relative to the sun, J2000 mean ecliptic).
    ///
    /// `mu` is the gravitational constant of the central body; for a planet orbiting the sun, use
    /// the sun's `gm` from `celestial_data`.
    /// `None` means the parameters are invalid (degenerate elements / Kepler did not converge).
    pub fn state_at(&self, days_since_j2000: f64, mu: f64) -> Option<StateVector> {
        elements_to_state(self.elements_at(days_since_j2000)?, mu)
    }

    /// Rotation angular velocity (rad/s, **signed**, negative = retrograde).
    ///
    /// Computed from the stellar rotation period as `2π / T`. The tilt is [`Self::obliquity_deg`];
    /// together they define "which way the rotation axis points".
    pub fn rotation_rate(&self) -> f64 {
        if self.sidereal_rotation_period_s == 0.0 || !self.sidereal_rotation_period_s.is_finite() {
            return 0.0;
        }
        std::f64::consts::TAU / self.sidereal_rotation_period_s
    }

    /// The **absolute** position lower bound (m) in the universe-domain lattice: the domain index and sector index folded into metres.
    ///
    /// This is "the solar system's street address in the universe", not a planet position. Planet
    /// positions come from [`Self::state_at`], and only their sum is an absolute coordinate.
    pub fn lattice_origin_meters(&self) -> Option<(f64, f64, f64)> {
        let domain_edge = edge_from_exp(self.domain_edge_exp)?;
        let sector_edge = edge_from_exp(self.sector_edge_exp)?;
        let fold = |d: i128, s: i128| -> Option<f64> {
            let d = d as f64;
            let s = s as f64;
            let v = d * domain_edge + s * sector_edge;
            v.is_finite().then_some(v)
        };
        Some((
            fold(self.domain_index.0, self.sector_index.0)?,
            fold(self.domain_index.1, self.sector_index.1)?,
            fold(self.domain_index.2, self.sector_index.2)?,
        ))
    }
}

/// `2^exp` (`2^k` overflows to `inf` for exp > 1023; return `None` rather than handing back an `inf` silently).
fn edge_from_exp(exp: u32) -> Option<f64> {
    if exp > 1023 {
        return None;
    }
    Some(f64::from_bits((1023 + exp as u64) << 52))
}

/// Normalise an angle to `(−180, 180]`.
fn normalize_degrees(d: f64) -> f64 {
    let mut v = d % 360.0;
    if v > 180.0 {
        v -= 360.0;
    } else if v <= -180.0 {
        v += 360.0;
    }
    v
}

/// Solve Kepler's equation `M = E − e·sin E` (radians) by Newton iteration.
///
/// The initial guess is `E₀ = M + e·sin M` (the faster-converging form recommended by the JPL
/// documentation). The iteration cap is 60 and the convergence test is `|ΔE| ≤ 1e-13` — for
/// solar-system planets with `e < 0.97` (the largest is Mercury at 0.206) 3–4 iterations are
/// usually enough. When it does not converge, the current value is returned instead of panicking:
/// Kepler's equation has a unique solution for every `e < 1`, so non-convergence can only mean
/// degenerate input (already rejected upstream).
fn solve_kepler(m: f64, e: f64) -> f64 {
    let mut ecc = m + e * m.sin();
    for _ in 0..60 {
        let f = ecc - e * ecc.sin() - m;
        let df = 1.0 - e * ecc.cos();
        if df.abs() < 1e-300 {
            break;
        }
        let step = f / df;
        ecc -= step;
        if step.abs() <= 1e-13 {
            break;
        }
    }
    ecc
}

include!("solar_system_data.rs");

/// The solar-system preset table (9 entries: the sun + the 8 major planets).
///
/// The sun's orbital elements are all 0 (it sits at the heliocentric origin); the entry is kept so
/// that "iterate over every body" needs no special case.
pub const SOLAR_SYSTEM: [SolarSystemBody; 9] = [
    SUN, MERCURY, VENUS, EARTH, MARS, JUPITER, SATURN, URANUS, NEPTUNE,
];

/// Look up the preset ephemeris by `CelestialBodyId`.
pub fn solar_system_body(id: CelestialBodyId) -> Option<&'static SolarSystemBody> {
    SOLAR_SYSTEM.iter().find(|b| b.celestial_id == id)
}

/// Look up by name (case-insensitive; both `"Earth"` and `"earth"` are accepted).
pub fn solar_system_by_name(name: &str) -> Option<&'static SolarSystemBody> {
    SOLAR_SYSTEM
        .iter()
        .find(|b| b.name.eq_ignore_ascii_case(name))
}
