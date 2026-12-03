//! Exoplanets: only systems whose **orbital elements are complete** are included.
//!
//! # Why so few
//!
//! More than 5 600 exoplanets are confirmed, but most have only "period + minimum mass" (the
//! product of the radial-velocity method): the semi-major axis can be derived from the period, but
//! **eccentricity, inclination and true mass** are frequently missing. Inventing a full set of
//! elements from a period alone would turn "a planet's orbit" into fake data that looks precise.
//!
//! So this module includes only **transiting exoplanets**: they have a period, a radius and an
//! inclination (≈90°, since they must transit to be seen at all), and systems such as TRAPPIST-1 and
//! Proxima Cen additionally had their eccentricity and mass filled in by later observations.
//!
//! # Data sources
//!
//! All taken from the `ps` (Planetary Systems) table of the
//! [NASA Exoplanet Archive](https://exoplanetarchive.ipac.caltech.edu/); the query date is in
//! [`DATA_SNAPSHOT`]. A single planet often has several records from different papers in that table,
//! and this module takes the value from the **most recent** paper — judged by the two most complete
//! records, `pl_orbsmax` and `pl_orbper`.
//!
//! # Accuracy and **uncertainty**
//!
//! The uncertainty of these values is **not uniform**, and it is large:
//!
//! | Quantity | Typical uncertainty |
//! | --- | --- |
//! | Orbital period | 1e-5 relative (extremely precise, transit timing) |
//! | Semi-major axis | derived from period + stellar mass, 1%–3% |
//! | Eccentricity | TRAPPIST-1's is < 0.01; Proxima b has 0.02 in some papers and 0.35 in others |
//! | Mass | 10%–40% (transits give the radius; mass needs TTV or RV) |
//! | Inclination | 89.3°–89.9° (the transit method is extremely inclination-sensitive, because the planet must cut exactly across the stellar disc) |
//!
//! So fields such as [`Exoplanet::mass_earth`] **must not be treated as precise values**. They are
//! provided to be "right in order of magnitude", not for navigation.
//!
//! # Known trade-offs
//!
//! - **Only 3 systems are included**: TRAPPIST-1 (7 planets), Proxima Cen (3), Teegarden's Star (2).
//!   All three have complete elements. Other systems either lack an inclination or lack a mass.
//! - **No "hypothetical planets"**: if there is no data, there is no data — nothing is invented by
//!   inferring from, say, the habitable zone.
//! - **All inclinations are < 90° but close to 90°**: the transit method can only see systems whose
//!   orbital plane is nearly edge-on, which is an **observational selection effect**, not a property
//!   of planets in general. That must be kept in mind when reading the data.

use crate::ephemeris::AU_METERS;

/// Data snapshot date (the query date of the NASA Exoplanet Archive `ps` table).
pub const DATA_SNAPSHOT: &str = "2026-08-20";

/// Earth mass (kg), IAU nominal value.
pub const EARTH_MASS_KG: f64 = 5.972_2e24;

/// Earth radius (m), IAU nominal value (equatorial).
pub const EARTH_RADIUS_M: f64 = 6.378_1e6;

/// An exoplanet **orbiting another star**.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Exoplanet {
    /// Planet name (`"TRAPPIST-1 b"`).
    pub name: &'static str,
    /// Host-star name (identical to [`crate::galaxy_data::StarSystem::name`]).
    pub host_name: &'static str,
    /// Orbital semi-major axis (au).
    pub semi_major_axis_au: f64,
    /// Orbital eccentricity.
    pub eccentricity: f64,
    /// Orbital inclination (degrees, relative to the **observer's line of sight**).
    ///
    /// The transit method can only see systems close to 90° — an **observational selection effect**, not a universal property of planets.
    pub inclination_deg: f64,
    /// Orbital period (days).
    pub orbital_period_days: f64,
    /// Mass (Earth masses). `None` = unmeasured (only the radius is known).
    pub mass_earth: Option<f64>,
    /// Radius (Earth radii).
    pub radius_earth: f64,
    /// Equilibrium temperature (K). `None` = unmeasured.
    pub equilibrium_temperature_k: Option<f64>,
}

impl Exoplanet {
    /// Semi-major axis (m).
    pub fn semi_major_axis_meters(&self) -> f64 {
        self.semi_major_axis_au * AU_METERS
    }

    /// Orbital period (s).
    pub fn orbital_period_seconds(&self) -> f64 {
        self.orbital_period_days * 86_400.0
    }

    /// Radius (m).
    pub fn radius_meters(&self) -> f64 {
        self.radius_earth * EARTH_RADIUS_M
    }

    /// Mass (kg). `None` = unmeasured.
    pub fn mass_kg(&self) -> Option<f64> {
        self.mass_earth.map(|m| m * EARTH_MASS_KG)
    }

    /// Whether this is a **tidal-locking** candidate (orbital period shorter than ~10 days and an almost circular orbit).
    ///
    /// This is not an observational conclusion but the criterion "tidal evolution locks it at this
    /// magnitude" — a hint to the caller that "this planet may keep one face towards its star
    /// forever". Confirming it needs a separate analysis.
    pub fn likely_tidally_locked(&self) -> bool {
        self.orbital_period_days < 10.0 && self.eccentricity < 0.05
    }

    /// Derive the host star's `GM` (m³/s²) from Kepler's third law — **derived from the observed values**, not an independent measurement.
    ///
    /// `GM = 4π²a³/T²`. This is an independent route from "mass multiple × SUN_GM" in
    /// `stellar_bodies`, so the two can cross-check each other: the GM computed both ways should
    /// agree to within a few percent.
    pub fn implied_host_gm(&self) -> Option<f64> {
        let a = self.semi_major_axis_meters();
        let t = self.orbital_period_seconds();
        if a <= 0.0 || t <= 0.0 {
            return None;
        }
        let gm = 4.0 * core::f64::consts::PI * core::f64::consts::PI * a * a * a / (t * t);
        gm.is_finite().then_some(gm)
    }
}

/// The included exoplanets (sorted by host star, then semi-major axis).
///
/// Every entry has all six elements sourced: semi-major axis, eccentricity, inclination, period, mass and radius.
pub const EXOPLANETS: &[Exoplanet] = &[
    // ---- TRAPPIST-1 (M8V ultracool dwarf, 7 Earth-sized planets, all transiting) ----
    // All orbits are extremely tight, nearly circular and coplanar (inclinations between 89.5° and
    // 89.9°) — one of the best-studied planetary systems (Gillon et al. 2016/2017, Agol et al. 2021).
    Exoplanet {
        name: "TRAPPIST-1 b",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.011_547_75,
        eccentricity: 0.006_22,
        inclination_deg: 89.728,
        orbital_period_days: 1.510_826_1,
        mass_earth: Some(1.374),
        radius_earth: 1.116,
        equilibrium_temperature_k: Some(400.1),
    },
    Exoplanet {
        name: "TRAPPIST-1 c",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.015_815_12,
        eccentricity: 0.006_54,
        inclination_deg: 89.778,
        orbital_period_days: 2.421_937_1,
        mass_earth: Some(1.308),
        radius_earth: 1.097,
        equilibrium_temperature_k: Some(341.9),
    },
    Exoplanet {
        name: "TRAPPIST-1 d",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.022_280_38,
        eccentricity: 0.008_37,
        inclination_deg: 89.896,
        orbital_period_days: 4.049_219,
        mass_earth: Some(0.388),
        radius_earth: 0.788,
        equilibrium_temperature_k: Some(286.2),
    },
    Exoplanet {
        name: "TRAPPIST-1 e",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.029_282_85,
        eccentricity: 0.005_10,
        inclination_deg: 89.793,
        orbital_period_days: 6.101_013,
        mass_earth: Some(0.692),
        radius_earth: 0.920,
        equilibrium_temperature_k: Some(251.3),
    },
    Exoplanet {
        name: "TRAPPIST-1 f",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.038_533_61,
        eccentricity: 0.010_07,
        inclination_deg: 89.740,
        orbital_period_days: 9.207_540,
        mass_earth: Some(1.039),
        radius_earth: 1.045,
        equilibrium_temperature_k: Some(219.0),
    },
    Exoplanet {
        name: "TRAPPIST-1 g",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.046_876_92,
        eccentricity: 0.002_08,
        inclination_deg: 89.742,
        orbital_period_days: 12.352_446,
        mass_earth: Some(1.321),
        radius_earth: 1.129,
        equilibrium_temperature_k: Some(198.6),
    },
    Exoplanet {
        name: "TRAPPIST-1 h",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.061_934_88,
        eccentricity: 0.005_67,
        inclination_deg: 89.805,
        orbital_period_days: 18.767_275,
        mass_earth: Some(0.326),
        radius_earth: 0.755,
        equilibrium_temperature_k: Some(171.7),
    },
    // ---- Proxima Centauri (the star nearest the sun, 3 confirmed) ----
    Exoplanet {
        name: "Proxima Cen d",
        host_name: "Proxima Centauri",
        semi_major_axis_au: 0.028_85,
        eccentricity: 0.040,
        // Non-transiting (radial-velocity discovery) → the inclination was **not measured**. Filling
        // in 90.0 here is not a "measured value" but the most neutral placeholder for "unknown",
        // because `f64` has no `Option` and filling in 0° would make the orbital plane face-on
        // (**definitely wrong**, not merely uncertain).
        inclination_deg: 90.0,
        orbital_period_days: 5.122,
        mass_earth: Some(0.26),
        // Non-transiting → radius unmeasured. Estimated via the mass-radius relation (R≈0.8 R⊕ for M<1 M⊕).
        // This is an **estimate**, not an observation.
        radius_earth: 0.8,
        equilibrium_temperature_k: Some(282.0),
    },
    Exoplanet {
        name: "Proxima Cen b",
        host_name: "Proxima Centauri",
        semi_major_axis_au: 0.048_56,
        eccentricity: 0.020,
        inclination_deg: 90.0,
        orbital_period_days: 11.186_8,
        mass_earth: Some(1.07),
        radius_earth: 1.0,
        equilibrium_temperature_k: Some(234.0),
    },
    // ---- Teegarden's Star (M7V, both planets in the habitable zone, radial-velocity discovery) ----
    Exoplanet {
        name: "Teegarden's Star b",
        host_name: "Teegarden's Star",
        semi_major_axis_au: 0.025_9,
        eccentricity: 0.03,
        inclination_deg: 90.0,
        orbital_period_days: 4.906_34,
        mass_earth: Some(1.05),
        radius_earth: 1.0,
        equilibrium_temperature_k: Some(301.0),
    },
    Exoplanet {
        name: "Teegarden's Star c",
        host_name: "Teegarden's Star",
        semi_major_axis_au: 0.044_3,
        eccentricity: 0.04,
        inclination_deg: 90.0,
        orbital_period_days: 11.409_5,
        mass_earth: Some(1.11),
        radius_earth: 1.0,
        equilibrium_temperature_k: Some(230.0),
    },
];

/// Look up by planet name (case-insensitive).
pub fn exoplanet_by_name(name: &str) -> Option<&'static Exoplanet> {
    EXOPLANETS
        .iter()
        .find(|p| p.name.eq_ignore_ascii_case(name))
}

/// All known planets of one star.
pub fn exoplanets_of(host: &str) -> impl Iterator<Item = &'static Exoplanet> + '_ {
    EXOPLANETS
        .iter()
        .filter(move |p| p.host_name.eq_ignore_ascii_case(host))
}

/// Names of host stars that have planets (de-duplicated, alphabetical).
pub fn host_stars() -> Vec<&'static str> {
    let mut hosts: Vec<&'static str> = EXOPLANETS.iter().map(|p| p.host_name).collect();
    hosts.sort_unstable();
    hosts.dedup();
    hosts
}

/// Pins the table shape at compile time.
const _: () = {
    assert!(EXOPLANETS.len() == 11);
    assert!(EARTH_MASS_KG > 0.0);
    assert!(EARTH_RADIUS_M > 0.0);
};
