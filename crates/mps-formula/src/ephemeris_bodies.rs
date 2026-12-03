//! **Extended members** of the solar system: moons, dwarf planets and major asteroids.
//!
//! # Division of labour with `ephemeris::SOLAR_SYSTEM`
//!
//! - `ephemeris::SOLAR_SYSTEM` holds the 8 major planets **orbiting the sun** (+ the sun) with JPL
//!   orbital elements and per-century rates — that table can compute "where on a given day".
//! - This module holds the moons **orbiting planets**, plus the dwarf planets / asteroids that
//!   **orbit the sun but are not in that table**. They have no elements of the JPL Table 1 kind (that
//!   table stops at the 8 planets), so what is given here is a **mean orbit** (semi-major axis +
//!   period + eccentricity + inclination) + **rotation-axis obliquity** + **lattice coordinates**.
//!
//! Why it is worth separating: planets need a "high-precision ephemeris" (errors of a few tens of
//! arcseconds), whereas moons/dwarf planets are used in this repo as **gravity sources and scene
//! members** — their GM, orbital radius and rotation-axis obliquity matter far more than "the exact
//! position on the J2000 day".
//!
//! # Data sources
//!
//! - Moon orbits and radii: [NASA NSSDCA Planetary Satellite Physical Parameters][jplsat]
//! - Dwarf planets and asteroids: [NASA Planetary Fact Sheet (Dwarf Planets)][nasa]
//! - Rotation-axis obliquity: the same two tables; retrograde rotators such as Venus/Uranus are
//!   expressed with a negative period
//!
//! [jplsat]: https://ssd.jpl.nasa.gov/sats/phys_par/
//! [nasa]: https://nssdc.gsfc.nasa.gov/planetary/factsheet/
//!
//! # Accuracy statement
//!
//! These are **mean orbits**: real orbits have eccentricity, inclination, nodal precession and even
//! resonances (the Laplace resonance of Io-Europa-Ganymede, Titan's eccentricity maintained by
//! Saturn's obliquity). This module does not model any of that — using it to compute "where at a given
//! instant" carries visible error, but it is enough for **gravity sources / frame origins / rotation
//! axes**.
//!
//! Moon orbits are **not constrained by the JPL Table 1 validity window** (that table only covers
//! planets); but the moon data itself is a mean quantity at some epoch, so long extrapolation drifts
//! too.

/// A member **orbiting some parent body** (a moon / a companion of a dwarf planet).
///
/// [`crate::celestial_data::Moon`] is deliberately not reused: that type has only four fields
/// (`gm`/`radius`/`semi_major_axis`/`orbital_period`), with no rotation-axis obliquity, eccentricity
/// or lattice coordinates. Adding fields would touch an existing structure (`celestial_data` is a
/// stable data layer), so a separate table is opened.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrbiterBody {
    /// Name.
    pub name: &'static str,
    /// Parent body name (identical to `celestial_data::CelestialBody.name` or
    /// [`crate::ephemeris::SolarSystemBody::name`]).
    pub parent_name: &'static str,
    /// Gravitational constant `GM` (m³/s²).
    pub gm: f64,
    /// Mean radius (m).
    pub radius: f64,
    /// Orbital semi-major axis (m, measured from the **parent body's centre**).
    pub semi_major_axis: f64,
    /// Orbital eccentricity.
    pub eccentricity: f64,
    /// Orbital period (s). **A negative value means a retrograde orbit** (Triton, for example).
    pub orbital_period: f64,
    /// Orbital inclination (degrees, relative to the parent planet's equatorial plane).
    pub orbital_inclination_deg: f64,
    /// **Rotation-axis obliquity** (degrees, relative to its own orbital normal).
    ///
    /// Most moons are **tidally locked** (their rotation axis almost coincides with the orbital
    /// normal), so values here are close to 0. Exceptions: Iapetus has a clearly tilted rotation axis
    /// (~8°), and Uranus's moons inherit large tilts because their parent planet lies on its side —
    /// that case is **not expressed here** (it is a consequence of the parent frame's orientation,
    /// not a property of the moon itself).
    pub obliquity_deg: f64,
    /// Stellar rotation period (s, negative = retrograde). Tidally locked ⇒ equal to the orbital period.
    pub sidereal_rotation_period_s: f64,
    /// Star-domain lattice index (`(x,y,z)`, unit = star-domain edge length `2^53 m`).
    ///
    /// The whole solar system is in star domain `(0,0,0)`, so moons are all `(0,0,0)` too. The field is
    /// kept for the same reason as for planets: switching galaxies later changes the data, not an
    /// offset added to the coordinate system.
    pub sector_index: (i128, i128, i128),
    /// Star-domain edge exponent (`2^53 m`).
    pub sector_edge_exp: u32,
}

impl OrbiterBody {
    /// Rotation angular velocity (rad/s, signed).
    pub fn rotation_rate(&self) -> f64 {
        if self.sidereal_rotation_period_s == 0.0 || !self.sidereal_rotation_period_s.is_finite() {
            return 0.0;
        }
        core::f64::consts::TAU / self.sidereal_rotation_period_s
    }

    /// Absolute value of the orbital period (s).
    pub fn period(&self) -> f64 {
        self.orbital_period.abs()
    }

    /// Whether the orbit is retrograde.
    pub fn retrograde(&self) -> bool {
        self.orbital_period < 0.0
    }

    /// The orbit's **instantaneous speed** (m/s) under a circular-orbit approximation. Only for magnitude checks and initial velocity.
    pub fn circular_speed(&self) -> Option<f64> {
        if self.semi_major_axis <= 0.0 || self.gm <= 0.0 {
            return None;
        }
        // The circular-orbit speed must use the parent body's GM; the `gm` here is **its own**, so callers
        // should use `circular_speed_around(parent_gm)`.
        None
    }

    /// Circular-orbit speed around the parent body (m/s). `parent_gm` is the parent body's `GM`.
    pub fn circular_speed_around(&self, parent_gm: f64) -> Option<f64> {
        if self.semi_major_axis <= 0.0 || parent_gm <= 0.0 {
            return None;
        }
        let v = (parent_gm / self.semi_major_axis).sqrt();
        v.is_finite().then_some(v)
    }
}

/// A body **orbiting the sun** that is not in `ephemeris::SOLAR_SYSTEM` (dwarf planet / asteroid).
///
/// These have no JPL Table 1 elements, so the six mean orbital elements are given (with no rates).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DwarfPlanet {
    /// Name.
    pub name: &'static str,
    /// Gravitational constant `GM` (m³/s²).
    pub gm: f64,
    /// Mean radius (m).
    pub radius: f64,
    /// Semi-major axis (m).
    pub semi_major_axis: f64,
    /// Eccentricity.
    pub eccentricity: f64,
    /// Orbital inclination (degrees, relative to the ecliptic).
    pub inclination_deg: f64,
    /// Orbital period (s).
    pub orbital_period: f64,
    /// **Rotation-axis obliquity** (degrees, relative to the orbital normal).
    pub obliquity_deg: f64,
    /// Stellar rotation period (s, negative = retrograde).
    pub sidereal_rotation_period_s: f64,
    /// Star-domain lattice index.
    pub sector_index: (i128, i128, i128),
    /// Star-domain edge exponent.
    pub sector_edge_exp: u32,
}

impl DwarfPlanet {
    /// Rotation angular velocity (rad/s).
    pub fn rotation_rate(&self) -> f64 {
        if self.sidereal_rotation_period_s == 0.0 || !self.sidereal_rotation_period_s.is_finite() {
            return 0.0;
        }
        core::f64::consts::TAU / self.sidereal_rotation_period_s
    }

    /// The mean speed of this orbit (m/s) using the sun's `GM`.
    pub fn mean_speed(&self, sun_gm: f64) -> Option<f64> {
        if self.semi_major_axis <= 0.0 {
            return None;
        }
        // Mean-value approximation of the vis-viva equation: circular-orbit speed evaluated at the semi-major axis.
        let v = (sun_gm / self.semi_major_axis).sqrt();
        v.is_finite().then_some(v)
    }
}

/// All members orbiting parent bodies (moons).
pub const ORBITERS: &[OrbiterBody] = &[
    // ---- Earth ----
    OrbiterBody {
        name: "Moon",
        parent_name: "Earth",
        gm: 4.902_869e12,
        radius: 1.737_4e6,
        semi_major_axis: 3.844e8,
        eccentricity: 0.054_9,
        orbital_period: 2.360_592e6,
        orbital_inclination_deg: 5.145,
        // Tidally locked: the rotation-axis obliquity is ~6.68° (relative to the orbital plane) but only
        // 1.54° relative to the ecliptic. The value given here is **relative to the orbital normal**.
        obliquity_deg: 6.68,
        sidereal_rotation_period_s: 2.360_592e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- Mars ----
    OrbiterBody {
        name: "Phobos",
        parent_name: "Mars",
        gm: 7.087e5,
        radius: 1.126_7e4,
        semi_major_axis: 9.376e6,
        eccentricity: 0.015_1,
        orbital_period: 2.755_4e4,
        orbital_inclination_deg: 1.093,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 2.755_4e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Deimos",
        parent_name: "Mars",
        gm: 9.615e4,
        radius: 6.2e3,
        semi_major_axis: 2.346_3e7,
        eccentricity: 0.000_2,
        orbital_period: 1.090_75e5,
        orbital_inclination_deg: 1.788,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.090_75e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- Jupiter (Galilean moons + inner moons) ----
    OrbiterBody {
        name: "Io",
        parent_name: "Jupiter",
        gm: 5.959_916e12,
        radius: 1.821_6e6,
        semi_major_axis: 4.217_0e8,
        eccentricity: 0.004_1,
        orbital_period: 1.528_53e5,
        orbital_inclination_deg: 0.036,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.528_53e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Europa",
        parent_name: "Jupiter",
        gm: 3.202_739e12,
        radius: 1.560_8e6,
        semi_major_axis: 6.711_0e8,
        eccentricity: 0.009_4,
        orbital_period: 3.068_77e5,
        orbital_inclination_deg: 0.466,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 3.068_77e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Ganymede",
        parent_name: "Jupiter",
        gm: 9.887_834e12,
        radius: 2.634_1e6,
        semi_major_axis: 1.070_4e9,
        eccentricity: 0.001_3,
        orbital_period: 6.184_153e5,
        orbital_inclination_deg: 0.177,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 6.184_153e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Callisto",
        parent_name: "Jupiter",
        gm: 7.179_289e12,
        radius: 2.410_3e6,
        semi_major_axis: 1.882_7e9,
        eccentricity: 0.007_4,
        orbital_period: 1.441_931e6,
        orbital_inclination_deg: 0.192,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.441_931e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- Saturn ----
    OrbiterBody {
        name: "Mimas",
        parent_name: "Saturn",
        gm: 2.502_6e9,
        radius: 1.982e5,
        semi_major_axis: 1.855_39e8,
        eccentricity: 0.019_6,
        orbital_period: 8.145_2e4,
        orbital_inclination_deg: 1.574,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 8.145_2e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Enceladus",
        parent_name: "Saturn",
        gm: 7.202_7e9,
        radius: 2.521e5,
        semi_major_axis: 2.379_48e8,
        eccentricity: 0.004_7,
        orbital_period: 1.188_4e5,
        orbital_inclination_deg: 0.009,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.188_4e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Tethys",
        parent_name: "Saturn",
        gm: 4.120_6e9,
        radius: 5.310e5,
        semi_major_axis: 2.946_19e8,
        eccentricity: 0.000_1,
        orbital_period: 1.631_1e5,
        orbital_inclination_deg: 1.091,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.631_1e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Dione",
        parent_name: "Saturn",
        gm: 7.310_9e9,
        radius: 5.610e5,
        semi_major_axis: 3.773_96e8,
        eccentricity: 0.002_2,
        orbital_period: 2.373_2e5,
        orbital_inclination_deg: 0.028,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 2.373_2e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Rhea",
        parent_name: "Saturn",
        gm: 1.539_3e10,
        radius: 7.635e5,
        semi_major_axis: 5.271_08e8,
        eccentricity: 0.001_3,
        orbital_period: 3.903_73e5,
        orbital_inclination_deg: 0.345,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 3.903_73e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Titan",
        parent_name: "Saturn",
        gm: 8.978_1e12,
        radius: 2.574_7e6,
        semi_major_axis: 1.221_87e9,
        eccentricity: 0.028_8,
        orbital_period: 1.378_1e6,
        orbital_inclination_deg: 0.348,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.378_1e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Iapetus",
        parent_name: "Saturn",
        gm: 1.205_4e11,
        radius: 7.344e5,
        semi_major_axis: 3.560_82e9,
        eccentricity: 0.028_6,
        orbital_period: 6.853_378e6,
        orbital_inclination_deg: 15.47,
        // Iapetus is one of the notable **non-tidally-locked** exceptions: its rotation axis is tilted by ~8°.
        obliquity_deg: 8.0,
        sidereal_rotation_period_s: 6.853_378e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- Uranus ----
    OrbiterBody {
        name: "Miranda",
        parent_name: "Uranus",
        gm: 4.4e10,
        radius: 2.358e5,
        semi_major_axis: 1.293_9e8,
        eccentricity: 0.001_3,
        orbital_period: 1.224_1e5,
        orbital_inclination_deg: 4.338,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.224_1e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Ariel",
        parent_name: "Uranus",
        gm: 8.35e10,
        radius: 5.789e5,
        semi_major_axis: 1.909_0e8,
        eccentricity: 0.001_2,
        orbital_period: 2.176_1e5,
        orbital_inclination_deg: 0.260,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 2.176_1e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Umbriel",
        parent_name: "Uranus",
        gm: 8.51e10,
        radius: 5.846e5,
        semi_major_axis: 2.660_0e8,
        eccentricity: 0.003_9,
        orbital_period: 3.584_6e5,
        orbital_inclination_deg: 0.128,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 3.584_6e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Titania",
        parent_name: "Uranus",
        gm: 2.37e11,
        radius: 7.884e5,
        semi_major_axis: 4.363_0e8,
        eccentricity: 0.001_1,
        orbital_period: 7.522_5e5,
        orbital_inclination_deg: 0.340,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 7.522_5e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Oberon",
        parent_name: "Uranus",
        gm: 2.03e11,
        radius: 7.614e5,
        semi_major_axis: 5.835_2e8,
        eccentricity: 0.001_4,
        orbital_period: 1.163_224e6,
        orbital_inclination_deg: 0.058,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.163_224e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- Neptune ----
    OrbiterBody {
        name: "Triton",
        parent_name: "Neptune",
        gm: 1.427_6e12,
        radius: 1.353_4e6,
        semi_major_axis: 3.547_59e8,
        eccentricity: 0.000_0,
        // **A negative value means retrograde**. Triton is the only large retrograde moon in the solar
        // system (a captured Kuiper-belt object), which is also the key feature of its tidal evolution
        // and orbital inclination.
        orbital_period: -5.076_8e5,
        orbital_inclination_deg: 156.885,
        obliquity_deg: 0.0,
        // Tidally locked but retrograde → the rotation period is negative too.
        sidereal_rotation_period_s: -5.076_8e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Nereid",
        parent_name: "Neptune",
        gm: 2.06e10,
        radius: 1.70e5,
        semi_major_axis: 5.513_8e9,
        eccentricity: 0.750_7,
        orbital_period: 3.111_576_8e7,
        orbital_inclination_deg: 7.23,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 5.7e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- Pluto ----
    OrbiterBody {
        name: "Charon",
        parent_name: "Pluto",
        gm: 1.058e11,
        radius: 6.06e5,
        semi_major_axis: 1.959_1e7,
        eccentricity: 0.000_2,
        orbital_period: 5.511_0e5,
        orbital_inclination_deg: 0.08,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 5.511_0e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
];

/// **Dwarf planets and asteroids** orbiting the sun (not in `ephemeris::SOLAR_SYSTEM`).
pub const DWARF_PLANETS: &[DwarfPlanet] = &[
    DwarfPlanet {
        name: "Ceres",
        // GM = 62.62890 km³/s²（JPL SBDB）。
        gm: 6.262_890e10,
        radius: 4.697e5,
        semi_major_axis: 4.139_1e11,
        eccentricity: 0.075_8,
        inclination_deg: 10.593,
        orbital_period: 1.452_7e8,
        obliquity_deg: 4.0,
        sidereal_rotation_period_s: 3.266_6e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Pluto",
        gm: 8.71e11,
        radius: 1.188_3e6,
        semi_major_axis: 5.906_4e12,
        eccentricity: 0.248_8,
        inclination_deg: 17.16,
        orbital_period: 7.823_4e9,
        // 119.5° = almost upside down (it forms a binary system with Charon and is tidally locked).
        obliquity_deg: 119.5,
        sidereal_rotation_period_s: -5.511_0e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Eris",
        gm: 1.108e12,
        radius: 1.163e6,
        semi_major_axis: 1.018_2e13,
        eccentricity: 0.440_7,
        inclination_deg: 44.04,
        orbital_period: 1.759_2e10,
        obliquity_deg: 78.0,
        sidereal_rotation_period_s: 1.415_5e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Makemake",
        gm: 2.069e11,
        radius: 7.15e5,
        semi_major_axis: 6.796_1e12,
        eccentricity: 0.155_0,
        inclination_deg: 29.00,
        orbital_period: 9.702_6e9,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 8.096_4e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Haumea",
        gm: 2.674e11,
        radius: 7.80e5,
        semi_major_axis: 6.457_0e12,
        eccentricity: 0.195_0,
        inclination_deg: 28.21,
        orbital_period: 8.986_6e9,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.409_3e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Vesta",
        gm: 1.728_8e10,
        radius: 2.627e5,
        semi_major_axis: 3.533_7e11,
        eccentricity: 0.088_7,
        inclination_deg: 7.14,
        orbital_period: 1.326_0e8,
        obliquity_deg: 29.0,
        sidereal_rotation_period_s: 1.923_9e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
];

/// Look up a moon by name.
pub fn orbiter_by_name(name: &str) -> Option<&'static OrbiterBody> {
    ORBITERS.iter().find(|b| b.name.eq_ignore_ascii_case(name))
}

/// All moons of a given planet.
pub fn orbiters_of(parent: &str) -> impl Iterator<Item = &'static OrbiterBody> + '_ {
    ORBITERS
        .iter()
        .filter(move |b| b.parent_name.eq_ignore_ascii_case(parent))
}

/// Look up a dwarf planet / asteroid by name.
pub fn dwarf_planet_by_name(name: &str) -> Option<&'static DwarfPlanet> {
    DWARF_PLANETS
        .iter()
        .find(|b| b.name.eq_ignore_ascii_case(name))
}

/// Compile-time check of the table shape (changing the data means changing the numbers here; if they cannot be changed, something was missed).
const _: () = {
    // 22 moons + 6 dwarf planets/asteroids. A change in these numbers must be intentional.
    assert!(ORBITERS.len() == 22);
    assert!(DWARF_PLANETS.len() == 6);
};
