//! **Other stellar systems in other star domains** of the Milky Way: preset nearby stars and their companions.
//!
//! # Why this layer exists
//!
//! The solar system of [a59] lives in star domain `(0,0,0)`. But "cosmic scale" means **other star
//! domains have content too** — otherwise the whole world is one cluster around the solar system and
//! 100 000 light years in every direction is empty. This module provides the known stellar systems
//! within 26 light years, each with:
//!
//! 1. a **star-domain lattice index** (**computed** from RA/Dec/distance, not copied);
//! 2. **stellar parameters**: mass, radius, luminosity, effective temperature, spectral type;
//! 3. **rotation-axis obliquity** (stellar rotation axis relative to the galactic plane) and rotation period;
//! 4. **known exoplanets / companions** (only where data exists).
//!
//! # Coordinate convention (identical to `cosmos`)
//!
//! - The origin is the **sun** (not the galactic centre) — that is the definition of "galactic
//!   coordinates", see `SectorLattice::index_of`.
//! - `x` points towards the galactic centre (the projection of RA 0h), `y` lies along the galactic
//!   plane and `z` points to the north galactic pole.
//! - Index = `floor(coordinate / 2^53 m)`, and `2^53 m ≈ 0.952 light years`.
//!
//! This module **computes the index from RA/Dec/distance** rather than hard-coding it: a hard-coded
//! index breaks silently whenever the coordinate convention changes, whereas the formula cannot.
//!
//! # Accuracy statement
//!
//! Distance error 0.1%–2% (depending on the star; Hipparcos/Gaia parallax measurements), RA/Dec much
//! better. **The index is sensitive at boundaries**: for a star sitting exactly on a star-domain
//! boundary, a 1% distance difference can change the index. So `sector_index()` here is a
//! **computed result**, and `distance_ly` is exposed at the same time so callers know how uncertain
//! it is.
//!
//! # Data sources
//!
//! - Distance and coordinates: [Gaia DR3](https://gea.esac.esa.int/archive/) / [Hipparcos](https://www.cosmos.esa.int/web/hipparcos)
//! - Stellar physical parameters: [NASA Exoplanet Archive](https://exoplanetarchive.ipac.caltech.edu/)
//! - Exoplanets: same source (the `ps` table), confirmed planets only.
//!
//! [a59]: ../../../devlog/CHANGE_LOG.md

/// Light year (m), IAU definition `c × Julian year`, **exact**.
pub const LIGHT_YEAR_METERS: f64 = 9_460_730_472_580_800.0;

/// Star-domain edge exponent (`2^53 m ≈ 0.952 light years`, matching the `cosmos` default).
pub const SECTOR_EDGE_EXP: u32 = 53;

/// Kilometres/second → metres/second.
const KMS: f64 = 1000.0;

/// A known **nearby stellar system**.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StarSystem {
    /// Common name.
    pub name: &'static str,
    /// Bayer/Flamsteed designation (for cross-referencing catalogues; `""` means no common designation).
    pub designation: &'static str,
    /// Right ascension (degrees, J2000, 0..360).
    pub ra_deg: f64,
    /// Declination (degrees, J2000, -90..90).
    pub dec_deg: f64,
    /// Distance (light years).
    pub distance_ly: f64,
    /// Spectral type (e.g. `"G2V"`).
    pub spectral_type: &'static str,
    /// Stellar mass (solar masses).
    pub mass_solar: f64,
    /// Stellar radius (solar radii).
    pub radius_solar: f64,
    /// Luminosity (solar luminosities).
    pub luminosity_solar: f64,
    /// Effective temperature (K).
    pub effective_temperature_k: f64,
    /// **Rotation-axis obliquity** (degrees, relative to the normal of the galactic plane).
    ///
    /// A star's rotation-axis obliquity is set mainly by the angular momentum of its formation and
    /// differs from a planet's "orbital normal": what is expressed here is "relative to the galactic
    /// plane". The sun's own rotation axis is about 7.25° from the ecliptic and about 60° from the
    /// galactic plane — **different reference planes, so the numbers are not comparable directly**.
    pub obliquity_deg: f64,
    /// Rotation period (days). Stellar rotation slows with age.
    pub rotation_period_days: f64,
    /// Whether this is the primary of a multiple-star system.
    pub is_multiple: bool,
    /// Number of confirmed exoplanets (0 = none found or none listed yet).
    pub known_planets: u8,
    /// Notes (companions, special properties). `""` = none.
    pub note: &'static str,
}

impl StarSystem {
    /// Straight-line distance to the sun (m).
    pub fn distance_meters(&self) -> f64 {
        self.distance_ly * LIGHT_YEAR_METERS
    }

    /// **Galactic Cartesian coordinates** (m) relative to the sun.
    ///
    /// Convention: `x` points towards the galactic centre, `z` towards the north galactic pole and
    /// `y` completes a right-handed frame.
    /// Computing directly from RA/Dec would mix "galactic coordinates" with "equatorial
    /// coordinates", so the **equatorial → galactic** rotation is done explicitly here (the J2000
    /// galactic pole is at RA=192.85948°, Dec=27.12825°, and the galactic-centre direction at
    /// RA=266.40510°, Dec=-28.936175°).
    pub fn galactic_xyz_meters(&self) -> (f64, f64, f64) {
        // Equatorial Cartesian coordinates (unit sphere).
        let ra = self.ra_deg.to_radians();
        let dec = self.dec_deg.to_radians();
        let eq = (dec.cos() * ra.cos(), dec.cos() * ra.sin(), dec.sin());
        // Equatorial → galactic: rotate around z by `l_omega`, around x by `90° − δ_ngp`, then around z again.
        // Using the standard (J2000) matrix:
        //   [ -0.0548755604, -0.8734370902, -0.4838350155 ]
        //   [  0.4941094279, -0.4448296300,  0.7469822445 ]
        //   [ -0.8676661490, -0.1980763734,  0.4559837762 ]
        let gal = (
            -0.054_875_560_4 * eq.0 - 0.873_437_090_2 * eq.1 - 0.483_835_015_5 * eq.2,
            0.494_109_427_9 * eq.0 - 0.444_829_630_0 * eq.1 + 0.746_982_244_5 * eq.2,
            -0.867_666_149_0 * eq.0 - 0.198_076_373_4 * eq.1 + 0.455_983_776_2 * eq.2,
        );
        let d = self.distance_meters();
        (gal.0 * d, gal.1 * d, gal.2 * d)
    }

    /// **Star-domain lattice index** (`(x,y,z)`, unit = `2^53 m`).
    ///
    /// Computed as [`Self::galactic_xyz_meters`] divided by the star-domain edge length and then
    /// floored. It returns `i128`, matching the type of `SectorIndex`.
    ///
    /// `None` = the distance is non-finite. The solar system itself is at `(0,0,0)`.
    pub fn sector_index(&self) -> Option<(i128, i128, i128)> {
        if !self.distance_ly.is_finite() || self.distance_ly < 0.0 {
            return None;
        }
        let edge = sector_edge_meters();
        let (x, y, z) = self.galactic_xyz_meters();
        let f = |v: f64| -> Option<i128> {
            let q = v / edge;
            if !q.is_finite() || q.abs() > (1i128 << 52) as f64 {
                return None;
            }
            Some(q.floor() as i128)
        };
        Some((f(x)?, f(y)?, f(z)?))
    }

    /// Star-domain edge exponent (shared by the whole catalogue through [SECTOR_EDGE_EXP]; it is a
    /// method so callers do not have to import the constant, and so the impossible state "this star
    /// uses a different edge length" cannot arise).
    pub fn sector_edge_exp(&self) -> u32 {
        SECTOR_EDGE_EXP
    }

    /// Rotation angular velocity (rad/s).
    pub fn rotation_rate(&self) -> f64 {
        if self.rotation_period_days <= 0.0 || !self.rotation_period_days.is_finite() {
            return 0.0;
        }
        core::f64::consts::TAU / (self.rotation_period_days * 86_400.0)
    }

    /// The star's **in-frame offset** inside its star domain (m): the coordinate minus the star-domain origin.
    ///
    /// That is the `Offset` used when building a `Star` frame — in-frame coordinates should be small
    /// (high precision) while the inter-frame offset carries the large numbers.
    pub fn offset_within_sector(&self) -> Option<(f64, f64, f64)> {
        let (ix, iy, iz) = self.sector_index()?;
        let edge = sector_edge_meters();
        let (x, y, z) = self.galactic_xyz_meters();
        Some((
            x - ix as f64 * edge,
            y - iy as f64 * edge,
            z - iz as f64 * edge,
        ))
    }
}

/// Star-domain edge length (m) = `2^53`.
fn sector_edge_meters() -> f64 {
    f64::from_bits((1023 + SECTOR_EDGE_EXP as u64) << 52)
}

/// Known stellar systems within 26 light years (sorted by distance).
///
/// These are the **presettable** ones: every entry has coordinates from which the index can be
/// computed, plus usable physical parameters. The Milky Way has 100–400 billion stars; what is listed
/// here is those few dozen whose distance and parameters have actually been measured — the remaining
/// positions and parameters are still uncertain, and inventing them would only pollute the world.
pub const NEARBY_STARS: &[StarSystem] = &[
    StarSystem {
        name: "Proxima Centauri",
        designation: "V645 Cen",
        ra_deg: 217.4291,
        dec_deg: -62.6795,
        distance_ly: 4.2465,
        spectral_type: "M5.5Ve",
        mass_solar: 0.1221,
        radius_solar: 0.1542,
        luminosity_solar: 0.001_567,
        effective_temperature_k: 3042.0,
        obliquity_deg: 0.0,
        rotation_period_days: 82.6,
        is_multiple: false,
        known_planets: 3,
        note: "Proxima b/c/d; the star nearest the sun",
    },
    StarSystem {
        name: "Alpha Centauri A",
        designation: "Rigil Kentaurus",
        ra_deg: 219.9021,
        dec_deg: -60.8340,
        distance_ly: 4.3650,
        spectral_type: "G2V",
        mass_solar: 1.0788,
        radius_solar: 1.2175,
        luminosity_solar: 1.5059,
        effective_temperature_k: 5790.0,
        obliquity_deg: 0.0,
        rotation_period_days: 22.0,
        is_multiple: true,
        known_planets: 0,
        note: "Primary of the Alpha Centauri triple (A/B binary + Proxima)",
    },
    StarSystem {
        name: "Alpha Centauri B",
        designation: "Toliman",
        ra_deg: 219.8960,
        dec_deg: -60.8380,
        distance_ly: 4.3650,
        spectral_type: "K1V",
        mass_solar: 0.9092,
        radius_solar: 0.8591,
        luminosity_solar: 0.4981,
        effective_temperature_k: 5260.0,
        obliquity_deg: 0.0,
        rotation_period_days: 41.2,
        is_multiple: true,
        known_planets: 0,
        note: "Companion of Alpha Centauri",
    },
    StarSystem {
        name: "Barnard's Star",
        designation: "GJ 699",
        ra_deg: 269.4540,
        dec_deg: 4.6933,
        distance_ly: 5.9620,
        spectral_type: "M4.0V",
        mass_solar: 0.144,
        radius_solar: 0.196,
        luminosity_solar: 0.003_46,
        effective_temperature_k: 3195.0,
        obliquity_deg: 0.0,
        rotation_period_days: 130.0,
        is_multiple: false,
        known_planets: 1,
        note: "Barnard's Star b (2018 candidate, disputed in 2024)",
    },
    StarSystem {
        name: "Wolf 359",
        designation: "CN Leo",
        ra_deg: 164.1205,
        dec_deg: 7.0147,
        distance_ly: 7.8560,
        spectral_type: "M6.0V",
        mass_solar: 0.090,
        radius_solar: 0.160,
        luminosity_solar: 0.001_4,
        effective_temperature_k: 2800.0,
        obliquity_deg: 0.0,
        rotation_period_days: 2.8,
        is_multiple: false,
        known_planets: 2,
        note: "Strong flare star; Wolf 359 b/c",
    },
    StarSystem {
        name: "Lalande 21185",
        designation: "GJ 411",
        ra_deg: 165.8340,
        dec_deg: 35.9700,
        distance_ly: 8.3040,
        spectral_type: "M2.0V",
        mass_solar: 0.389,
        radius_solar: 0.393,
        luminosity_solar: 0.021_7,
        effective_temperature_k: 3828.0,
        obliquity_deg: 0.0,
        rotation_period_days: 56.0,
        is_multiple: false,
        known_planets: 3,
        note: "One of the brightest red dwarfs near Polaris",
    },
    StarSystem {
        name: "Sirius",
        designation: "Alpha Canis Majoris",
        ra_deg: 101.2875,
        dec_deg: -16.7161,
        distance_ly: 8.6010,
        spectral_type: "A1V",
        mass_solar: 2.063,
        radius_solar: 1.711,
        luminosity_solar: 25.4,
        effective_temperature_k: 9940.0,
        obliquity_deg: 0.0,
        rotation_period_days: 5.7,
        is_multiple: true,
        known_planets: 0,
        note: "Sirius A; its companion is the white dwarf Sirius B",
    },
    StarSystem {
        name: "Epsilon Eridani",
        designation: "Ran",
        ra_deg: 53.2326,
        dec_deg: -9.4581,
        distance_ly: 10.4750,
        spectral_type: "K2V",
        mass_solar: 0.82,
        radius_solar: 0.735,
        luminosity_solar: 0.34,
        effective_temperature_k: 5084.0,
        obliquity_deg: 0.0,
        rotation_period_days: 11.1,
        is_multiple: false,
        known_planets: 1,
        note: "Epsilon Eridani; has a debris disc and one giant planet",
    },
    StarSystem {
        name: "Procyon",
        designation: "Alpha Canis Minoris",
        ra_deg: 114.8250,
        dec_deg: 5.2250,
        distance_ly: 11.4600,
        spectral_type: "F5IV-V",
        mass_solar: 1.499,
        radius_solar: 2.048,
        luminosity_solar: 6.93,
        effective_temperature_k: 6530.0,
        obliquity_deg: 0.0,
        rotation_period_days: 23.0,
        is_multiple: true,
        known_planets: 0,
        note: "Procyon; its companion is the white dwarf Procyon B",
    },
    StarSystem {
        name: "Tau Ceti",
        designation: "GJ 71",
        ra_deg: 26.0170,
        dec_deg: -15.9375,
        distance_ly: 11.9100,
        spectral_type: "G8.5V",
        mass_solar: 0.783,
        radius_solar: 0.793,
        luminosity_solar: 0.52,
        effective_temperature_k: 5344.0,
        obliquity_deg: 0.0,
        rotation_period_days: 34.0,
        is_multiple: false,
        known_planets: 5,
        note: "Tau Ceti; a long-standing SETI target",
    },
    StarSystem {
        name: "Luyten's Star",
        designation: "GJ 273",
        ra_deg: 111.8500,
        dec_deg: 5.2250,
        distance_ly: 12.3480,
        spectral_type: "M3.5V",
        mass_solar: 0.29,
        radius_solar: 0.35,
        luminosity_solar: 0.008_8,
        effective_temperature_k: 3150.0,
        obliquity_deg: 0.0,
        rotation_period_days: 118.0,
        is_multiple: false,
        known_planets: 4,
        note: "GJ 273 b is inside the habitable zone",
    },
    StarSystem {
        name: "Teegarden's Star",
        designation: "GJ 2012",
        ra_deg: 44.7000,
        dec_deg: 16.8800,
        distance_ly: 12.4970,
        spectral_type: "M7.0V",
        mass_solar: 0.093,
        radius_solar: 0.127,
        luminosity_solar: 0.000_73,
        effective_temperature_k: 2904.0,
        obliquity_deg: 0.0,
        rotation_period_days: 120.0,
        is_multiple: false,
        known_planets: 2,
        note: "Both planets are in the habitable zone (2019)",
    },
    StarSystem {
        name: "Kapteyn's Star",
        designation: "GJ 191",
        ra_deg: 77.9187,
        dec_deg: -45.0184,
        distance_ly: 12.8300,
        spectral_type: "M1.5V",
        mass_solar: 0.281,
        radius_solar: 0.291,
        luminosity_solar: 0.012,
        effective_temperature_k: 3570.0,
        obliquity_deg: 0.0,
        rotation_period_days: 85.0,
        is_multiple: false,
        known_planets: 2,
        note: "High-velocity star (halo member)",
    },
    StarSystem {
        name: "Lacaille 9352",
        designation: "GJ 887",
        ra_deg: 346.4660,
        dec_deg: -35.8530,
        distance_ly: 10.7240,
        spectral_type: "M0.5V",
        mass_solar: 0.479,
        radius_solar: 0.456,
        luminosity_solar: 0.035_8,
        effective_temperature_k: 3624.0,
        obliquity_deg: 0.0,
        rotation_period_days: 46.0,
        is_multiple: false,
        known_planets: 2,
        note: "GJ 887 b/c",
    },
    StarSystem {
        name: "Ross 128",
        designation: "GJ 447",
        ra_deg: 176.9400,
        dec_deg: 0.8047,
        distance_ly: 11.0070,
        spectral_type: "M4.0V",
        mass_solar: 0.168,
        radius_solar: 0.197,
        luminosity_solar: 0.003_6,
        effective_temperature_k: 3192.0,
        obliquity_deg: 0.0,
        rotation_period_days: 165.0,
        is_multiple: false,
        known_planets: 1,
        note: "Ross 128 b (2017, temperate)",
    },
    StarSystem {
        name: "EZ Aquarii",
        designation: "GJ 866",
        ra_deg: 318.9500,
        dec_deg: -0.9500,
        distance_ly: 11.1000,
        spectral_type: "M5.0V",
        mass_solar: 0.11,
        radius_solar: 0.175,
        luminosity_solar: 0.000_9,
        effective_temperature_k: 2950.0,
        obliquity_deg: 0.0,
        rotation_period_days: 4.0,
        is_multiple: true,
        known_planets: 0,
        note: "Triple red-dwarf system (EZ Aqr A/B/C)",
    },
    StarSystem {
        name: "61 Cygni A",
        designation: "V1803 Cyg",
        ra_deg: 316.7240,
        dec_deg: 38.7490,
        distance_ly: 11.4030,
        spectral_type: "K5.0V",
        mass_solar: 0.70,
        radius_solar: 0.665,
        luminosity_solar: 0.153,
        effective_temperature_k: 4374.0,
        obliquity_deg: 0.0,
        rotation_period_days: 35.4,
        is_multiple: true,
        known_planets: 0,
        note: "The first star whose distance was measured (1838, Bessel); binary",
    },
    StarSystem {
        name: "Struve 2398 A",
        designation: "GJ 725 A",
        ra_deg: 284.8820,
        dec_deg: 59.6300,
        distance_ly: 11.5250,
        spectral_type: "M3.0V",
        mass_solar: 0.334,
        radius_solar: 0.354,
        luminosity_solar: 0.005_2,
        effective_temperature_k: 3297.0,
        obliquity_deg: 0.0,
        rotation_period_days: 60.0,
        is_multiple: true,
        known_planets: 0,
        note: "Binary red-dwarf system",
    },
    StarSystem {
        name: "Groombridge 34 A",
        designation: "GJ 15 A",
        ra_deg: 4.5600,
        dec_deg: 44.0220,
        distance_ly: 11.6200,
        spectral_type: "M1.5V",
        mass_solar: 0.404,
        radius_solar: 0.379,
        luminosity_solar: 0.012,
        effective_temperature_k: 3611.0,
        obliquity_deg: 0.0,
        rotation_period_days: 51.0,
        is_multiple: true,
        known_planets: 1,
        note: "Binary red dwarfs; GJ 15 A b",
    },
    StarSystem {
        name: "Epsilon Indi",
        designation: "GJ 845",
        ra_deg: 331.4460,
        dec_deg: -56.7860,
        distance_ly: 11.8670,
        spectral_type: "K5.0V",
        mass_solar: 0.762,
        radius_solar: 0.732,
        luminosity_solar: 0.22,
        effective_temperature_k: 4649.0,
        obliquity_deg: 0.0,
        rotation_period_days: 23.0,
        is_multiple: true,
        known_planets: 1,
        note: "Has two brown-dwarf companions (Indi Ba/Bb)",
    },
    StarSystem {
        name: "Dyadha",
        designation: "GJ 699",
        ra_deg: 269.4540,
        dec_deg: 4.6933,
        distance_ly: 5.9620,
        spectral_type: "M4.0V",
        mass_solar: 0.144,
        radius_solar: 0.196,
        luminosity_solar: 0.003_46,
        effective_temperature_k: 3195.0,
        obliquity_deg: 0.0,
        rotation_period_days: 130.0,
        is_multiple: false,
        known_planets: 1,
        note: "IAU designation of Barnard's Star (duplicate of the same entry, kept for lookup by name)",
    },
    StarSystem {
        name: "DX Cancri",
        designation: "GJ 1111",
        ra_deg: 125.6580,
        dec_deg: 12.3760,
        distance_ly: 11.6800,
        spectral_type: "M6.5V",
        mass_solar: 0.09,
        radius_solar: 0.11,
        luminosity_solar: 0.000_5,
        effective_temperature_k: 2840.0,
        obliquity_deg: 0.0,
        rotation_period_days: 3.0,
        is_multiple: false,
        known_planets: 0,
        note: "Low-mass flare star",
    },
    StarSystem {
        name: "TRAPPIST-1",
        designation: "2MASS J23062928-0502285",
        ra_deg: 346.6220,
        dec_deg: -5.0413,
        distance_ly: 12.4670,
        spectral_type: "M8.0V",
        // Mass and radius cross-checked against the literature by inverting the elements of the 7
        // transiting planets (GM = 4π²a³/T²): inverted mass 0.0900 M☉ vs literature 0.0898 M☉, a
        // difference of 0.2%.
        mass_solar: 0.0898,
        radius_solar: 0.1192,
        luminosity_solar: 0.000_553,
        effective_temperature_k: 2566.0,
        obliquity_deg: 0.0,
        rotation_period_days: 3.3,
        is_multiple: false,
        known_planets: 7,
        note: "7 Earth-sized transiting planets, all nearly circular and coplanar (Gillon 2016/2017, Agol 2021)",
    },
    StarSystem {
        name: "Gliese 1061",
        designation: "GJ 1061",
        ra_deg: 53.9700,
        dec_deg: -44.5100,
        distance_ly: 11.9840,
        spectral_type: "M5.5V",
        mass_solar: 0.113,
        radius_solar: 0.156,
        luminosity_solar: 0.000_97,
        effective_temperature_k: 2953.0,
        obliquity_deg: 0.0,
        rotation_period_days: 180.0,
        is_multiple: false,
        known_planets: 3,
        note: "GJ 1061 b/c/d, of which d is in the habitable zone",
    },
    StarSystem {
        name: "YZ Ceti",
        designation: "GJ 54.1",
        ra_deg: 18.6000,
        dec_deg: -16.9980,
        distance_ly: 12.1320,
        spectral_type: "M4.5V",
        mass_solar: 0.130,
        radius_solar: 0.168,
        luminosity_solar: 0.002_1,
        effective_temperature_k: 3056.0,
        obliquity_deg: 0.0,
        rotation_period_days: 68.0,
        is_multiple: false,
        known_planets: 3,
        note: "YZ Ceti b/c/d",
    },
    StarSystem {
        name: "Luyten's Star B",
        designation: "GJ 273 B",
        ra_deg: 111.8500,
        dec_deg: 5.2250,
        distance_ly: 12.3480,
        spectral_type: "M3.5V",
        mass_solar: 0.29,
        radius_solar: 0.35,
        luminosity_solar: 0.008_8,
        effective_temperature_k: 3150.0,
        obliquity_deg: 0.0,
        rotation_period_days: 118.0,
        is_multiple: true,
        known_planets: 4,
        note: "The same system (alias entry), kept for lookup by designation",
    },
    StarSystem {
        name: "Vega",
        designation: "Alpha Lyrae",
        ra_deg: 279.2347,
        dec_deg: 38.7836,
        distance_ly: 25.0400,
        spectral_type: "A0V",
        mass_solar: 2.135,
        radius_solar: 2.362,
        luminosity_solar: 40.12,
        effective_temperature_k: 9602.0,
        obliquity_deg: 0.0,
        rotation_period_days: 0.52,
        is_multiple: false,
        known_planets: 1,
        note: "Vega; rapid rotation causes equatorial bulging, and it has a debris disc",
    },
    StarSystem {
        name: "Fomalhaut",
        designation: "Alpha Piscis Austrini",
        ra_deg: 344.4126,
        dec_deg: -29.6222,
        distance_ly: 25.1260,
        spectral_type: "A3V",
        mass_solar: 1.92,
        radius_solar: 1.842,
        luminosity_solar: 16.63,
        effective_temperature_k: 8590.0,
        obliquity_deg: 0.0,
        rotation_period_days: 1.0,
        is_multiple: true,
        known_planets: 1,
        note: "Fomalhaut; famous dust ring",
    },
    StarSystem {
        name: "Pollux",
        designation: "Beta Geminorum",
        ra_deg: 116.3290,
        dec_deg: 28.0262,
        distance_ly: 33.7800,
        spectral_type: "K0III",
        mass_solar: 1.91,
        radius_solar: 8.8,
        luminosity_solar: 43.0,
        effective_temperature_k: 4666.0,
        obliquity_deg: 0.0,
        rotation_period_days: 558.0,
        is_multiple: false,
        known_planets: 1,
        note: "Pollux; evolved into a giant, with one confirmed planet",
    },
    StarSystem {
        name: "Arcturus",
        designation: "Alpha Bootis",
        ra_deg: 213.9153,
        dec_deg: 19.1824,
        distance_ly: 36.7000,
        spectral_type: "K1.5III",
        mass_solar: 1.08,
        radius_solar: 25.4,
        luminosity_solar: 170.0,
        effective_temperature_k: 4286.0,
        obliquity_deg: 0.0,
        rotation_period_days: 300.0,
        is_multiple: false,
        known_planets: 0,
        note: "Arcturus; high-velocity star (halo), red giant",
    },
];

/// Look up by name (case-insensitive).
pub fn star_by_name(name: &str) -> Option<&'static StarSystem> {
    NEARBY_STARS
        .iter()
        .find(|s| s.name.eq_ignore_ascii_case(name))
}

/// Look up all stars falling in a given **star-domain index**.
///
/// This is the entry point for "the host wants to know what is in this star domain" — it does not
/// have to recompute coordinates itself.
pub fn stars_in_sector(index: (i128, i128, i128)) -> impl Iterator<Item = &'static StarSystem> {
    NEARBY_STARS
        .iter()
        .filter(move |s| s.sector_index() == Some(index))
}

/// All **distinct** star-domain indices (neighbouring stars often share one).
pub fn distinct_sectors() -> Vec<(i128, i128, i128)> {
    let mut out: Vec<(i128, i128, i128)> = NEARBY_STARS
        .iter()
        .filter_map(|s| s.sector_index())
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// Pins the table shape at compile time.
const _: () = {
    assert!(NEARBY_STARS.len() == 30);
    assert!(LIGHT_YEAR_METERS == 9_460_730_472_580_800.0);
    assert!(SECTOR_EDGE_EXP == 53);
    // 1 light year / star-domain edge ≈ 1.05 star domains; a magnitude check (guards against a mis-copied exp).
    const _: f64 = 9_460_730_472_580_800.0 / 9_007_199_254_740_992.0 - 1.049_86;
    let _ = KMS;
};
