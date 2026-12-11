//! Build the **solar system's** frame tree straight from the built-in ephemeris.
//!
//! # What it solves
//!
//! In layered coordinates a "solar system" looks like this:
//!
//! ```text
//! Universe(0)
//!   └─ Domain(1)          <- domain (0,0,0), edge length 2^80 m
//!        +- Galaxy(2)     <- the galaxy frame
//!             └─ Sector(3)<- sector (0,0,0), edge length 2^53 m
//!                  ├─ Star(5)    <- the Sun
//!                  │    ├─ Planet(6) <- Mercury / Venus / Earth / ...
//!                  │    │    └─ Satellite(7)
//!                  │    └─ …
//! ```
//!
//! Building this tree by hand takes dozens of `add_child_leveled` calls, every origin has to be converted from orbital elements, and
//! the **orientation** (obliquity) and the **angular velocity** (the star's rotation period) all have to be kept right. Getting any one of them wrong
//! raises no error - it only makes the solar system look unlike the solar system. That is why this deserves an entry point.
//!
//! # Why the origins come from the ephemeris instead of "laid out in a ring"
//!
//! A planet's origin is its **heliocentric position** (relative to the Sun) at J2000. That way:
//!
//! - in-frame coordinates are small (hundreds of metres to thousands of kilometres near a planet), where `f64` precision suffices;
//! - inter-frame offsets are large (order 1e11 m) and are carried by `Offset` (an `f64` pair + an integer sum),
//!   without losing precision;
//! - for "time = J2000 + Δ" only the planetary origins advance along their orbits; the whole tree need not be rebuilt.
//!
//! # What it does not do
//!
//! - **No moons**: `celestial_data` does have the orbital radii of moons such as the Moon, but the built-in table only goes down to planets.
//!   Moons are added separately with [`crate::satellite_builder`] because they also involve mass and inertia.
//! - **No n-body gravity sources**: that is a world-level setting the caller decides on (turning it on or off makes a large
//!   performance difference). This module only guarantees that the **frame tree + orientations + angular velocities** are right.
//! - **It sets no timestamp**: time is supplied by the caller (`CosmosWorld::set_timestamp`).

use crate::domain::{DomainIndex, DomainLattice};
use crate::frames::{FrameId, FrameLevel};
use crate::galaxy::{LOCAL_GROUP_NAME, MILKY_WAY_NAME, ORION_ARM_NAME};
use crate::offset::Offset;
use crate::sector::{SectorIndex, SectorLattice};
use crate::world::CosmosWorld;
use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
use mps_formula::ephemeris::{AU_METERS, SolarSystemBody, solar_system_body};
use rapier3d::prelude::{Rotation, Vector};

/// The handles of the frames inside the built solar system.
///
/// They are all handed out because callers always need them to attach bodies or gravity sources - making the caller redo `ids().find()`
/// again is slow and easy to get wrong (attaching to the neighbouring planet's frame raises no error, it just makes the orbit completely wrong).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SolarSystemFrames {
    /// The universe root frame.
    pub universe: FrameId,
    /// The domain `(0,0,0)`.
    pub domain: FrameId,
    /// The Milky Way.
    pub galaxy: FrameId,
    /// The sector `(0,0,0)`.
    pub sector: FrameId,
    /// The Sun's frame.
    pub sun: FrameId,
    /// The planet frames, in `SOLAR_SYSTEM` order (the Sun is index 0, so this starts at 1).
    pub planets: Vec<(CelestialBodyId, FrameId)>,
}

impl SolarSystemFrames {
    /// Look up a frame by celestial body id.
    pub fn planet(&self, id: CelestialBodyId) -> Option<FrameId> {
        self.planets.iter().find(|(b, _)| *b == id).map(|(_, f)| *f)
    }
}

/// Build the solar system into `world` from the built-in ephemeris (**appending** to the existing frame graph, without clearing the world).
///
/// `days_since_j2000` decides where along its orbit each planet sits; passing `0.0` gives the J2000 instant.
///
/// Returns the frame handles. Fails with `FrameError` (rejected by frame-graph level validation, for example when the world already
/// contains an invalid root frame).
///
/// # Which domain the solar system belongs to
///
/// The domain index comes from `domain_index` in the built-in table (all `(0,0,0)`). This is not laziness: the domain edge is
/// `2^80 m ≈ 128 million light years`, while the Milky Way is only ~100 000 light years across - **the whole galaxy sits inside one domain**,
/// so the solar system is of course in sector `(0,0,0)` of domain `(0,0,0)`. If the scene is ever moved to another galaxy,
/// what changes is those two indices in the built-in table, not this code.
pub fn build_solar_system(
    world: &mut CosmosWorld,
    days_since_j2000: f64,
) -> Result<SolarSystemFrames, crate::frames::FrameError> {
    let earth = solar_system_body(CelestialBodyId::Earth).expect("Earth is in the table");

    // --- Universe → Domain → Galaxy → Sector ---
    let universe = world
        .frames_mut()
        .graph_mut()
        .add_root_leveled(FrameLevel::Universe);
    let domain = world.frames_mut().graph_mut().add_domain(
        universe,
        DomainLattice::new(earth.domain_edge_exp)
            .ok_or(crate::frames::FrameError::DomainIndexOutOfRange)?,
        DomainIndex::new(
            earth.domain_index.0,
            earth.domain_index.1,
            earth.domain_index.2,
        ),
    )?;
    world
        .frames_mut()
        .graph_mut()
        .set_name(domain, Some(LOCAL_GROUP_NAME));

    let galaxy = world.frames_mut().graph_mut().add_child_leveled(
        domain,
        Offset::ZERO,
        None,
        Vector::ZERO,
        FrameLevel::Galaxy,
    )?;
    world
        .frames_mut()
        .graph_mut()
        .set_name(galaxy, Some(MILKY_WAY_NAME));

    let sector = world.frames_mut().graph_mut().add_sector(
        galaxy,
        SectorLattice::new(earth.sector_edge_exp)
            .ok_or(crate::frames::FrameError::SectorIndexOutOfRange)?,
        SectorIndex::new(
            earth.sector_index.0,
            earth.sector_index.1,
            earth.sector_index.2,
        ),
    )?;
    world
        .frames_mut()
        .graph_mut()
        .set_name(sector, Some(ORION_ARM_NAME));

    // --- the Sun ---
    let sun_body = solar_system_body(CelestialBodyId::Sun).expect("Sun is in the table");
    let sun = world.frames_mut().graph_mut().add_child_leveled(
        sector,
        Offset::ZERO,
        Some(tilt_rotation(sun_body)),
        Vector::new(0.0, 0.0, sun_body.rotation_rate()),
        FrameLevel::StellarSystem,
    )?;
    world
        .frames_mut()
        .graph_mut()
        .set_name(sun, Some(sun_body.name));

    // --- the planets ---
    let mut planets = Vec::new();
    let mu = get_celestial_body(CelestialBodyId::Sun).gm;
    for body in &mps_formula::ephemeris::SOLAR_SYSTEM {
        if body.celestial_id == CelestialBodyId::Sun {
            continue;
        }
        let Some(st) = body.state_at(days_since_j2000, mu) else {
            // Degenerate elements: skip instead of inserting a (0,0,0) origin. A planet sitting at the centre of the Sun
            // would make gravity evaluate to 1/0, far worse than "one planet fewer".
            continue;
        };
        let origin = Offset::new(st.position.x, st.position.y, st.position.z);
        let id = world.frames_mut().graph_mut().add_child_leveled(
            sun,
            origin,
            Some(tilt_rotation(body)),
            Vector::new(0.0, 0.0, body.rotation_rate()),
            FrameLevel::Planet,
        )?;
        world.frames_mut().graph_mut().set_name(id, Some(body.name));
        planets.push((body.celestial_id, id));
    }

    Ok(SolarSystemFrames {
        universe,
        domain,
        galaxy,
        sector,
        sun,
        planets,
    })
}

/// Rotation-axis obliquity -> orientation quaternion.
///
/// The obliquity is the angle of the **rotation axis relative to the orbital normal**, so rotating `obliquity` about the x axis suffices (taking
/// the x axis as "a reference line inside the orbital plane"). A real ephemeris also needs a "where does the prime meridian point"
/// parameter (the `W` angle), which this data has no value for, so the **spin phase about the axis** of the orientation is arbitrary.
///
/// This has to be said plainly: **the obliquity is right, the spin phase is not**. For questions about seasons, insolation angle or ring orientation
/// the obliquity is enough; for "which meridian faces the Sun at a given instant" it is not, and that has to come from
/// integrating `cosmos`'s angular velocity from some reference instant.
fn tilt_rotation(body: &SolarSystemBody) -> Rotation {
    let half = (body.obliquity_deg.to_radians()) / 2.0;
    // Rotate about the unit x axis by `obliquity`: q = (sin(θ/2), 0, 0, cos(θ/2)).
    Rotation::from_xyzw(half.sin(), 0.0, 0.0, half.cos())
}

/// A planet's **heliocentric position** (m) at J2000 + `days`, relative to the Sun.
///
/// This is the same function [`build_solar_system`] uses to compute origins, exposed separately so that callers
/// can advance planets without rebuilding the frame tree (just change `set_origin`).
pub fn heliocentric_position(body: &SolarSystemBody, days_since_j2000: f64) -> Option<Vector> {
    let mu = get_celestial_body(CelestialBodyId::Sun).gm;
    let st = body.state_at(days_since_j2000, mu)?;
    Some(Vector::new(st.position.x, st.position.y, st.position.z))
}

/// The astronomical unit (m), re-exported for callers so that they need not import `mps-formula`.
pub const AU: f64 = AU_METERS;
