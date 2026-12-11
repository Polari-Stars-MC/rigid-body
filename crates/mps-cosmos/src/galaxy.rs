//! Build the frame trees of **other star systems inside the Milky Way** from the built-in star catalogue.
//!
//! # Why this layer is needed
//!
//! [`crate::solar_system::build_solar_system`] builds exactly one solar system (sector `(0,0,0)`).
//! `mps_formula::galaxy_data` has the coordinates and parameters of 29 nearby stars, but they are only **data** -
//! to become something in the world they need frames. This module turns "catalogue entry" into "frame tree".
//!
//! # Each star system is a subtree
//!
//! ```text
//! Galaxy(2)                       <- the galaxy frame (already there, or created by this module)
//!   └─ Sector(3)  index (3,-4,-1)   <- the sector Proxima Centauri lives in
//!        └─ Star(5) "Proxima Centauri"
//! ```
//!
//! **Several stars in the same sector share one `Sector` frame** - that is the point of a sector: it is "a piece of
//! space", not "a container for one star". Proxima Centauri and Alpha Centauri both sit at `(3,-4,-1)` and are
//! sibling frames.
//!
//! # How coordinates are placed
//!
//! A star's position inside its sector comes from [`StarSystem::offset_within_sector`] - that is "galactic coordinates minus
//! the sector origin", a **small** quantity (< 0.95 ly), which fits the layered design of "small in-frame coordinates + large
//! inter-frame offsets". The sector index itself carries "which piece of space".
//!
//! # What it does not do
//!
//! - **It creates no planets**: `galaxy_data` only records `known_planets: u8` (a count) and no orbital elements.
//!   Inventing them is pollution - see  "what is still missing".
//! - **It creates no gravity sources**: a star's mass and luminosity are data, and turning them into a `CelestialSource` needs
//!   `GM` and the multipole moments, while `CelestialBodyId` is a closed enum (it cannot hold Proxima Centauri). Doing so would first
//!   require extending that enum set, which is another layer of design.
//! - **It does not change the existing solar-system frames**: if the world already has a solar system (sector `(0,0,0)`), this module
//!   reuses its `Galaxy` frame, and reuses the `Sector` frame when it is the **same sector**.

use crate::frames::{FrameId, FrameLevel};
use crate::offset::Offset;
use crate::sector::{SectorIndex, SectorLattice};
use crate::world::CosmosWorld;
use mps_formula::galaxy_data::{NEARBY_STARS, StarSystem};
use rapier3d::prelude::{Rotation, Vector};
use std::collections::BTreeMap;

/// Default name of the **domain** frame (the supercluster block the galaxy sits in).
///
/// English on purpose: a frame name goes into host logs, world archives and recording streams, all of
/// which must read the same on every host (the same reason [`crate::frames::FrameLevel::name`] is ASCII).
/// The constants live here so `solar_system` and `galaxy` cannot spell the skeleton differently.
pub const LOCAL_GROUP_NAME: &str = "Local Group";

/// Default name of the **galaxy** frame.
pub const MILKY_WAY_NAME: &str = "Milky Way";

/// Default name of the solar system's **sector** frame (the local spiral-arm block).
pub const ORION_ARM_NAME: &str = "Orion Arm";

/// Format a **sector** frame name from its lattice index: `"Sector (x, y, z)"`.
///
/// The index describes "this piece of space", not any star in it (one sector holds several stars), so
/// the name carries the index and nothing else. Centralised here so every builder spells it the same.
pub fn sector_name(index: (i128, i128, i128)) -> String {
    format!("Sector ({}, {}, {})", index.0, index.1, index.2)
}

/// The frames of the star systems that were built.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StellarFrames {
    /// The Milky Way frame.
    pub galaxy: FrameId,
    /// Sector index -> sector frame.
    pub sectors: BTreeMap<(i128, i128, i128), FrameId>,
    /// Star name -> star frame (in catalogue order).
    pub stars: Vec<(&'static str, FrameId)>,
}

impl StellarFrames {
    /// Look up a star frame by name.
    pub fn star(&self, name: &str) -> Option<FrameId> {
        self.stars
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .map(|(_, f)| *f)
    }
}

/// Build the **whole catalogue** into `world` (appending).
///
/// `galaxy` is the Milky Way frame: passing `None` makes this module build one (`Universe -> Domain -> Galaxy`,
/// named with the [`LOCAL_GROUP_NAME`] / [`MILKY_WAY_NAME`] constants);
/// passing `Some` uses it (usually the one `build_solar_system` returned, to avoid two Milky Ways).
///
/// Returns `FrameError` on failure (rejected by level validation, or an index outside the exact radius).
/// A catalogue entry whose sector index **or** in-sector offset cannot be computed is **skipped**, not
/// placed at a made-up origin: the same rule on both branches (see the loop body).
pub fn build_nearby_stars(
    world: &mut CosmosWorld,
    galaxy: Option<FrameId>,
) -> Result<StellarFrames, crate::frames::FrameError> {
    let galaxy = match galaxy {
        Some(g) => g,
        None => create_galaxy(world)?,
    };

    // Sector frames are deduplicated by index: several stars in the same sector share one frame.
    let mut sectors: BTreeMap<(i128, i128, i128), FrameId> = BTreeMap::new();
    let mut stars: Vec<(&'static str, FrameId)> = Vec::with_capacity(NEARBY_STARS.len());

    for s in NEARBY_STARS {
        let Some(index) = s.sector_index() else {
            // The index cannot be computed (non-finite distance) -> skip instead of inserting an origin: a star that lands on the galactic centre
            // would make gravity evaluate to 1/0, far worse than "one star fewer".
            continue;
        };
        let sector = match sectors.get(&index) {
            Some(f) => *f,
            None => {
                let f = world.frames_mut().graph_mut().add_sector(
                    galaxy,
                    SectorLattice::new(s.sector_edge_exp())
                        .ok_or(crate::frames::FrameError::SectorIndexOutOfRange)?,
                    SectorIndex::new(index.0, index.1, index.2),
                )?;
                // Sector name: the index describes "this piece of space", not the star name (one sector holds several stars).
                let name = sector_name(index);
                world.frames_mut().graph_mut().set_name(f, Some(&name));
                sectors.insert(index, f);
                f
            }
        };

        let Some((ox, oy, oz)) = s.offset_within_sector() else {
            // Same rule as the index above: a star whose in-frame offset cannot be computed is **skipped**,
            // never placed on the sector origin. `(0, 0, 0)` would be a *made-up* position (up to one
            // sector edge, 0.95 ly, away from the truth) with no diagnostic at all - "one star fewer"
            // beats "one star silently in the wrong place".
            continue;
        };
        let star = world.frames_mut().graph_mut().add_child_leveled(
            sector,
            Offset::new(ox, oy, oz),
            Some(tilt_rotation(s)),
            Vector::new(0.0, 0.0, s.rotation_rate()),
            FrameLevel::StellarSystem,
        )?;
        world.frames_mut().graph_mut().set_name(star, Some(s.name));
        stars.push((s.name, star));
    }

    Ok(StellarFrames {
        galaxy,
        sectors,
        stars,
    })
}

/// Build a `Universe -> Domain -> Galaxy` skeleton (used when the world has no Milky Way yet).
fn create_galaxy(world: &mut CosmosWorld) -> Result<FrameId, crate::frames::FrameError> {
    use crate::domain::{DomainIndex, DomainLattice};
    let universe = world
        .frames_mut()
        .graph_mut()
        .add_root_leveled(FrameLevel::Universe);
    let domain = world.frames_mut().graph_mut().add_domain(
        universe,
        DomainLattice::default_domain(),
        DomainIndex::new(0, 0, 0),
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
    Ok(galaxy)
}

/// Rotation-axis obliquity -> orientation quaternion (the same convention as `solar_system`).
///
/// Star rotation-axis obliquities have **no measured data yet** (`galaxy_data` is all zeros), so this actually
/// yields the identity quaternion. The function is kept so that "it takes effect once data exists" - filling in
/// `obliquity_deg` makes the star turn without any code change.
fn tilt_rotation(s: &StarSystem) -> Rotation {
    let half = s.obliquity_deg.to_radians() / 2.0;
    Rotation::from_xyzw(half.sin(), 0.0, 0.0, half.cos())
}

/// A star's **sector origin + in-frame offset** in the Milky Way's coordinate system (m).
///
/// These are the same quantities [`build_nearby_stars`] uses when it computes frames, exposed separately so callers can validate
/// or place frames themselves.
pub fn stellar_position(s: &StarSystem) -> Option<(f64, f64, f64)> {
    s.galactic_xyz_meters().into()
}

/// Pinned at compile time: the catalogue is not empty.
const _: () = {
    assert!(!NEARBY_STARS.is_empty());
};
/// Register the catalogue's stars as **gravity sources** ([`build_nearby_stars`] must have been called first).
///
/// Returns how many were registered. The gravity source of each star:
///
/// - `body` comes from [`mps_formula::stellar_bodies::stellar_body`] (GM is converted from the mass multiple times
///   `SUN_GM`, and J2..J6 are all 0 = not measured);
/// - `frame` is its `Star` frame and `position` is **zero** in that frame (the star sits at its own frame's origin);
/// - `max_sh_degree = 0` (point mass; the spherical harmonics of a star need dedicated photometric data).
///
/// # Why it is not called automatically
///
/// The **number of gravity sources directly sets the cost of each step's force evaluation**. 29 stars plus their planets would make a
/// scene with a single ship evaluate gravity 30 times per step - while most scenes only care about **the nearest one**.
/// So "build the frames" (cheap, necessary topology) and "register gravity sources" (expensive, optional) are kept apart and left
/// to the caller. Call this to register all of them; use `add_celestial` and pick yourself if you only need a few.
pub fn register_stellar_gravity(world: &mut CosmosWorld, frames: &StellarFrames) -> usize {
    use crate::gravity::CelestialSource;
    let mut registered = 0;
    for (name, star_frame) in &frames.stars {
        let Some(body) = mps_formula::stellar_bodies::stellar_body(name) else {
            // Present in the catalogue but not in the gravity-source table - should not happen (both tables share one source), so skip rather than panic.
            continue;
        };
        let mut source = CelestialSource::new(body, 0);
        // **position is an in-frame coordinate** (when the source declares a `frame`).
        //
        // The star sits at its own frame's origin, hence ZERO. Do **not** put root-frame coordinates here:
        // `CosmosWorld::localize_celestials_for` returns `src.position` directly when "source frame == probe frame"
        // (world.rs), i.e. it treats it as an in-frame coordinate. Putting root-frame coordinates here would
        // send the gravity source 4e16 m away, make gravity 0 - **and raise no error** (measured: the 200-step
        // displacement is bit-identical to "there is no gravity source at all").
        source.position = Vector::ZERO;
        source.frame = Some(*star_frame);
        world.add_celestial(source);
        registered += 1;
    }
    registered
}

/// Register only the `n` stars **closest to the Sun** (in catalogue order, the catalogue is sorted by distance).
///
/// This is the entry point for "performance-sensitive scenes": registering all 29 is usually unnecessary, and the nearest few are the ones
/// that actually shape the orbit. Returns how many were registered.
pub fn register_nearest_stellar_gravity(
    world: &mut CosmosWorld,
    frames: &StellarFrames,
    n: usize,
) -> usize {
    use crate::gravity::CelestialSource;
    let mut registered = 0;
    for (name, star_frame) in frames.stars.iter().take(n) {
        let Some(body) = mps_formula::stellar_bodies::stellar_body(name) else {
            continue;
        };
        let mut source = CelestialSource::new(body, 0);
        // **position is an in-frame coordinate** (when the source declares a `frame`).
        //
        // The star sits at its own frame's origin, hence ZERO. Do **not** put root-frame coordinates here:
        // `CosmosWorld::localize_celestials_for` returns `src.position` directly when "source frame == probe frame"
        // (world.rs), i.e. it treats it as an in-frame coordinate. Putting root-frame coordinates here would
        // send the gravity source 4e16 m away, make gravity 0 - **and raise no error** (measured: the 200-step
        // displacement is bit-identical to "there is no gravity source at all".
        source.position = Vector::ZERO;
        source.frame = Some(*star_frame);
        world.add_celestial(source);
        registered += 1;
    }
    registered
}
