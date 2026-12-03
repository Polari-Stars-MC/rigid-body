//! Star systems as frames: a barycentre plus the stellar-system frame that hangs from it.
//!
//! # The mapping this type exists to make executable
//!
//! The chain has eight levels and level 5 is the **stellar system**, not a star (see
//! [`crate::frames::hierarchy::star`]). An individual star is an anchor point plus orbital
//! elements *inside* that frame. Two consequences follow, and until now they were only
//! written down in prose:
//!
//! - the stellar-system frame's origin sits on the barycentre, so `origin_local ≈ 0` and the
//!   f64 grid is spent on the planets rather than on the distance to the galaxy;
//! - a planet hangs from that same frame, and the *origin* distinguishes the two orbital
//!   configurations:
//!
//! | class | frame origin | meaning |
//! | --- | --- | --- |
//! | S-type | the star's anchor position | the planet orbits one star |
//! | P-type | the barycentre (`0`) | the planet orbits the whole multiple system |
//!
//! Building that by hand is where a mix-up is invisible: a planet parented to a frame whose
//! origin is the *other* star still converts and still integrates, and nothing complains.
//! [`StarSystem::build`] derives the barycentre from the star masses and then hands out the
//! two attach points, so the classification is a parameter instead of a comment.
//!
//! # Single stars
//!
//! A one-star system is the degenerate case: there is no relative orbit to speak of, so the
//! star's elements are ignored and it sits on the barycentre. Passing a non-zero semi-major
//! axis with one star is not an error - the value simply has no second body to refer to, and
//! the resulting system still has `origin_local = 0`.

use crate::frames::{Anchored, FrameError, FrameGraph, FrameId, FrameLevel};
use crate::offset::{Offset, Position};
use mps_formula::ffi::OrbitalElements;
use mps_formula::spaceflight::kepler::elements_to_state;

/// Why a star system could not be built.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StarSystemError {
    /// A system needs at least one star.
    NoStars,
    /// A mass, an axis or an angle was not finite, or a mass was not positive.
    InvalidStar,
    /// An eccentricity outside `[0, 1)`: not a closed orbit.
    InvalidEccentricity,
    /// The orbital elements could not be converted to a position.
    InvalidOrbit,
    /// The frame graph refused a frame (wrong parent level, depth, unknown frame).
    Frame(FrameError),
}

impl From<FrameError> for StarSystemError {
    fn from(error: FrameError) -> Self {
        Self::Frame(error)
    }
}

/// One star of a multiple system: a mass and the orbit it describes around the barycentre.
///
/// The elements are the star's own orbit *relative to the barycentre*, which is what makes a
/// two-body system's barycentre computable from masses alone.
#[derive(Clone, Copy, Debug)]
pub struct StarSpec {
    /// Mass [kg].
    pub mass_kg: f64,
    /// Semi-major axis of this star's orbit around the barycentre [m].
    pub semi_major_axis_m: f64,
    /// Eccentricity, `0 <= e < 1`.
    pub eccentricity: f64,
    /// Inclination [rad].
    pub inclination_rad: f64,
    /// Longitude of the ascending node [rad].
    pub raan_rad: f64,
    /// Argument of periapsis [rad].
    pub argument_of_periapsis_rad: f64,
    /// True anomaly at the epoch [rad].
    pub phase_rad: f64,
}

impl StarSpec {
    /// A circular orbit in the reference plane: the common case, and the one a fixture wants.
    pub fn circular(mass_kg: f64, semi_major_axis_m: f64) -> Self {
        Self {
            mass_kg,
            semi_major_axis_m,
            eccentricity: 0.0,
            inclination_rad: 0.0,
            raan_rad: 0.0,
            argument_of_periapsis_rad: 0.0,
            phase_rad: 0.0,
        }
    }

    /// A star sitting exactly on the barycentre (the single-star case, and the primary of a
    /// system whose secondary is negligible).
    pub fn centred(mass_kg: f64) -> Self {
        Self::circular(mass_kg, 0.0)
    }

    fn validate(self) -> Result<(), StarSystemError> {
        if !self.mass_kg.is_finite() || self.mass_kg <= 0.0 {
            return Err(StarSystemError::InvalidStar);
        }
        for value in [
            self.semi_major_axis_m,
            self.inclination_rad,
            self.raan_rad,
            self.argument_of_periapsis_rad,
            self.phase_rad,
        ] {
            if !value.is_finite() {
                return Err(StarSystemError::InvalidStar);
            }
        }
        if !(0.0..1.0).contains(&self.eccentricity) {
            return Err(StarSystemError::InvalidEccentricity);
        }
        Ok(())
    }

    /// Position at the epoch, relative to the barycentre.
    ///
    /// `mu` is the system's gravitational parameter. With one star there is no relative orbit,
    /// so the answer is the origin regardless of the elements.
    fn position_at_epoch(self, mu: f64, single: bool) -> Result<Position, StarSystemError> {
        if single || self.semi_major_axis_m == 0.0 {
            return Ok(Position::ORIGIN);
        }
        if !mu.is_finite() || mu <= 0.0 {
            return Err(StarSystemError::InvalidOrbit);
        }
        let elements = OrbitalElements {
            semi_major_axis: self.semi_major_axis_m,
            eccentricity: self.eccentricity,
            inclination: self.inclination_rad,
            raan: self.raan_rad,
            argument_of_periapsis: self.argument_of_periapsis_rad,
            true_anomaly: self.phase_rad,
        };
        let state = elements_to_state(elements, mu).ok_or(StarSystemError::InvalidOrbit)?;
        Ok(Position::new(
            state.position.x,
            state.position.y,
            state.position.z,
        ))
    }
}

/// The barycentre in the parent frame and each star's offset from it, in the order given.
///
/// One function so [`StarSystem::build`] and [`StarSpec::star_offsets`] cannot disagree: a host
/// that places an S-type planet must get the same origin the builder would have used.
fn stars_relative_to_the_barycenter(
    mu: f64,
    stars: &[StarSpec],
) -> Result<(Vec<Position>, Position), StarSystemError> {
    let single = stars.len() == 1;
    let mut positions = Vec::with_capacity(stars.len());
    for star in stars {
        positions.push(star.position_at_epoch(mu, single)?);
    }
    let total_mass: f64 = stars.iter().map(|s| s.mass_kg).sum();
    if !total_mass.is_finite() || total_mass <= 0.0 {
        return Err(StarSystemError::InvalidStar);
    }
    let mut weighted = [0.0f64; 3];
    for (star, position) in stars.iter().zip(&positions) {
        let (x, y, z) = position.xyz();
        let weight = star.mass_kg / total_mass;
        weighted[0] += weight * x;
        weighted[1] += weight * y;
        weighted[2] += weight * z;
    }
    let barycenter = Position::new(weighted[0], weighted[1], weighted[2]);
    let (bx, by, bz) = barycenter.xyz();
    let offsets = positions
        .iter()
        .map(|position| {
            let (x, y, z) = position.xyz();
            Position::new(x - bx, y - by, z - bz)
        })
        .collect();
    Ok((offsets, barycenter))
}

/// How a planet attaches to a star system.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanetClass {
    /// S-type: the planet orbits the star at this index; the frame origin is that star.
    SingleStar {
        /// Index into [`StarSystem::stars`].
        star: usize,
    },
    /// P-type: the planet orbits the barycentre; the frame origin is `0`.
    Barycenter,
}

/// A built star system: the two frames plus where each star ended up.
#[derive(Clone, Debug)]
pub struct StarSystem {
    barycenter: FrameId,
    system: FrameId,
    stars: Vec<Anchored>,
    barycenter_position: Position,
}

impl StarSystem {
    /// Builds the barycentre and the stellar-system frame for `stars` under `parent`.
    ///
    /// `parent` must be a galaxy or a sector (the frame graph enforces that a barycentre is an
    /// anchor inside a galaxy, not a top-level object). `mu` is the system's gravitational
    /// parameter, used only to place the stars at the epoch.
    ///
    /// The barycentre is the **mass-weighted mean** of the star positions, so it is where the
    /// stars' own orbits balance; the stellar-system frame is then created on top of it with a
    /// zero origin, which is the property that keeps the f64 grid for the planets.
    pub fn build(
        graph: &mut FrameGraph,
        parent: FrameId,
        mu: f64,
        stars: &[StarSpec],
    ) -> Result<Self, StarSystemError> {
        if stars.is_empty() {
            return Err(StarSystemError::NoStars);
        }
        for star in stars {
            star.validate()?;
        }

        // The mass-weighted barycentre in the parent frame, and each star's offset from it.
        let (offsets, barycenter_position) = stars_relative_to_the_barycenter(mu, stars)?;

        let barycenter = graph.add_child_leveled(
            parent,
            Offset::new(
                barycenter_position.xyz().0,
                barycenter_position.xyz().1,
                barycenter_position.xyz().2,
            ),
            None,
            rapier3d::prelude::Vector::ZERO,
            FrameLevel::Barycenter,
        )?;
        let system = graph.add_child_leveled(
            barycenter,
            Offset::ZERO,
            None,
            rapier3d::prelude::Vector::ZERO,
            FrameLevel::StellarSystem,
        )?;

        // Stars are anchors, not frames: their coordinates are expressed in the system frame,
        // whose origin is the barycentre, so subtracting the mean above puts the system origin
        // at zero and leaves each star at its own offset from it.
        let stars = offsets
            .iter()
            .map(|offset| Anchored::new(system, *offset))
            .collect();

        Ok(Self {
            barycenter,
            system,
            stars,
            barycenter_position,
        })
    }

    /// The barycentre frame (level 4).
    pub fn barycenter(&self) -> FrameId {
        self.barycenter
    }

    /// The stellar-system frame (level 5), whose origin is the barycentre.
    pub fn system(&self) -> FrameId {
        self.system
    }

    /// Where each star sits, in the system frame.
    pub fn stars(&self) -> &[Anchored] {
        &self.stars
    }

    /// The barycentre's position in the parent frame.
    pub fn barycenter_position(&self) -> Position {
        self.barycenter_position
    }

    /// Creates a planet frame for `class` under the system frame.
    ///
    /// The *origin* is the classification: an S-type planet's frame sits on its star, a P-type
    /// planet's frame sits on the barycentre. The planet then orbits that origin, so a frame
    /// created for the wrong class silently integrates the wrong trajectory - which is exactly
    /// why the class is a parameter here rather than something the caller arranges by hand.
    pub fn attach_planet(
        graph: &mut FrameGraph,
        system: &StarSystem,
        class: PlanetClass,
    ) -> Result<FrameId, StarSystemError> {
        let origin = match class {
            PlanetClass::Barycenter => Offset::ZERO,
            PlanetClass::SingleStar { star } => {
                let anchor = system.stars.get(star).ok_or(StarSystemError::InvalidStar)?;
                let (x, y, z) = anchor.local().xyz();
                Offset::new(x, y, z)
            }
        };
        attach_planet_at(graph, system.system, origin)
    }
}

/// Where each star sits relative to the barycentre, in the order given.
///
/// The same computation [`StarSystem::build`] performs, exposed so a host that only kept the
/// description (the C ABI does, for example) can place an S-type planet on a star without
/// reproducing the mass weighting - and without the chance of doing it differently.
pub fn star_offsets(mu: f64, stars: &[StarSpec]) -> Result<Vec<Position>, StarSystemError> {
    if stars.is_empty() {
        return Err(StarSystemError::NoStars);
    }
    for star in stars {
        star.validate()?;
    }
    Ok(stars_relative_to_the_barycenter(mu, stars)?.0)
}

/// Creates a planet frame under `system`, with its origin at `origin` in that frame.
///
/// The primitive behind [`StarSystem::attach_planet`]: the zero offset means "orbits the
/// barycentre" (P-type), a star's offset means "orbits that star" (S-type).
pub fn attach_planet_at(
    graph: &mut FrameGraph,
    system: FrameId,
    origin: Offset,
) -> Result<FrameId, StarSystemError> {
    Ok(graph.add_child_leveled(
        system,
        origin,
        None,
        rapier3d::prelude::Vector::ZERO,
        FrameLevel::Planet,
    )?)
}
