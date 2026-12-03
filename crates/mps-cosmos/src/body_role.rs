//! **What a body is**, as an explicit host declaration.
//!
//! # Why this is stored and not derived
//!
//! A body's role looks derivable from its frame - a planet hangs under a `StellarSystem`
//! frame at level `Planet` - and for a graph built the documented way it is. But
//! [`FrameScope::assign_local`](crate::frame_scope::FrameScope::assign_local) accepts **any**
//! frame, and `cosmos_body_reparent_frame` exposes that to C: a host may put a planet body in a
//! sector frame, or a debris fragment of a belt into the galaxy frame. Then the frame says
//! nothing about what the body is, and derivation would return a confident wrong answer.
//!
//! So the class is a declaration the host makes, stored per body, and the frame tree is used
//! only to **report** a contradiction - never to override the declaration. Being explicit is
//! what makes the unlucky cases expressible; deriving is what makes them silently wrong.
//!
//! # Precedence
//!
//! The class wins. `set_body_class` does not reject a body whose frame disagrees, because both
//! orders have to work: a host may attach a body first and classify it later, or classify it
//! while it is still unframed and attach it afterwards. A disagreement is surfaced by
//! [`BodyClass::contradicts_frame_level`] so a caller can log or fail on its own terms.
//!
//! # Relationship to `PlanetClass`
//!
//! [`PlanetClass`] already distinguishes an S-type planet (orbits one star) from a P-type one
//! (orbits the barycentre), and [`StarSystem::attach_planet`](crate::star_system::StarSystem)
//! encodes that in the frame's origin. Here it is carried explicitly, because a declared class
//! has to survive a body being moved to another frame without changing meaning.

use crate::frames::{FrameId, FrameLevel};
use crate::star_system::PlanetClass;

/// What a body is, as the host declares it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyClass {
    /// A star of the system `system` (the anchor at level 4/5 it belongs to).
    Star {
        /// The stellar-system frame the star belongs to.
        system: FrameId,
    },
    /// A planet of `system`, with its orbital configuration.
    Planet {
        /// The stellar-system frame the planet belongs to.
        system: FrameId,
        /// S-type (one star) or P-type (the barycentre).
        class: PlanetClass,
    },
    /// A satellite of `primary` (a planet, or another satellite in a hierarchical moon system).
    Satellite {
        /// The body this one orbits.
        primary: FrameId,
    },
    /// A comet: an orbit around `system`, evaluated rather than integrated.
    Comet {
        /// The stellar-system frame the comet belongs to.
        system: FrameId,
    },
    /// One body of a parametrised belt around `system`.
    ///
    /// A belt is generated, not stored (see [`crate::belt`]), so this exists only for the
    /// handful of belt bodies a near-field query materialises into real rigid bodies.
    Asteroid {
        /// The stellar-system frame the belt belongs to.
        system: FrameId,
    },
}

impl BodyClass {
    /// The frame this class hangs from, when it names one.
    ///
    /// Used for diagnostics and for the archive: a host that restores bodies before frames can
    /// check that the reference is resolvable.
    pub fn primary_frame(self) -> FrameId {
        match self {
            Self::Star { system }
            | Self::Planet { system, .. }
            | Self::Comet { system }
            | Self::Asteroid { system } => system,
            Self::Satellite { primary } => primary,
        }
    }

    /// Whether this declaration is inconsistent with a frame at `level`.
    ///
    /// `None` means the frame carries no level and therefore cannot disagree. This is a
    /// **report**, not a gate: the class remains authoritative (see the module docs).
    pub fn contradicts_frame_level(self, level: Option<FrameLevel>) -> bool {
        let Some(level) = level else {
            return false;
        };
        match self {
            Self::Star { .. } => {
                !matches!(level, FrameLevel::StellarSystem | FrameLevel::Barycenter)
            }
            Self::Planet { .. } => level != FrameLevel::Planet,
            Self::Satellite { .. } => level != FrameLevel::Satellite,
            Self::Comet { .. } | Self::Asteroid { .. } => {
                // A comet or a belt fragment has no level of its own; it lives in whatever frame
                // its orbit is expressed in. Only a frame finer than a planet is implausible.
                !matches!(
                    level,
                    FrameLevel::Galaxy
                        | FrameLevel::Sector
                        | FrameLevel::Planet
                        | FrameLevel::Barycenter
                        | FrameLevel::StellarSystem
                )
            }
        }
    }

    /// The class kind as a byte, for the archive (see `domain_store`).
    ///
    /// Kept next to the type instead of inside the encoder so a new variant cannot be added
    /// without the compiler pointing at the missing arm here.
    pub(crate) fn tag(self) -> u8 {
        match self {
            Self::Star { .. } => 0,
            Self::Planet {
                class: PlanetClass::Barycenter,
                ..
            } => 1,
            Self::Planet {
                class: PlanetClass::SingleStar { .. },
                ..
            } => 2,
            Self::Satellite { .. } => 3,
            Self::Comet { .. } => 4,
            Self::Asteroid { .. } => 5,
        }
    }
}
