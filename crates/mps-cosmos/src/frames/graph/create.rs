//! Building graphs: add roots, add child frames, add sector blocks.
//!
//! Every entry point ultimately lands on the single allocation point [`FrameGraph::push_child`](super::FrameGraph)
//! (except root frames, whose parent is `None`).

use super::FrameGraph;
use crate::frames::{Frame, FrameError, FrameId, FrameLevel};
use crate::offset::Offset;
use crate::sector::{SectorIndex, SectorLattice};
use rapier3d::prelude::{Rotation, Vector};

impl FrameGraph {
    /// Create a new root frame (its origin is `ZERO` in root coordinates and its orientation is identity).
    ///
    /// Multiple roots are legal: two unrelated galaxies, one tree each. Asking for coordinates across trees yields
    /// [`FrameError::DifferentRoot`] - which is exactly how "there is no common frame between them" is expressed.
    pub fn add_root(&mut self) -> FrameId {
        let id = FrameId::from_index(self.frames.len() as u32);
        self.frames.push(Some(Frame {
            id,
            parent: None,
            origin: Offset::ZERO,
            origin_velocity: Vector::ZERO,
            rotation: None,
            angular_velocity: Vector::ZERO,
            level: None,
            sector: None,
            domain: None,
            name: None,
        }));
        // Keep the anchor table parallel to the frame table (see `FrameGraph::set_archive_anchor`).
        self.anchors.push(None);
        id
    }

    /// Create a new root frame **with a level** (the top of the standard chain, usually the universe or a galaxy).
    ///
    /// See .
    pub fn add_root_leveled(&mut self, level: FrameLevel) -> FrameId {
        let id = self.add_root();
        if let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        {
            slot.level = Some(level);
        }
        id
    }

    /// Create a frame under `parent` with its origin offset by `origin` from the parent (optional orientation `rotation`).
    ///
    /// Depth limit: returns
    /// [`FrameError::DepthExceeded`] when `depth(parent) + 1 > MAX_FRAME_DEPTH`, and a non-finite `origin` returns
    /// [`FrameError::NonFiniteOrigin`].
    ///
    /// Angular velocity is zero: a static frame. Use [`Self::add_child_spinning`] for a rotating one.
    /// **Declares no level** - this is the generic entry point kept for old callers; the standard chain uses
    /// [`Self::add_child_leveled`].
    pub fn add_child(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
    ) -> Result<FrameId, FrameError> {
        self.push_child(parent, origin, rotation, Vector::ZERO, None, None, None)
    }

    /// Create a **rotating** frame under `parent`: orientation `rotation` and angular velocity
    /// `angular_velocity` (measured in the parent frame, rad/s).
    ///
    /// A planet-fixed frame is exactly this: `rotation` is the orientation at the current epoch,
    /// `angular_velocity = (0, 0, rotation_rate)`, and `step` advances the orientation on every step.
    /// A body living in such a frame receives the Coriolis and centrifugal forces.
    ///
    pub fn add_child_spinning(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
        angular_velocity: Vector,
    ) -> Result<FrameId, FrameError> {
        self.push_child(parent, origin, rotation, angular_velocity, None, None, None)
    }

    /// Create a frame under `parent` following the **standard levels**, validating level monotonicity.
    ///
    /// Returns
    /// [`FrameError::LevelOutOfOrder`] when the parent declares a level and `parent.level.can_parent(child)` is false. An unannotated parent cannot be validated and is allowed
    /// (old graphs carry no level information; rejecting them would break compatibility instead).
    ///
    /// `origin` / `rotation` / `angular_velocity` have the same meaning as
    /// in [`Self::add_child_spinning`].
    ///
    /// # This does **not** build a sector block
    ///
    /// Passing `FrameLevel::Sector` only yields a **level tag** (`Frame::sector()` is
    /// `None`). A real lattice block goes through [`Self::add_sector`] - its origin is computed from the lattice and does not accept a
    /// free offset. See [`super::super::hierarchy::sector`].
    ///
    pub fn add_child_leveled(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
        angular_velocity: Vector,
        level: FrameLevel,
    ) -> Result<FrameId, FrameError> {
        let parent_level = self.frame(parent).ok_or(FrameError::UnknownParent)?.level();
        if let Some(pl) = parent_level
            && !pl.can_parent(level)
        {
            return Err(FrameError::LevelOutOfOrder {
                parent: pl,
                child: level,
            });
        }
        // "Deeper" is not the whole rule for every level: a multi-star barycentre is an
        // anchor *inside* a galaxy, not a top-level object, so it may only hang from the
        // two levels that own a region of space. Everything else is rejected here rather
        // than discovered later as a graph whose coordinates convert but mean nothing.
        if level == FrameLevel::Barycenter
            && let Some(pl) = parent_level
            && !matches!(pl, FrameLevel::Galaxy | FrameLevel::Sector)
        {
            return Err(FrameError::LevelOutOfOrder {
                parent: pl,
                child: level,
            });
        }
        self.push_child(
            parent,
            origin,
            rotation,
            angular_velocity,
            Some(level),
            None,
            None,
        )
    }

    /// Create a **sector** frame under the galaxy frame `galaxy` with its origin computed from an i128 lattice.
    ///
    /// This is the only legal way to create a sector block: the origin **must not** be supplied freely by the caller. A sector is a uniform lattice,
    /// `origin = index × 2^edge_exp` is exactly representable and adjacent sectors are always one edge length apart - those two
    /// exactness properties are the entire reason for using integers instead of floating-point offsets. Allowing a free offset throws them
    /// away.
    ///
    /// # The parent must be a galaxy
    ///
    /// The integer index is meaningless without a galaxy origin to measure it from, so a sector whose declared parent
    /// is any other level is rejected with [`FrameError::LevelOutOfOrder`] - not only the "shallower" ones. The general
    /// level rule ([`FrameLevel::can_parent`]) accepts *any* strictly deeper child, which is why `Universe -> Sector`
    /// and `Domain -> Sector` used to pass here and then be reported by [`FrameGraph::validate_structure`] as
    /// [`StructureIssueKind::SectorOutsideGalaxy`](super::StructureIssueKind::SectorOutsideGalaxy): a graph whose
    /// coordinates convert but whose index attributes space to nothing. Rejecting at the constructor is the same rule
    /// the validator applies, applied at the first moment the caller can be told.
    ///
    /// An **unannotated** parent (no declared level) is still accepted, for the same compatibility reason as
    /// [`Self::add_child_leveled`]: old graphs carry no level information, and rejecting them would break loading
    /// instead of telling anyone anything. Such a graph remains unvalidatable, and `validate_structure` still reports
    /// the sector as outside a galaxy.
    ///
    /// Rejected when: `galaxy` does not exist, its declared level is not [`FrameLevel::Galaxy`], the index exceeds
    /// `2^52` (the origin stops being exact), or converting index to origin fails.
    ///
    pub fn add_sector(
        &mut self,
        galaxy: FrameId,
        lattice: SectorLattice,
        index: SectorIndex,
    ) -> Result<FrameId, FrameError> {
        let origin = lattice
            .origin_of(index)
            .ok_or(FrameError::SectorIndexOutOfRange)?;
        let parent_level = self.frame(galaxy).ok_or(FrameError::UnknownParent)?.level();
        if let Some(pl) = parent_level
            && pl != FrameLevel::Galaxy
        {
            return Err(FrameError::LevelOutOfOrder {
                parent: pl,
                child: FrameLevel::Sector,
            });
        }
        self.push_child(
            galaxy,
            origin,
            None,
            Vector::ZERO,
            Some(FrameLevel::Sector),
            Some((index, lattice.edge_exp())),
            None,
        )
    }

    /// Create a **domain** frame under the universe frame `universe` with its origin computed from a BigInt lattice.
    ///
    /// Isomorphic to [`Self::add_sector`], except that the index has arbitrary precision and the origin is **not** bit-exact
    /// (a domain is a coarse anchor, see the [`crate::domain`] module docs).
    ///
    /// Rejected when: `universe` does not exist or the level does not allow it (a domain must sit below `FrameLevel::Domain`),
    /// the index exceeds 256 bits ([`FrameError::DomainIndexOutOfRange`]), or converting the origin overflows.
    ///
    pub fn add_domain(
        &mut self,
        universe: FrameId,
        lattice: crate::domain::DomainLattice,
        index: crate::domain::DomainIndex,
    ) -> Result<FrameId, FrameError> {
        let origin = lattice
            .origin_of(&index)
            .ok_or(FrameError::DomainIndexOutOfRange)?;
        // Encoding happens once here and is cached in the frame: the arena copies only these 96 bytes per body per step, with no allocation.
        let entry = crate::domain::DomainEntry::new(index, lattice.edge_exp())
            .ok_or(FrameError::DomainIndexOutOfRange)?;
        let parent_level = self
            .frame(universe)
            .ok_or(FrameError::UnknownParent)?
            .level();
        if let Some(pl) = parent_level
            && !pl.can_parent(FrameLevel::Domain)
        {
            return Err(FrameError::LevelOutOfOrder {
                parent: pl,
                child: FrameLevel::Domain,
            });
        }
        self.push_child(
            universe,
            origin,
            None,
            Vector::ZERO,
            Some(FrameLevel::Domain),
            None,
            Some(entry),
        )
    }
}
