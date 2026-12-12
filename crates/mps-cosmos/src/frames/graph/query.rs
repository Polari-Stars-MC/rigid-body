//! Topology queries: depth, root, ancestry, the interaction gate, the single-level rotation check.
//!
//! Everything here is **read-only** and walks the parent chain. The chain length has a hard cap
//! ([`MAX_FRAME_DEPTH`](crate::frames::MAX_FRAME_DEPTH)), so every loop must
//! terminate - yet `depth` still checks the cap explicitly and reports `DepthExceeded`: the graph cannot in theory be built into an over-deep
//! chain (that is rejected at build time), so if it ever happens the internals are inconsistent, and an error beats an infinite loop.
//!
//! The same convention holds for the parent-chain walks of this module: a walk that passes
//! `MAX_FRAME_DEPTH` hops has left the shape the builders can produce (an archive restore or a
//! future edit path is a **trust boundary** that need not share the builders' invariants), so it
//! reports `DepthExceeded` / `false` instead of spinning. On a graph built through the public API
//! the guard never fires: the deepest legal chain is exactly `MAX_FRAME_DEPTH` hops long.

use super::FrameGraph;
use crate::frames::{FrameError, FrameId};
use crate::offset::Position;
use crate::sector::SectorIndex;
use rapier3d::prelude::Vector;

impl FrameGraph {
    /// Iterate all live frame handles (ascending index). FrameGraph does not expose its internal Vec, so
    /// "which frames live under this domain" can only be answered with this plus [Self::is_ancestor].
    pub fn ids(&self) -> impl Iterator<Item = FrameId> + '_ {
        self.frames
            .iter()
            .enumerate()
            .filter_map(|(i, f)| f.as_ref().map(|_| FrameId::from_index(i as u32)))
    }

    /// Depth of a frame (root = 0).
    pub fn depth(&self, id: FrameId) -> Result<u32, FrameError> {
        let mut depth = 0u32;
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            match f.parent {
                None => return Ok(depth),
                Some(parent) => {
                    depth += 1;
                    if depth > crate::frames::MAX_FRAME_DEPTH {
                        // The graph cannot be built into this shape (add_child rejects it),
                        // so seeing it means the internals are inconsistent: report a depth error instead of looping forever.
                        return Err(FrameError::DepthExceeded);
                    }
                    cur = parent;
                }
            }
        }
    }

    /// The root frame this frame belongs to.
    ///
    /// The walk is capped at [`MAX_FRAME_DEPTH`](crate::frames::MAX_FRAME_DEPTH) hops: a longer
    /// chain cannot be built through the constructors, so seeing one means the graph came from a
    /// path that does not share their invariants (archive / edit), and a depth error beats an
    /// infinite loop.
    pub fn root_of(&self, id: FrameId) -> Result<FrameId, FrameError> {
        let mut cur = id;
        let mut hops = 0u32;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            match f.parent {
                None => return Ok(f.id),
                Some(parent) => {
                    hops += 1;
                    if hops > crate::frames::MAX_FRAME_DEPTH {
                        return Err(FrameError::DepthExceeded);
                    }
                    cur = parent;
                }
            }
        }
    }

    /// Whether `a` is an ancestor of `b` (equality counts).
    ///
    /// Same hop cap as [`Self::root_of`]: past `MAX_FRAME_DEPTH` hops the answer cannot come from a
    /// graph the constructors can build, so it reports `false` (not an ancestor **on this chain**)
    /// instead of looping forever.
    pub fn is_ancestor(&self, a: FrameId, b: FrameId) -> bool {
        let mut cur = b;
        let mut hops = 0u32;
        loop {
            let Some(f) = self.frame(cur) else {
                return false;
            };
            if f.id == a {
                return true;
            }
            match f.parent {
                None => return false,
                Some(parent) => {
                    hops += 1;
                    if hops > crate::frames::MAX_FRAME_DEPTH {
                        return false;
                    }
                    cur = parent;
                }
            }
        }
    }

    /// Level gate: whether two frames may compute an interaction directly.
    ///
    /// The rule is **ancestry** (or the same frame): adjacent scales on one chain share the same space and may do
    /// near-field / far-field computation; between sibling trees (two different galaxies, two different stars) there is no natural common
    /// frame, so a bridge frame must be created explicitly first, otherwise no interaction is computed.
    ///
    /// This is only the **level** gate and does not answer "how far apart" - the spatial criterion (near-field threshold, softening radius)
    /// is still up to the caller per its own physics.
    pub fn can_interact(&self, a: FrameId, b: FrameId) -> bool {
        self.is_ancestor(a, b) || self.is_ancestor(b, a)
    }

    /// Check whether this frame can carry **rotating-frame dynamics**: it may rotate itself, but no ancestor may be rotating.
    ///
    /// # Why ancestors must not rotate
    ///
    /// The fictitious forces of a single-level rotating frame have the standard form:
    ///
    /// ```text
    /// a_rot = a_inertial − 2ω×v − ω×(ω×r)
    /// ```
    ///
    /// With two nested rotations, `a_inertial` itself first has to be transformed from the inertial frame into the intermediate frame, `ω` becomes
    /// the vector obtained by composing the angular velocities hop by hop through the orientations, and `r` needs transforming too - the formulae are still the same set,
    /// but all three terms are now in another coordinate system, and this crate does not implement hop-by-hop transforms yet.
    ///
    /// So it is **rejected explicitly** rather than approximated: the approximation is silently wrong when the axes are not coaxial (it happens to be right when they are,
    /// which is the hardest kind of bug to find). A planet-fixed frame (the planet spins about its own axis, the star frame does not) is
    /// single-level, and that is exactly the case this stage is meant to cover.
    ///
    /// See .
    pub fn check_single_level_rotation(&self, id: FrameId) -> Result<Vector, FrameError> {
        // Borrow rather than copy: `Frame` now contains a `BigInt` (the domain index) and is no longer `Copy`.
        let f = self.frame(id).ok_or(FrameError::UnknownFrame)?;
        let mut cur = f;
        let mut hops = 0u32;
        while let Some(parent_id) = cur.parent() {
            // Same hop cap as `depth`: a chain past `MAX_FRAME_DEPTH` cannot come from
            // the constructors, so report it instead of walking for ever.
            hops += 1;
            if hops > crate::frames::MAX_FRAME_DEPTH {
                return Err(FrameError::DepthExceeded);
            }
            let parent = self.frame(parent_id).ok_or(FrameError::UnknownFrame)?;
            if parent.is_spinning() {
                return Err(FrameError::NestedRotationNotSupported);
            }
            cur = parent;
        }
        Ok(cur.angular_velocity())
    }

    /// Which sector a **galaxy-coordinate** point belongs to - looked up with the lattice parameters of the sector frames already in the graph.
    ///
    /// Usage and semantics: the sector subdivision has to be globally consistent (one galaxy uses a single edge length), so this takes
    /// the `edge_exp` of **any** sector frame; when the graph has no sector frame yet it returns `None` (no subdivision,
    /// so there is no membership to speak of). `SectorLattice::index_of` does it with exact division, **not** an approximation.
    ///
    /// Note that a frame built by `add_child_leveled(.., Sector)` carries no lattice parameters and is skipped - such a frame
    /// is only a level tag, not a block. See [`crate::frames::hierarchy::sector`].
    pub fn sector_of(&self, galaxy_local: Position) -> Option<SectorIndex> {
        let edge_exp = self
            .frames
            .iter()
            .flatten()
            .find_map(|f| f.sector.map(|(_, e)| e))?;
        crate::sector::SectorLattice::new(edge_exp)?.index_of(galaxy_local)
    }

    /// Which domain a **world-coordinate** point belongs to - looked up with the lattice parameters of the domain frames already in the graph.
    ///
    /// Isomorphic to [`Self::sector_of`]: it returns `None` when the graph has no domain frame yet (no subdivision, so
    /// no membership). The domain index is a `BigInt`, so any world coordinate, however distant, has a single answer.
    ///
    /// Note that the result is **coarse**: the domain edge length is far larger than any internal structure, and `f64 → BigInt` keeps only
    /// the significant bits f64 already had. This level's job is "which block does it fall into", not exact subdivision.
    pub fn domain_of(&self, world: Position) -> Option<crate::domain::DomainIndex> {
        let edge_exp = self
            .frames
            .iter()
            .flatten()
            .find_map(|f| f.domain.as_ref().map(|d| d.edge_exp()))?;
        crate::domain::DomainLattice::new(edge_exp)?.index_of(world)
    }
    /// Look a frame up **by name** (first match; names need not be unique).
    ///
    /// The name is the natural key between the host and the data layer: the built-in star catalogue uses star names, exoplanets use planet names. With
    /// this entry point the C ABI need not make the host store frame ids, and the `build_*` entry points need no output arrays.
    ///
    /// The complexity is an `O(n)` linear scan - the frame count is scene-sized (tens to hundreds), not worth maintaining
    /// a reverse index and keeping it in sync on `set_name` (that introduces the whole class of
    /// "index disagrees with the truth" bugs). Optimise when frequent lookup by name is genuinely needed.
    pub fn frame_by_name(&self, name: &str) -> Option<FrameId> {
        self.frames
            .iter()
            .flatten()
            .find(|f| f.name() == Some(name))
            .map(|f| f.id())
    }

    /// All frames whose name equals `name` (duplicate names are possible in hand-built scenes).
    pub fn frames_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = FrameId> + 'a {
        self.frames
            .iter()
            .flatten()
            .filter(move |f| f.name() == Some(name))
            .map(|f| f.id())
    }
}
