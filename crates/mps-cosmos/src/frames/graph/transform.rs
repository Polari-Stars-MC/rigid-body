//! Coordinate conversion: the nearest common ancestor (NCA) and level-by-level transforms.
//!
//! This is the part that explains **why the whole module exists**: cross-scale conversion must go through the NCA, never around the root.
//! Subtracting two coordinates of order `1e26` cancels every significant bit (the ulp of `1e26` is `2.2e10 m`),
//! whereas subtracting two `1e16` coordinates leaves only ~2 m of error. Choosing the common ancestor means doing the subtraction at **the
//! scale the two coordinates actually share**.
//!
//! # Forward and backward are two different paths
//!
//! - child -> ancestor (`position_in_ancestor`): "rotate, then translate" level by level;
//! - ancestor -> child (`position_from_ancestor`): "translate, then rotate back" level by level.
//!
//! With identity rotations and power-of-two offsets the two are inverses of each other and **bit-exact** (addition is invertible), and the gate test uses
//! exactly that property to prove the chained transform itself introduces no error.

use super::FrameGraph;
use crate::frames::{FrameError, FrameId};
use crate::offset::{Offset, Position};
use rapier3d::prelude::Rotation;

impl FrameGraph {
    /// Rotation of this frame's orientation relative to the root (multiplied level by level).
    pub fn rotation_in_root(&self, id: FrameId) -> Result<Rotation, FrameError> {
        // Collect the frame-to-root path first, then multiply from root to leaf, keeping the same order as `position_in_root`.
        let mut path = Vec::with_capacity(crate::frames::MAX_FRAME_DEPTH as usize + 1);
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            path.push(f.rotation());
            match f.parent {
                None => break,
                Some(parent) => cur = parent,
            }
        }
        let mut rot = Rotation::IDENTITY;
        for r in path.into_iter().rev() {
            rot *= r;
        }
        Ok(rot)
    }

    /// Convert coordinates in a child frame into the root frame.
    ///
    /// **For display and cache only**: this path accumulates along the chain, so the error grows with depth
    /// (up to `1e11 m` after 6 levels at `1e26`). Force evaluation must use the NCA
    /// measure of [`Self::separation`].
    pub fn position_in_root(&self, id: FrameId, local: Position) -> Result<Position, FrameError> {
        if !local.is_finite() {
            return Err(FrameError::NonFiniteOrigin);
        }
        let mut pos = local;
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            let rotated = Position::from_vector(f.rotation() * pos.to_vector());
            match f.parent {
                None => return Ok(rotated),
                Some(parent) => {
                    pos = rotated + f.origin;
                    cur = parent;
                }
            }
        }
    }

    /// Position of this frame's origin in **root-frame** coordinates (i.e. `position_in_root(id, ORIGIN)`).
    ///
    /// On a rotation-free chain it is simply the sum of the `origin`s at each level. Integration of in-frame bodies uses it to move celestial / n-body
    /// sources from root coordinates into this frame: `p_frame = p_root - origin_in_root` (no rotation is needed on a rotation-free chain).
    ///
    /// See [`crate::frame_scope`]: only rotation-free frames can carry dynamics, so for a carrier this is
    /// always a pure translation and the error is a single subtraction.
    pub fn origin_in_root(&self, id: FrameId) -> Result<Position, FrameError> {
        self.position_in_root(id, Position::ORIGIN)
    }

    /// The nearest common ancestor of two frames (including the case where one is an ancestor of the other).
    ///
    /// Cross-scale conversion must go through here rather than around the root: subtracting two coordinates of order `1e26` cancels
    /// every significant bit (the ulp of `1e26` is `2.2e10 m`), whereas subtracting two `1e16` coordinates
    /// leaves only ~2 m of error. This is also the basis of the implementation of [`FrameGraph::separation`].
    pub fn nearest_common_ancestor(&self, a: FrameId, b: FrameId) -> Option<FrameId> {
        let mut cur = a;
        loop {
            let f = self.frame(cur)?;
            if self.is_ancestor(f.id, b) {
                return Some(f.id);
            }
            cur = f.parent?;
        }
    }

    /// Lift coordinates from `frame` up the parent chain to the ancestor frame `ancestor` (`ancestor` must be an ancestor).
    fn position_in_ancestor(
        &self,
        frame: FrameId,
        local: Position,
        ancestor: FrameId,
    ) -> Result<Position, FrameError> {
        let mut pos = local;
        let mut cur = frame;
        loop {
            if cur == ancestor {
                return Ok(pos);
            }
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            let parent = f.parent.ok_or(FrameError::DifferentRoot)?;
            // p_parent = origin + rotation * p_frame
            pos = Position::from_vector(f.rotation() * pos.to_vector()) + f.origin;
            cur = parent;
        }
    }

    /// Drop coordinates from the ancestor frame `ancestor` down to `frame` (`ancestor` must be an ancestor).
    fn position_from_ancestor(
        &self,
        frame: FrameId,
        point: Position,
        ancestor: FrameId,
    ) -> Result<Position, FrameError> {
        if frame == ancestor {
            return Ok(point);
        }
        // Collect the ancestor -> frame path (leaf last): stop once at `ancestor`,
        // never all the way to the root - that would drag in sibling branches outside the ancestor as well.
        // Store **references** rather than copies: `Frame` contains a `BigInt` and is not `Copy`.
        let mut path = Vec::with_capacity(crate::frames::MAX_FRAME_DEPTH as usize + 1);
        let mut cur = frame;
        while cur != ancestor {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            path.push(f);
            cur = f.parent().ok_or(FrameError::DifferentRoot)?;
        }
        let mut pos = point;
        for f in path.into_iter().rev() {
            // p_frame = rot⁻¹ · (p_parent - origin)
            let local = pos - f.origin();
            pos = Position::from_vector(f.rotation().inverse() * local.to_vector());
        }
        Ok(pos)
    }

    /// Convert coordinates from the `source` frame into the `target` frame (both must share a root).
    /// Goes through the **nearest common ancestor** rather than around the root: shortest path, least rounding.
    pub fn position_in(
        &self,
        target: FrameId,
        local: Position,
        source: FrameId,
    ) -> Result<Position, FrameError> {
        if source == target {
            return Ok(local);
        }
        let nca = self
            .nearest_common_ancestor(source, target)
            .ok_or(FrameError::DifferentRoot)?;
        let in_nca = self.position_in_ancestor(source, local, nca)?;
        self.position_from_ancestor(target, in_nca, nca)
    }

    /// Convert root-frame coordinates into the `target` frame (root -> leaf, "translate, then rotate back" level by level).
    pub fn position_from_root(
        &self,
        target: FrameId,
        root: Position,
    ) -> Result<Position, FrameError> {
        let root_id = self.root_of(target)?;
        self.position_from_ancestor(target, root, root_id)
    }

    /// Displacement between two (frame, coordinate) pairs, **in the coordinates of their nearest common ancestor**; points from `b` to `a`.
    ///
    /// This is the only legal input for cross-scale gravity (force laws only take an [`Offset`], see ):
    /// the difference is defined when both frames share a root; with different roots it returns [`FrameError::DifferentRoot`]
    /// instead of quietly handing out an "absolute universe coordinate".
    ///
    /// The common ancestor is chosen over the root to avoid cancellation of large coordinates: the displacement between a local planet and the local galactic core is
    /// computed in the galaxy frame with an error of the ulp of `1e16` (~2 m), and in the root frame with that of `1e26`
    /// (~`2.2e10 m`).
    ///
    pub fn separation(
        &self,
        a_frame: FrameId,
        a_local: Position,
        b_frame: FrameId,
        b_local: Position,
    ) -> Result<Offset, FrameError> {
        if a_frame == b_frame {
            return Ok(Offset::between(a_local, b_local));
        }
        let nca = self
            .nearest_common_ancestor(a_frame, b_frame)
            .ok_or(FrameError::DifferentRoot)?;
        let a = self.position_in_ancestor(a_frame, a_local, nca)?;
        let b = self.position_in_ancestor(b_frame, b_local, nca)?;
        Ok(Offset::between(a, b))
    }
}
