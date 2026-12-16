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
use crate::frames::{Anchored, FrameError, FrameId};
use crate::offset::{Offset, Position};
use num_bigint::BigInt;
use num_traits::{FromPrimitive, ToPrimitive};
use rapier3d::prelude::{Rotation, Vector};

fn checked_position(position: Position) -> Result<Position, FrameError> {
    if position.is_finite() {
        Ok(position)
    } else {
        Err(FrameError::NonFiniteOrigin)
    }
}

/// Keep the rounding residual of each translation until the large terms on
/// opposite frame paths have cancelled (componentwise TwoSum).
#[derive(Clone, Copy)]
struct TranslationSum {
    sum: Vector,
    correction: Vector,
}

impl TranslationSum {
    fn new(sum: Vector) -> Self {
        Self {
            sum,
            correction: Vector::ZERO,
        }
    }

    fn add(&mut self, term: Vector) {
        let next = self.sum + term;
        let rounded_term = next - self.sum;
        self.correction += (self.sum - (next - rounded_term)) + (term - rounded_term);
        self.sum = next;
    }
}

impl FrameGraph {
    /// Rotation of this frame's orientation relative to the root (multiplied level by level).
    ///
    /// The path walk is capped at [`MAX_FRAME_DEPTH`](crate::frames::MAX_FRAME_DEPTH) hops (same
    /// reason as [`FrameGraph::depth`](crate::frames::FrameGraph::depth): a chain longer than the
    /// constructors allow can only come from a trust boundary that does not share their invariants,
    /// and an error beats a hang).
    pub fn rotation_in_root(&self, id: FrameId) -> Result<Rotation, FrameError> {
        // Collect the frame-to-root path first, then multiply from root to leaf, keeping the same order as `position_in_root`.
        let mut path = Vec::with_capacity(crate::frames::MAX_FRAME_DEPTH as usize + 1);
        let mut cur = id;
        let mut hops = 0u32;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            path.push(f.rotation());
            match f.parent {
                None => break,
                Some(parent) => {
                    hops += 1;
                    if hops > crate::frames::MAX_FRAME_DEPTH {
                        return Err(FrameError::DepthExceeded);
                    }
                    cur = parent;
                }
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
    ///
    /// The walk is capped at [`MAX_FRAME_DEPTH`](crate::frames::MAX_FRAME_DEPTH) hops (same reason as
    /// [`FrameGraph::depth`](crate::frames::FrameGraph::depth): a longer chain can only come from a
    /// trust boundary that does not share the constructors' invariants, and an error beats a hang).
    pub fn position_in_root(&self, id: FrameId, local: Position) -> Result<Position, FrameError> {
        if !local.is_finite() {
            return Err(FrameError::NonFiniteOrigin);
        }
        let mut pos = local;
        let mut cur = id;
        let mut hops = 0u32;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            let rotated = Position::from_vector(f.rotation() * pos.to_vector());
            match f.parent {
                None => return checked_position(rotated),
                Some(parent) => {
                    hops += 1;
                    if hops > crate::frames::MAX_FRAME_DEPTH {
                        return Err(FrameError::DepthExceeded);
                    }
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
    ///
    /// # Why it walks up instead of testing ancestors
    ///
    /// The obvious form is "walk the ancestors of `a` and return the first that is an ancestor of
    /// `b`", which is `O(d^2)`: the outer walk takes `d` steps and every `is_ancestor` test is another
    /// `d`. This version equalises the two depths and then lifts both together, so it is `O(d)` with
    /// the same answer and no cached state to invalidate. `d` is at most
    /// [`crate::frames::MAX_FRAME_DEPTH`], but this sits under every cross-frame query - including the
    /// per-pair calls of a near field.
    pub fn nearest_common_ancestor(&self, a: FrameId, b: FrameId) -> Option<FrameId> {
        let mut da = self.depth(a).ok()?;
        let mut db = self.depth(b).ok()?;
        let mut x = a;
        let mut y = b;
        // Equalise depths first: only frames at the same depth can coincide.
        while da > db {
            x = self.frame(x)?.parent()?;
            da -= 1;
        }
        while db > da {
            y = self.frame(y)?.parent()?;
            db -= 1;
        }
        // Lift both until they meet. Different roots make one of them run out first, and
        // the `?` turns that into `None`, which the callers report as `DifferentRoot`.
        while x != y {
            x = self.frame(x)?.parent()?;
            y = self.frame(y)?.parent()?;
        }
        Some(x)
    }

    /// Lift coordinates from `frame` up the parent chain to the ancestor frame `ancestor` (`ancestor` must be an ancestor).
    ///
    /// The walk is capped at [`MAX_FRAME_DEPTH`](crate::frames::MAX_FRAME_DEPTH) hops (same
    /// reason as [`FrameGraph::depth`](crate::frames::FrameGraph::depth): a longer chain can only
    /// come from a trust boundary that does not share the constructors' invariants, and an error
    /// beats a hang).
    fn position_in_ancestor(
        &self,
        frame: FrameId,
        local: Position,
        ancestor: FrameId,
    ) -> Result<Position, FrameError> {
        let mut pos = local;
        let mut cur = frame;
        let mut hops = 0u32;
        loop {
            if cur == ancestor {
                return Ok(pos);
            }
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            let parent = f.parent.ok_or(FrameError::DifferentRoot)?;
            hops += 1;
            if hops > crate::frames::MAX_FRAME_DEPTH {
                return Err(FrameError::DepthExceeded);
            }
            // p_parent = origin + rotation * p_frame
            pos = Position::from_vector(f.rotation() * pos.to_vector()) + f.origin;
            cur = parent;
        }
    }

    /// Drop coordinates from the ancestor frame `ancestor` down to `frame` (`ancestor` must be an ancestor).
    ///
    /// Same hop cap as [`Self::position_in_ancestor`].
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
        let mut hops = 0u32;
        while cur != ancestor {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            path.push(f);
            cur = f.parent().ok_or(FrameError::DifferentRoot)?;
            // Count the hop only after a parent was found, so a walk that leaves the
            // tree still reports `DifferentRoot` exactly as before; only a chain with
            // no end (which the constructors cannot build) trips the cap.
            hops += 1;
            if hops > crate::frames::MAX_FRAME_DEPTH {
                return Err(FrameError::DepthExceeded);
            }
        }
        let mut pos = point;
        for f in path.into_iter().rev() {
            // p_frame = rot⁻¹ · (p_parent - origin)
            let local = pos - f.origin();
            pos = Position::from_vector(f.rotation().inverse() * local.to_vector());
        }
        Ok(pos)
    }

    /// Keep the local residual until both paths' origins have cancelled. A rotation
    /// on either path requires the ordered ancestor transforms instead.
    fn translated_position(
        &self,
        source: FrameId,
        local: Position,
        target: FrameId,
        nca: FrameId,
    ) -> Result<Option<Position>, FrameError> {
        let mut delta = TranslationSum::new(local.to_vector());
        for (mut cur, ascending) in [(source, true), (target, false)] {
            let mut hops = 0u32;
            while cur != nca {
                let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
                if f.rotation() != Rotation::IDENTITY {
                    return Ok(None);
                }
                cur = f.parent().ok_or(FrameError::DifferentRoot)?;
                hops += 1;
                if hops > crate::frames::MAX_FRAME_DEPTH {
                    return Err(FrameError::DepthExceeded);
                }
                let origin = f.origin().to_vector();
                delta.add(if ascending { origin } else { -origin });
            }
        }
        let position = Position::from_vector(delta.sum + delta.correction);
        if !position.is_finite() {
            return Err(FrameError::NonFiniteOrigin);
        }
        Ok(Some(position))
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
        // On parallel sector axes the displacement from the target origin is
        // already expressed in target coordinates. Avoid rounding in the galaxy.
        if let Some(delta) =
            self.sector_lattice_separation(source, local, target, Position::ORIGIN, nca)?
        {
            return Ok(Position::from_vector(delta.to_vector()));
        }
        if let Some(delta) =
            self.domain_lattice_separation(source, local, target, Position::ORIGIN, nca)?
        {
            return Ok(Position::from_vector(delta.to_vector()));
        }
        if let Some(position) = self.translated_position(source, local, target, nca)? {
            return Ok(position);
        }
        let in_nca = self.position_in_ancestor(source, local, nca)?;
        checked_position(self.position_from_ancestor(target, in_nca, nca)?)
    }

    /// Convert root-frame coordinates into the `target` frame (root -> leaf, "translate, then rotate back" level by level).
    pub fn position_from_root(
        &self,
        target: FrameId,
        root: Position,
    ) -> Result<Position, FrameError> {
        let root_id = self.root_of(target)?;
        // The ancestor walk excludes its endpoint. Undo the root orientation
        // applied by position_in_root before descending to the target.
        let root_frame = self.frame(root_id).ok_or(FrameError::UnknownFrame)?;
        let root = match root_frame.rotation {
            Some(rotation) => Position::from_vector(rotation.inverse() * root.to_vector()),
            None => root,
        };
        checked_position(self.position_from_ancestor(target, root, root_id)?)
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
            let offset = Offset::between(a_local, b_local);
            if !offset.is_finite() {
                return Err(FrameError::NonFiniteOrigin);
            }
            return Ok(offset);
        }
        let nca = self
            .nearest_common_ancestor(a_frame, b_frame)
            .ok_or(FrameError::DifferentRoot)?;

        // Exact path: when both points descend from the *same* sector frame's parent (the
        // same galaxy), the displacement is the integer lattice difference plus the small
        // residuals. The common galaxy origin cancels in the integers instead of being
        // added and subtracted in f64, which is what used to destroy everything below
        // `ulp(galaxy)` (~2.2e5 m at 1e21 m).
        if let Some(offset) =
            self.sector_lattice_separation(a_frame, a_local, b_frame, b_local, nca)?
        {
            return Ok(offset);
        }
        if let Some(offset) =
            self.domain_lattice_separation(a_frame, a_local, b_frame, b_local, nca)?
        {
            return Ok(offset);
        }

        let a = self.position_in_ancestor(a_frame, a_local, nca)?;
        let b = self.position_in_ancestor(b_frame, b_local, nca)?;
        self.check_resolvable(nca, a, b)?;
        Ok(Offset::between(a, b))
    }

    /// Separation through the sector lattice, computed in integers.
    ///
    /// Returns `None` whenever the fast path does not apply, which is a **normal outcome**,
    /// not an error: different galaxies under the same NCA, a rotating frame on either path
    /// (a rotation mixes axes, so the integer shortcut is no longer a translation), different
    /// lattice edge lengths, or a lattice delta too large to convert exactly.
    ///
    /// The lattice delta is exact while `|Δindex| < 2^52`. The remaining
    /// translations use compensated summation to preserve small boundary gaps.
    fn sector_lattice_separation(
        &self,
        a_frame: FrameId,
        a_local: Position,
        b_frame: FrameId,
        b_local: Position,
        nca: FrameId,
    ) -> Result<Option<Offset>, FrameError> {
        let Some(a) = self.sector_chain(a_frame, nca)? else {
            return Ok(None);
        };
        let Some(b) = self.sector_chain(b_frame, nca)? else {
            return Ok(None);
        };
        let (a_index, a_exp, a_parent, a_residual) = a;
        let (b_index, b_exp, b_parent, b_residual) = b;

        // Only the same lattice, under the same parent, keeps the shortcut a translation.
        if a_exp != b_exp || a_parent != b_parent {
            return Ok(None);
        }

        // `Δindex` must be convertible exactly: f64 carries 53 bits, and the product with
        // `2^k` stays exact as long as the integer itself does.
        const EXACT_INDEX_LIMIT: u128 = 1 << 52;
        let dx = a_index
            .x
            .checked_sub(b_index.x)
            .ok_or(FrameError::SectorIndexOutOfRange)?;
        let dy = a_index
            .y
            .checked_sub(b_index.y)
            .ok_or(FrameError::SectorIndexOutOfRange)?;
        let dz = a_index
            .z
            .checked_sub(b_index.z)
            .ok_or(FrameError::SectorIndexOutOfRange)?;
        for d in [dx, dy, dz] {
            if d.unsigned_abs() >= EXACT_INDEX_LIMIT {
                return Ok(None);
            }
        }

        let edge = (2.0f64).powi(a_exp as i32);
        if !edge.is_finite() || edge == 0.0 {
            return Ok(None);
        }
        let lattice =
            rapier3d::prelude::Vector::new(dx as f64 * edge, dy as f64 * edge, dz as f64 * edge);
        let mut delta = TranslationSum::new(lattice);
        delta.add(a_residual.sum);
        delta.add(-b_residual.sum);
        delta.add(a_local.to_vector());
        delta.add(-b_local.to_vector());
        delta.add(a_residual.correction);
        delta.add(-b_residual.correction);
        let offset = Offset::from_vector(delta.sum + delta.correction);
        if !offset.is_finite() {
            // A finite lattice can still overflow an intermediate addition
            // before a local or descendant residual cancels it. The ordered
            // path may remain finite, so a non-finite shortcut is not yet an
            // error in the requested transform.
            return Ok(None);
        }
        Ok(Some(offset))
    }

    /// Walk `frame` up to `nca`, returning the sector frame it passes through and the
    /// residual displacement accumulated below it.
    ///
    /// `None` means "the fast path does not apply": no sector on the way, or a rotating
    /// frame (its rotation would have to be applied before the integer shortcut).
    ///
    /// Same hop cap as [`Self::position_in_ancestor`]: `nca` is a nearest common
    /// ancestor, so a walk that passes `MAX_FRAME_DEPTH` hops means the chain is not
    /// the shape the constructors can build.
    #[allow(clippy::type_complexity)]
    fn sector_chain(
        &self,
        frame: FrameId,
        nca: FrameId,
    ) -> Result<Option<(crate::sector::SectorIndex, u32, FrameId, TranslationSum)>, FrameError>
    {
        let mut cur = frame;
        let mut residual = TranslationSum::new(Vector::ZERO);
        let mut hops = 0u32;
        loop {
            if cur == nca {
                return Ok(None);
            }
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            if f.rotation() != Rotation::IDENTITY {
                return Ok(None);
            }
            if let Some((index, edge_exp)) = f.sector {
                // Replay and set_origin can shift a sector off its lattice.
                // Include the shift without rounding away the descendant offsets.
                let Some(expected) = crate::sector::SectorLattice::new(edge_exp)
                    .and_then(|lattice| lattice.origin_of(index))
                else {
                    return Ok(None);
                };
                if f.origin() != expected {
                    residual.add(f.origin().to_vector());
                    residual.add(-expected.to_vector());
                }
                let parent = f.parent().ok_or(FrameError::DifferentRoot)?;
                return Ok(Some((index, edge_exp, parent, residual)));
            }
            // Below the sector: this frame's own origin is part of the residual.
            residual.add(f.origin().to_vector());
            cur = f.parent().ok_or(FrameError::DifferentRoot)?;
            // Count the hop only after a parent was found: leaving the tree still
            // reports `DifferentRoot`, and only an endless chain (which the
            // constructors cannot build) trips the cap.
            hops += 1;
            if hops > crate::frames::MAX_FRAME_DEPTH {
                return Err(FrameError::DepthExceeded);
            }
        }
    }

    /// Separation through a domain lattice, computed with arbitrary-precision
    /// integers before the exactly representable delta is converted to `f64`.
    ///
    /// This is the domain counterpart of [`Self::sector_lattice_separation`]. It
    /// applies only when both paths reach domains with the same parent and edge
    /// length and no rotation mixes the axes. A non-exact index delta, a
    /// different lattice or a rotated path returns `None` so the ordinary NCA
    /// path and its precision gate remain authoritative.
    #[allow(clippy::type_complexity)]
    fn domain_lattice_separation(
        &self,
        a_frame: FrameId,
        a_local: Position,
        b_frame: FrameId,
        b_local: Position,
        nca: FrameId,
    ) -> Result<Option<Offset>, FrameError> {
        let Some((a_index, a_exp, a_parent, a_residual)) = self.domain_chain(a_frame, nca)? else {
            return Ok(None);
        };
        let Some((b_index, b_exp, b_parent, b_residual)) = self.domain_chain(b_frame, nca)? else {
            return Ok(None);
        };
        if a_exp != b_exp || a_parent != b_parent {
            return Ok(None);
        }

        // Scale in the integers before converting. Checking only the index
        // delta would still admit an overflowing or rounded `delta * edge`.
        // A round trip through f64 accepts exact powers of two above 2^53 but
        // rejects rounded neighbours, infinities and every other inexact
        // product.
        let exact_component = |delta: BigInt| {
            let scaled = delta << a_exp;
            let value = scaled.to_f64()?;
            (BigInt::from_f64(value).as_ref() == Some(&scaled)).then_some(value)
        };
        let Some(dx) = exact_component(a_index.x - b_index.x) else {
            return Ok(None);
        };
        let Some(dy) = exact_component(a_index.y - b_index.y) else {
            return Ok(None);
        };
        let Some(dz) = exact_component(a_index.z - b_index.z) else {
            return Ok(None);
        };
        let lattice = Vector::new(dx, dy, dz);

        // Keep descendant origins and both local residuals until the large
        // lattice terms have cancelled. This is what preserves a small gap on
        // either side of a domain boundary.
        let mut delta = TranslationSum::new(lattice);
        delta.add(a_residual.sum);
        delta.add(-b_residual.sum);
        delta.add(a_local.to_vector());
        delta.add(-b_local.to_vector());
        delta.add(a_residual.correction);
        delta.add(-b_residual.correction);
        let offset = Offset::from_vector(delta.sum + delta.correction);
        if !offset.is_finite() {
            // A finite lattice can still overflow an intermediate addition
            // before a local or descendant residual cancels it. The ordered
            // path may remain finite, so a non-finite shortcut is not yet an
            // error in the requested transform.
            return Ok(None);
        }
        Ok(Some(offset))
    }

    /// Walk `frame` up to `nca`, returning the first domain on the path and the
    /// compensated residual accumulated below it.
    ///
    /// `None` means no domain was found or a rotation requires the ordered
    /// transforms. Replay and origin edits are handled like sector shifts: the
    /// difference from the declared lattice origin remains in the residual.
    #[allow(clippy::type_complexity)]
    fn domain_chain(
        &self,
        frame: FrameId,
        nca: FrameId,
    ) -> Result<Option<(crate::domain::DomainIndex, u32, FrameId, TranslationSum)>, FrameError>
    {
        let mut cur = frame;
        let mut residual = TranslationSum::new(Vector::ZERO);
        let mut hops = 0u32;
        loop {
            if cur == nca {
                return Ok(None);
            }
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            if f.rotation() != Rotation::IDENTITY {
                return Ok(None);
            }
            if let Some((index, edge_exp)) = f.domain() {
                let Some(expected) = crate::domain::DomainLattice::new(edge_exp)
                    .and_then(|lattice| lattice.origin_of(index))
                else {
                    return Ok(None);
                };
                if f.origin() != expected {
                    residual.add(f.origin().to_vector());
                    residual.add(-expected.to_vector());
                }
                let parent = f.parent().ok_or(FrameError::DifferentRoot)?;
                return Ok(Some((index.clone(), edge_exp, parent, residual)));
            }
            residual.add(f.origin().to_vector());
            cur = f.parent().ok_or(FrameError::DifferentRoot)?;
            hops += 1;
            if hops > crate::frames::MAX_FRAME_DEPTH {
                return Err(FrameError::DepthExceeded);
            }
        }
    }

    /// Reject a result the chain cannot possibly resolve.
    ///
    /// `position_in_ancestor` stops at the NCA, so `a` and `b` are expressed **in the NCA
    /// frame** and their magnitude is bounded by that level's scale. When the two points sit
    /// close together compared with that magnitude, every significant bit of their difference
    /// has already been lost: the answer is the ulp of the scale, not the separation. Returning
    /// an error is the only honest outcome - a plausible-looking `f64` here is exactly the
    /// "silent wrong result" a physics engine must not produce.
    fn check_resolvable(&self, nca: FrameId, a: Position, b: Position) -> Result<(), FrameError> {
        let scale = a.to_vector().length().max(b.to_vector().length());
        let separation = Offset::between(a, b).length();
        if !(scale.is_finite() && separation.is_finite()) {
            return Err(FrameError::NonFiniteOrigin);
        }
        if scale <= 0.0 {
            // Both points sit exactly on the ancestor origin: nothing is lost.
            return Ok(());
        }
        let ulp = scale * f64::EPSILON;
        // 0.1% of the answer is the budget. A far-apart pair passes trivially
        // (ulp/|d| ~ 1e-16); a nearby pair under a huge ancestor does not — and a
        // *coincident-looking* pair is the worst case of all, because the answer would
        // read 0 while the two points are metres apart.
        if separation <= 0.0 || ulp > separation * 1e-3 {
            let _ = nca;
            return Err(FrameError::PrecisionExhausted {
                ulp_m: ulp.min(u64::MAX as f64) as u64,
                requested_m: separation.min(u64::MAX as f64) as u64,
            });
        }
        Ok(())
    }

    /// Displacement between two **frame-tagged** coordinates.
    ///
    /// The `Anchored` twin of [`Self::separation`]: identical arithmetic, but the frame rides
    /// along with the coordinate so it cannot be paired with the wrong one. Prefer this on any
    /// new API surface; the tuple form stays for the existing C ABI and its callers.
    pub fn separation_of(&self, a: Anchored, b: Anchored) -> Result<Offset, FrameError> {
        self.separation(a.frame(), a.local(), b.frame(), b.local())
    }

    /// Re-express `at` in `target` and keep the tag in step with the value.
    ///
    /// Returns an `Anchored` whose frame is always `target`, so a caller can chain
    /// conversions without re-threading the frame id by hand.
    pub fn to_frame(&self, at: Anchored, target: FrameId) -> Result<Anchored, FrameError> {
        self.position_in(target, at.local(), at.frame())
            .map(|local| Anchored::new(target, local))
    }

    /// Lift `at` to `ancestor` (which must be an ancestor of its frame).
    ///
    /// The result is expressed **in the ancestor**, so its magnitude is bounded by that
    /// level's scale - which is why [`Self::separation`] prefers the deepest common frame
    /// rather than the root.
    pub fn lift_to(&self, at: Anchored, ancestor: FrameId) -> Result<Anchored, FrameError> {
        self.position_in_ancestor(at.frame(), at.local(), ancestor)
            .map(|local| Anchored::new(ancestor, local))
    }
}
