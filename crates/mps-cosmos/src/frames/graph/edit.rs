//! State changes: origin, orientation, angular velocity, sector metadata, whole-world translation, barycentre anchoring.
//!
//! What these entry points have in common is that they **do not change the topology** - parent/child relations and levels are fixed when the graph is built, only
//! numeric state changes here. Replay and `recenter` depend entirely on this group.

use super::FrameGraph;
use crate::frames::FrameId;
use crate::offset::Offset;
use crate::sector::SectorIndex;
use rapier3d::prelude::{Rotation, Vector};

impl FrameGraph {
    /// Set the angular velocity of a frame (`0` = stop rotating).
    ///
    /// A non-finite angular velocity returns `false` and leaves the old value **untouched**: a `NaN` angular velocity would turn the orientation of the whole chain
    /// into `NaN` on the next step, and a frame with a `NaN` orientation merely looks like "it did not rotate" while debugging.
    pub fn set_angular_velocity(&mut self, id: FrameId, angular_velocity: Vector) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        if !angular_velocity.x.is_finite()
            || !angular_velocity.y.is_finite()
            || !angular_velocity.z.is_finite()
        {
            return false;
        }
        slot.angular_velocity = angular_velocity;
        true
    }

    /// Set the translational velocity of a frame's origin relative to its parent (`0` = origin at rest).
    ///
    /// The value is **declared**, not derived: this does not look at `origin`, at an orbit, or at any
    /// ancestor. A non-finite velocity returns `false` and leaves the old value **untouched**, for the
    /// same reason as [`Self::set_angular_velocity`]: one `NaN` would spread through every velocity
    /// rebase that reads this frame.
    pub fn set_origin_velocity(&mut self, id: FrameId, origin_velocity: Vector) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        if !origin_velocity.x.is_finite()
            || !origin_velocity.y.is_finite()
            || !origin_velocity.z.is_finite()
        {
            return false;
        }
        slot.origin_velocity = origin_velocity;
        true
    }

    /// Set the sector-block metadata of a frame (used by replay).
    ///
    /// Replay has to be able to restore it: the block index is **authoritative metadata** (`Frame::sector()`), not a
    /// derived quantity reconstructed from the origin. `origin = index × 2^k` is invertible, but whether a frame *is* a block
    /// cannot be decided from the inverse - so a recording stores it, and this writes it back.
    ///
    /// Returns `false`: the frame does not exist, `edge_exp > crate::sector::MAX_EDGE_EXP`, or the index exceeds the exactness radius
    /// (the same criterion as `SectorIndexOutOfRange`; it is not relaxed here).
    ///
    pub fn set_sector(&mut self, id: FrameId, index: SectorIndex, edge_exp: u32) -> bool {
        if edge_exp > crate::sector::MAX_EDGE_EXP || !index.is_representable() {
            return false;
        }
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.sector = Some((index, edge_exp));
        true
    }

    /// Set the domain lattice metadata of a frame (used by replay).
    ///
    /// Returns `false`: the frame does not exist, `edge_exp > crate::sector::MAX_EDGE_EXP`, or the index exceeds the 256-bit encoding range.
    ///
    /// Clear the **domain** metadata of a frame (the frame stays, it is just no longer a domain).
    ///
    /// Replay needs it: in a v5 recording "this frame is not a domain" is a **definite fact**, not "no information".
    /// If it were only ever written and never cleared, an existing domain membership in the target world would survive - and the replay result would depend on whether the target is an empty world
    /// or one that has already run, giving one recording two different meanings.
    pub fn clear_domain(&mut self, id: FrameId) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.domain = None;
        true
    }

    /// Clear the **sector** metadata of a frame. Same reasoning as [Self::clear_domain].
    pub fn clear_sector(&mut self, id: FrameId) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.sector = None;
        true
    }

    pub fn set_domain(
        &mut self,
        id: FrameId,
        index: crate::domain::DomainIndex,
        edge_exp: u32,
    ) -> bool {
        // `DomainEntry::new` does the width check and the encoding together, so no separate check is needed here.
        let Some(entry) = crate::domain::DomainEntry::new(index, edge_exp) else {
            return false;
        };
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.domain = Some(entry);
        true
    }

    /// Set the **human-readable name** of a frame (`None` = clear it).
    ///
    /// The name only serves diagnostics, recording and archives and enters no computation. Returns `false` = no such frame.
    ///
    /// An empty string is treated as `None`: an archive has exactly one representation of "no name", otherwise "empty name" and
    /// "no name" would impersonate each other after a round trip.
    pub fn set_name(&mut self, id: FrameId, name: Option<&str>) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.name = name.filter(|s| !s.is_empty()).map(str::to_owned);
        true
    }

    /// Set the orientation of a frame relative to its parent.
    ///
    /// The identity orientation is stored as `None` (not `Some(IDENTITY)`): only then can `is_rotating()` keep
    /// meaning "does this frame have a non-trivial orientation", and composing rotations also saves a pointless quaternion multiply.
    pub fn set_rotation(&mut self, id: FrameId, rotation: Rotation) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.rotation = if rotation == Rotation::IDENTITY {
            None
        } else {
            Some(rotation)
        };
        true
    }

    /// Set the origin of a frame relative to its parent.
    ///
    /// Replay needs it: restoring must mean "set the state to the recorded value", not merely
    /// creating frames that are missing - an existing frame would stay at its old pose and the continuation would start from the wrong angle.
    ///
    pub fn set_origin(&mut self, id: FrameId, origin: Offset) -> bool {
        if !origin.is_finite() {
            return false;
        }
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.origin = origin;
        true
    }

    /// Advance the **orientation of every frame** by `dt` at its own angular velocity (once per `step`).
    ///
    /// Only frames with a non-zero `angular_velocity` move, and **each frame is independent**: an orientation is relative to the parent,
    /// so the parent rotating does not automatically carry the child's `rotation` along (if a child should rotate with its parent, give the child the same
    /// angular velocity - that makes both "a planet-fixed frame rotating with its planet" and "a satellite inertial frame that does not" expressible
    /// configurations).
    ///
    /// Determinism: `Rotation::from_scaled_axis(ω·dt) * r` is a pure function, so the same `dt` sequence
    /// yields a bit-identical orientation sequence - reproducing `dt` is all a replay needs to line up.
    ///
    pub fn advance_rotations(&mut self, dt: f64) {
        if !dt.is_finite() || dt == 0.0 {
            return;
        }
        for slot in self.frames.iter_mut().flatten() {
            if slot.angular_velocity == Vector::ZERO {
                continue;
            }
            let delta = Rotation::from_scaled_axis(slot.angular_velocity * dt);
            slot.rotation = Some(delta * slot.rotation());
        }
    }

    /// Translate the world origin by `offset`: only the origin of the **root frame** moves.
    ///
    /// `CosmosWorld::recenter` uses it to keep "floating-origin translation" consistent with frame scopes: in-frame
    /// coordinates are authoritative and do not move with the world translation, so the translation has to land on the **coordinate system**.
    /// Keeping in-frame coordinates unchanged is the whole point - one subtraction moves the coordinate system, not the dynamic state.
    ///
    /// # Why only the root frame moves (this used to be a real bug)
    ///
    /// `origin` is a displacement **relative to the parent**, so `position_in_root` adds up the whole chain.
    /// If `offset` were added to **every level**, the displacement of a frame at depth `d` in root coordinates would become
    /// `d × offset` - measured: a frame at depth 4, after `recenter(1e9)`, had its `origin_in_root` change by
    /// `-4e9` when `-1e9` was expected.
    ///
    /// Adding it to the root frame alone makes the **sum** along the chain change by exactly `offset`, which lines up with "the rigid-body translation also got
    /// offset added".
    pub fn translate_all(&mut self, offset: Offset) {
        // Collect the set of roots first (read then write, to avoid mutating while iterating).
        let roots: Vec<FrameId> = self
            .frames
            .iter()
            .flatten()
            .filter(|f| f.parent.is_none())
            .map(|f| f.id)
            .collect();
        for slot in self.frames.iter_mut().flatten() {
            // Only move the **direct children of the root**: `origin` is a displacement relative to the parent, and
            // `position_in_root` sums along the chain and **excludes the root frame**. Adding at every level gives
            // `d × offset`; adding at the root does nothing at all (the root's origin is never applied).
            // Only "exactly once per chain, on the shallowest frame that can move" is correct.
            if let Some(parent) = slot.parent
                && roots.contains(&parent)
            {
                slot.origin += offset;
            }
        }
    }

    /// Set the origin of frame `id` to the **mass-weighted barycentre** of several mass points (multi-star anchoring).
    ///
    /// `members` is `(coordinates expressed in `id`'s parent frame, mass)`. The new origin is
    ///
    /// ```text
    /// origin = Σ mᵢ·rᵢ / Σ mᵢ
    /// ```
    ///
    /// so "which one orbits which" never has to be answered: both stars are anchored to the same point. Parent coordinates are used instead of root
    /// coordinates because the barycentre has to stay at **this level's scale** - computing it at `1e26` would wipe out the `1e16`
    /// separation entirely (the same arithmetic).
    ///
    /// Returns `false` (and leaves the origin alone): the frame does not exist, `members` is empty, any coordinate or mass is not finite,
    /// or the total mass is not positive.
    ///
    pub fn set_barycenter(&mut self, id: FrameId, members: &[(Vector, f64)]) -> bool {
        if members.is_empty() {
            return false;
        }
        let mut total_mass = 0.0f64;
        let mut weighted = Vector::ZERO;
        for (pos, mass) in members {
            let (px, py, pz) = (pos.x, pos.y, pos.z);
            if !px.is_finite() || !py.is_finite() || !pz.is_finite() {
                return false;
            }
            if !mass.is_finite() || *mass <= 0.0 {
                return false;
            }
            total_mass += *mass;
            // Multiplications and additions in a fixed order -> the same inputs always give the same position (determinism).
            weighted += *pos * *mass;
        }
        if !total_mass.is_finite() || total_mass <= 0.0 {
            return false;
        }
        self.set_origin(id, Offset::from_vector(weighted / total_mass))
    }
}
