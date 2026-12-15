//! Single-frame record: one origin plus one optional orientation, both relative to the parent frame.

use super::{FrameId, FrameLevel};
use crate::domain::DomainEntry;
use crate::offset::Offset;
use crate::sector::SectorIndex;
use rapier3d::prelude::{Rotation, Vector};

/// A frame: one origin plus one optional orientation, both relative to the parent frame.
///
/// It only describes **how coordinates convert**, never physics. "World coordinates" are just a special case of root-frame coordinates.
///
/// The origin also carries a **declared** translational velocity relative to the parent frame
/// ([`Frame::origin_velocity`]). It defaults to zero and is never inferred from an orbit: the
/// caller writes it, and a velocity rebase reads only the frame it is converting from and the
/// frame it is converting into.
///
/// # Rotating frames
///
/// When `rotation` is not `None` the frame carries an orientation relative to the parent and **turns with time**: the angular velocity vector
/// `angular_velocity` is measured in the parent frame and points along the rotation axis. The dynamics of a body in such a frame therefore gains two extra inertial forces
/// (see [`crate::frame_scope::FrameLocalState`] and
/// [`crate::frame_scope::FrameScope::inertial_acceleration`]).
///
/// The orientation itself stores the **current** value in `rotation` and advances by `angular_velocity · dt` on each `step`
/// ([`super::FrameGraph::advance_rotations`]). That way the frame orientation and the rigid-body pose share one
/// timeline, so a replay only has to reproduce the same `dt` sequence to line up bit for bit.
///
/// # Field visibility
///
/// The fields are `pub(crate)` rather than module-private: after this file was split out, the graph-building and state-editing code of [`super::FrameGraph`]
/// lives in sibling modules (`graph/create.rs`, `graph/edit.rs`) and has to read and write these two fields
/// directly. It is still fully encapsulated towards other crates - **only this crate can write**, and inside
/// this crate only the frame graph does (there is no other construction site).
///
#[derive(Clone, Debug)]
pub struct Frame {
    pub(crate) id: FrameId,
    /// Owned by an unloaded domain. Only the world lifecycle may release this lock.
    pub(crate) frozen: bool,
    pub(crate) parent: Option<FrameId>,
    pub(crate) origin: Offset,
    /// Translational velocity of this frame's origin relative to its parent (m/s), as declared by
    /// the caller. `Vector::ZERO` unless [`super::FrameGraph::set_origin_velocity`] wrote something else.
    ///
    /// This is **not** an orbital velocity derived from `origin`. Nothing in the graph sums it along
    /// the ancestor chain: a velocity rebase reads this frame's own value and stops there.
    pub(crate) origin_velocity: Vector,
    pub(crate) rotation: Option<Rotation>,
    pub(crate) angular_velocity: Vector,
    pub(crate) level: Option<FrameLevel>,
    /// **Integer lattice index + edge-length exponent** of a sector frame; `None` for non-sector frames.
    ///
    /// Both are stored rather than just the index: `edge_exp` makes the frame **self-describing**, so replay and validation need not
    /// ask anyone how large a lattice this sector uses, and a changed lattice parameter cannot silently shift things.
    ///
    pub(crate) sector: Option<(SectorIndex, u32)>,
    /// **Arbitrary-precision lattice index + edge-length exponent** of a domain frame; `None` for non-domain frames.
    ///
    /// A separate field from `sector` instead of one merged "lattice index": the two differ in **numeric type**
    /// (`BigInt` vs `i128`), in **encoded width** (96 vs 48 bytes) and in **exactness**
    /// (a domain is a coarse anchor, a sector is bit-exact). Forcing them into one `enum` would only add a
    /// dispatch at every use site and would hide the fact that a domain is coarser than a sector.
    ///
    pub(crate) domain: Option<DomainEntry>,
    /// Human-readable name (the galaxy / star-system / sector names this crate writes); `None` = unnamed.
    ///
    /// The name **takes no part in any computation**, it only serves diagnostics, recording and file archives - the host uses it to recognise a list of frame ids as
    /// real celestial bodies. `Option<String>` rather than a required field: a synthetic chain built programmatically (tests,
    /// generators) should not be forced to invent a name, and "no name" and "the name is an empty string" mean the same thing here.
    pub(crate) name: Option<String>,
}

impl Frame {
    /// Handle of this frame.
    #[inline]
    pub fn id(&self) -> FrameId {
        self.id
    }

    /// Parent frame; `None` for a root.
    #[inline]
    pub fn parent(&self) -> Option<FrameId> {
        self.parent
    }

    /// Displacement of this frame's origin in parent-frame coordinates.
    #[inline]
    pub fn origin(&self) -> Offset {
        self.origin
    }

    /// Translational velocity of this frame's origin relative to its parent (m/s).
    ///
    /// Caller-declared, default zero. It is not computed from the origin, and it is not the sum of
    /// the ancestor frames' velocities.
    #[inline]
    pub fn origin_velocity(&self) -> Vector {
        self.origin_velocity
    }

    /// Rotation of this frame's orientation relative to the parent; `None` is equivalent to identity.
    #[inline]
    pub fn rotation(&self) -> Rotation {
        self.rotation.unwrap_or(Rotation::IDENTITY)
    }

    /// Whether it carries an **explicit** orientation (a rotating frame, e.g. a planet-fixed frame).
    ///
    /// Note: carrying an orientation while `angular_velocity` is zero means "turned to some angle and then stopped" - that is a
    /// static rotated frame, dynamically equivalent to no rotation at all (only the axes differ).
    #[inline]
    pub fn is_rotating(&self) -> bool {
        self.rotation.is_some()
    }

    /// Angular velocity of this frame relative to the parent (measured in the parent frame, rad/s).
    ///
    /// The Coriolis / centrifugal terms exist only when this is **non-zero**; `rotation` is merely the current angle.
    #[inline]
    pub fn angular_velocity(&self) -> Vector {
        self.angular_velocity
    }

    /// Whether this is a **rotating** frame (non-zero angular velocity) - that is the case that needs inertial forces.
    #[inline]
    pub fn is_spinning(&self) -> bool {
        self.angular_velocity != Vector::ZERO
    }

    /// Standard level of this frame; `None` = unannotated (an old frame built with `add_child`).
    ///
    /// `Option` rather than a default value: callers of `add_child` (tests, hand-built graphs) never declared
    /// a level, and forcing in a default would erase the question of whether one was ever declared - while the
    /// whole value of level validation is the **declaration**.
    #[inline]
    pub fn level(&self) -> Option<FrameLevel> {
        self.level
    }

    /// **Integer lattice index + edge-length exponent** of a sector frame; `None` for non-sector frames.
    ///
    /// A sector is a uniform i128 lattice: exact index, exact origin, exact neighbour conversion. Finding the index means finding
    /// the single answer to "which sector is this point in" - **no boundary jitter**, which is exactly why integers are used
    /// instead of floating-point offsets.
    ///
    #[inline]
    pub fn sector(&self) -> Option<(SectorIndex, u32)> {
        self.sector
    }

    /// **Arbitrary-precision lattice index + edge-length exponent** of a domain frame; `None` for non-domain frames.
    ///
    /// The universe is infinite in theory, so the domain index uses [`crate::domain::DomainIndex`] (`BigInt`) rather than
    /// a fixed-width integer. **This level is a coarse anchor**: `origin` is computed as `index × 2^k`, and once the index passes
    /// `2^53` f64 starts losing bits - precision comes from the levels below, not from the domain itself.
    ///
    #[inline]
    pub fn domain(&self) -> Option<(&crate::domain::DomainIndex, u32)> {
        self.domain.as_ref().map(|d| (d.index(), d.edge_exp()))
    }

    /// The domain record itself (including the **pre-encoded** 96 bytes). The arena hot path needs it to avoid re-encoding
    /// a `BigInt` for every body on every step (see [`crate::domain::DomainEntry`]).
    #[inline]
    pub fn domain_entry(&self) -> Option<&crate::domain::DomainEntry> {
        self.domain.as_ref()
    }

    /// Human-readable name; `None` = unnamed.
    ///
    /// Used only for diagnostics, recording and archives, **never in coordinate or force computation** - renaming changes no
    /// numeric result at all (a test pins this: the state stepped out before and after a rename is bit-identical).
    #[inline]
    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }
}
