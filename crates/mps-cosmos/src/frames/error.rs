//! Frame-graph operation errors.
//!
//! Every variant maps to one C ABI status code (`COSMOS_FRAME_*`, see `ffi::frame_error_code`).
//! **Variants are only ever added, never changed**: removing or editing one silently sends an old host down the wrong branch.

use super::FrameLevel;

/// Operation error of the frame graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// The parent frame passed to `add_child` does not exist.
    UnknownParent,
    /// The queried frame does not exist (forged handle, or already discarded).
    UnknownFrame,
    /// The body handle does not exist (removed, or never created).
    ///
    /// Distinct from [`Self::UnknownFrame`]: a body operation can be asked about a handle
    /// whose frame half is fine, and "no such body" is a different answer from "no such frame".
    UnknownBody,
    /// Chain depth exceeds [`super::MAX_FRAME_DEPTH`].
    DepthExceeded,
    /// The two frames are not in the same tree, so there is no legal common coordinate system.
    DifferentRoot,
    /// The separation the caller asked for cannot be resolved at the scale the two frames share.
    ///
    /// `position_in_ancestor` stops at the nearest common ancestor, so the difference is
    /// computed from coordinates of that magnitude. When the two points sit close together
    /// compared with it, every significant bit of their difference is gone: the honest answer
    /// is "the ulp of the ancestor's scale", not a number. `ulp_m` is that ulp and
    /// `requested_m` the separation that was asked for, both rounded to whole metres.
    ///
    /// A caller that genuinely needs the value must descend to a deeper common frame (the
    /// sector lattice does this internally for same-galaxy pairs) or store the points in
    /// the same frame.
    PrecisionExhausted {
        /// One unit in the last place at the common ancestor's scale, in metres.
        ulp_m: u64,
        /// The separation that was requested, in metres.
        requested_m: u64,
    },
    /// The frame offset contains `NaN`/`Inf`, or the angular velocity is not finite.
    NonFiniteOrigin,
    /// The frame carries an orientation and the **angular velocity is not zero**: this crate does not implement the Coriolis / centrifugal terms.
    ///
    ///  this path is **no longer triggered by `assign`** - a rotating frame can now carry dynamics,
    /// and the inertial force is computed in `FrameScope::inertial_acceleration`. The variant is kept because the C ABI
    /// code `COSMOS_FRAME_ROTATING` has to stay backward compatible (old hosts may branch on it), so it is only
    /// returned when the frame graph itself is inconsistent (non-finite angular velocity).
    ///
    RotatingFrameNotSupported,
    /// The current integration mode does not support frame scopes.
    ///
    /// The `RapierForce` path hands the forces to rapier's semi-implicit Euler, so integration happens in
    /// `translation` (the root frame) and there is nowhere to put in-frame precision. See item 2 of the
    /// [`crate::frame_scope`] documentation.
    UnsupportedIntegrationMode,
    /// An ancestor frame is also rotating: the fictitious forces of two nested rotations need a per-hop coordinate transform, which this crate does not implement.
    ///
    /// Simply adding the angular velocities is exactly right when the axes are **coaxial** and silently wrong when they are not,
    /// so it is rejected explicitly. See [`super::FrameGraph::check_single_level_rotation`].
    NestedRotationNotSupported,
    /// Levels in the wrong order: the child's [`FrameLevel`] is not strictly deeper than the parent's.
    ///
    /// Such a graph is numerically convertible, but it bypasses the common ancestor it should go through and pushes cross-scale conversion back to
    /// "subtracting two `1e26` values" - so it is rejected at graph-build time instead of being discovered after some trajectory has quietly drifted.
    ///
    /// **Also** returned by the level-specific constructors for a parent that is deeper than the child
    /// but still the wrong level: [`super::FrameGraph::add_sector`] only accepts a galaxy, and
    /// [`super::FrameGraph::add_satellite`] only accepts a planet. `parent` is then the declared level
    /// that was refused, `child` the level being constructed.
    ///
    LevelOutOfOrder {
        /// Level declared by the parent frame.
        parent: FrameLevel,
        /// The requested child level (which is not deeper).
        child: FrameLevel,
    },
    /// The sector lattice index exceeds `2^52`: the origin is no longer exactly representable.
    ///
    /// Space outside a sector should be carried directly by the galaxy frame instead of being forced into a sector - once the index passes
    /// `2^52`, `index as f64` starts losing bits and the exactness property "adjacent sectors are always one edge length apart"
    /// stops holding. Rejecting is better than returning an approximate origin.
    ///
    SectorIndexOutOfRange,
    /// The domain index exceeds the 256-bit encoding range.
    ///
    /// `BigInt` itself is unbounded, but arena slots / JNI `byte[]` / C buffers are all **fixed length**,
    /// 96 bytes. An over-wide index is **rejected** rather than truncated: truncation would silently turn "domain `2^300`" into
    /// "domain `0`", stacking two regions `1e100 m` apart on top of each other with no numeric sign of trouble.
    ///
    DomainIndexOutOfRange,
}
