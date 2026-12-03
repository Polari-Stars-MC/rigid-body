//! Frame-tagged runtime coordinates: a [`Position`] that knows which frame it lives in.
//!
//! # Why this type exists
//!
//! [`Position`] is a `#[repr(transparent)]` f64 triple with no idea which frame it belongs
//! to, so "which frame is this in?" is a verbal convention carried by function parameters.
//! Two silent failures follow from that:
//!
//! - a value returned by [`FrameGraph::position_in_root`] (magnitude up to `1e24 m`, one ulp
//!   is `2.7e8 m`) can be handed to anything that takes a `Position`, including a force law,
//!   and nothing in the type system objects;
//! - a caller can pass `(frame_a, local_a, frame_b, local_b)` in the wrong order, or reuse a
//!   local coordinate with the wrong frame, and the arithmetic still type-checks.
//!
//! [`Anchored`] pairs the two, so `Position` never travels alone on the API surface. It is
//! deliberately **not** a coordinate-space transform on its own: converting between frames
//! still has to go through [`FrameGraph`] (see [`FrameGraph::separation_of`] and
//! [`FrameGraph::to_frame`]), because only the graph knows the parent chain.
//!
//! # What it does not fix
//!
//! The frame id makes a mismatch *visible*, not impossible: `Anchored::new` will happily take
//! any frame id, and a forged id is rejected only when a graph looks it up. What it does remove
//! is the class of bug where two bare `Position`s silently belong to different frames.

use super::FrameId;
use crate::offset::{Offset, Position};

/// A coordinate **inside one frame**, tagged with that frame.
///
/// Copyable and cheap: it is one `u32`-backed id plus three `f64`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Anchored {
    frame: FrameId,
    local: Position,
}

impl Anchored {
    /// Tags `local` as a coordinate in `frame`.
    ///
    /// No validation happens here: the id is checked when a [`FrameGraph`] resolves it. That
    /// keeps this a pure constructor usable in hot paths.
    pub const fn new(frame: FrameId, local: Position) -> Self {
        Self { frame, local }
    }

    /// The frame this coordinate belongs to.
    pub const fn frame(self) -> FrameId {
        self.frame
    }

    /// The local coordinate inside [`Self::frame`].
    pub const fn local(self) -> Position {
        self.local
    }

    /// Same frame as `other`?
    pub fn same_frame(self, other: Self) -> bool {
        self.frame == other.frame
    }

    /// The displacement to `other`, **only** when both live in the same frame.
    ///
    /// This is the one place a bare f64 subtraction is legitimate: no transform is involved,
    /// so nothing can be lost. Crossing frames must go through [`FrameGraph::separation_of`],
    /// which knows the ancestor chain and the lattice shortcut.
    pub fn offset_within_frame(self, other: Self) -> Option<Offset> {
        self.same_frame(other)
            .then(|| Offset::between(self.local, other.local))
    }
}
