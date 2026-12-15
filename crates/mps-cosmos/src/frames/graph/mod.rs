//! The frame graph itself and its slot allocation.
//!
//! The implementation is split into sibling files by **verb**: `create` (build graphs), `edit` (change state), `query`
//! (inspect topology) and `transform` (convert coordinates). All four files write `impl FrameGraph` - Rust allows
//! the `impl` blocks of one type to be spread over any module of the same crate, so the split changes no call site.

mod create;
mod edit;
mod query;
mod transform;
mod validate;

pub use validate::{StructureIssue, StructureIssueKind};

use super::{Frame, FrameId, FrameLevel};
use crate::offset::Offset;
use crate::sector::SectorIndex;
use rapier3d::prelude::{Rotation, Vector};

/// One frame tree (a forest: several roots are allowed).
///
/// Handles are allocated by index and a `Vec` gives `O(1)` frame lookup; there is no removal, so a handle never goes stale,
/// deliberately so: reusing a handle would let an old frame in a cache or recording masquerade as a new one (the same
/// lesson).
#[derive(Clone, Debug, Default)]
pub struct FrameGraph {
    pub(super) frames: Vec<Option<Frame>>,
    /// **Archive-only** exact anchors, parallel to `frames` (see [`FrameGraph::set_archive_anchor`]).
    ///
    /// Kept beside the frames instead of inside [`Frame`] so that a frame, which every physics
    /// query touches, does not grow by the size of an optional big-number coordinate.
    pub(super) anchors: Vec<Option<crate::storage::StoredCoord>>,
}

impl FrameGraph {
    /// An empty graph (no root, so no coordinates either).
    pub fn new() -> Self {
        Self {
            frames: Vec::new(),
            anchors: Vec::new(),
        }
    }

    /// Number of allocated frames (including discarded slots; nothing discards today, so it equals the number of live frames).
    pub fn len(&self) -> usize {
        self.frames.iter().filter(|f| f.is_some()).count()
    }

    /// Whether there is no frame yet.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Number of independent coordinate roots in this forest.
    pub fn root_count(&self) -> usize {
        self.frames
            .iter()
            .filter(|slot| slot.as_ref().is_some_and(|frame| frame.parent().is_none()))
            .count()
    }

    /// Look up a frame record.
    pub fn frame(&self, id: FrameId) -> Option<&Frame> {
        self.frames
            .get(id.index() as usize)
            .and_then(|f| f.as_ref())
    }

    /// Frozen frames remain readable, but are unavailable to editing and membership changes.
    pub(crate) fn frozen(&self, id: FrameId) -> bool {
        self.frame(id).is_some_and(|f| f.frozen)
    }

    pub(crate) fn set_frozen(
        &mut self,
        id: FrameId,
        frozen: bool,
    ) -> Result<(), super::FrameError> {
        let frame = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
            .ok_or(super::FrameError::UnknownFrame)?;
        frame.frozen = frozen;
        Ok(())
    }

    pub(crate) fn set_subtree_frozen(
        &mut self,
        root: FrameId,
        frozen: bool,
    ) -> Result<(), super::FrameError> {
        if self.frame(root).is_none() {
            return Err(super::FrameError::UnknownFrame);
        }
        let ids: Vec<_> = self
            .frames
            .iter()
            .flatten()
            .filter(|frame| {
                let mut current = Some(frame.id);
                while let Some(id) = current {
                    if id == root {
                        return true;
                    }
                    current = self.frame(id).and_then(Frame::parent);
                }
                false
            })
            .map(Frame::id)
            .collect();
        for id in ids {
            self.set_frozen(id, frozen)?;
        }
        Ok(())
    }

    fn editable(&mut self, id: FrameId) -> Option<&mut Frame> {
        self.frames
            .get_mut(id.index() as usize)?
            .as_mut()
            .filter(|f| !f.frozen)
    }

    /// Append a slot and return the new handle. **The only allocation point**.
    ///
    /// Graph building (`create.rs`) validates first and then calls this function: squeezing "write one slot" into
    /// one place means the "handle == index" invariant can only be broken in one place.
    fn push_child(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
        angular_velocity: Vector,
        level: Option<FrameLevel>,
        sector: Option<(SectorIndex, u32)>,
        domain: Option<crate::domain::DomainEntry>,
    ) -> Result<FrameId, super::FrameError> {
        // The non-finite check lives here rather than at each call site: `add_child_spinning` and
        // `add_child_leveled` both need it, and writing it twice would eventually miss one.
        if !origin.is_finite()
            || !angular_velocity.x.is_finite()
            || !angular_velocity.y.is_finite()
            || !angular_velocity.z.is_finite()
        {
            return Err(super::FrameError::NonFiniteOrigin);
        }
        if self.frozen(parent) {
            return Err(super::FrameError::UnknownParent);
        }
        let depth = self.depth(parent)?;
        if depth + 1 > super::MAX_FRAME_DEPTH {
            return Err(super::FrameError::DepthExceeded);
        }
        let id = FrameId::from_index(self.frames.len() as u32);
        self.frames.push(Some(Frame {
            id,
            frozen: false,
            parent: Some(parent),
            origin,
            origin_velocity: Vector::ZERO,
            rotation,
            angular_velocity,
            level,
            sector,
            domain,
            name: None,
        }));
        // Keep the anchor table the same length as the frame table: one `None` per frame, so a
        // lookup by frame index needs no search and cannot go out of step.
        self.anchors.push(None);
        Ok(id)
    }

    /// Attaches an **exact anchor** to a frame (see [`crate::storage::StoredCoord`]).
    ///
    /// This is archive-only state: the physics path never reads it, and the frame's f64 origin
    /// stays authoritative for every computation. Its single purpose is to let a save file keep
    /// a galaxy catalogue value that f64 cannot hold, instead of recording only the rounded
    /// origin the runtime was forced to accept.
    pub fn set_archive_anchor(
        &mut self,
        frame: FrameId,
        anchor: crate::storage::StoredCoord,
    ) -> Result<(), super::FrameError> {
        self.replace_archive_anchor(frame, Some(anchor))
    }

    pub(crate) fn replace_archive_anchor(
        &mut self,
        frame: FrameId,
        anchor: Option<crate::storage::StoredCoord>,
    ) -> Result<(), super::FrameError> {
        if self.frozen(frame) {
            return Err(super::FrameError::UnknownFrame);
        }
        let index = frame.index() as usize;
        let slot = self
            .anchors
            .get_mut(index)
            .filter(|_| self.frames.get(index).is_some_and(Option::is_some))
            .ok_or(super::FrameError::UnknownFrame)?;
        *slot = anchor;
        Ok(())
    }

    /// The exact anchor attached to `frame`, if any.
    pub fn archive_anchor(&self, frame: FrameId) -> Option<&crate::storage::StoredCoord> {
        self.anchors
            .get(frame.index() as usize)
            .and_then(Option::as_ref)
    }
}
