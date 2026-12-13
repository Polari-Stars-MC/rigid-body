//! Satellite - level `7`, the finest level of the standard chain.
//!
//! # What it is
//!
//! A natural or artificial satellite orbiting a planet. It hangs under a planet frame and is the leaf of the whole chain.
//!
//! # Construction
//!
//! [`FrameGraph::add_satellite`](super::super::FrameGraph::add_satellite) is the entry point: the
//! parent **must** be a planet frame, and [`FrameGraph::validate_structure`](super::super::FrameGraph::validate_structure)
//! reports [`StructureIssueKind::SatelliteOutsidePlanet`](super::super::StructureIssueKind::SatelliteOutsidePlanet)
//! for graphs built any other way (an archive, or the generic `add_child_leveled`).
//!
//! # Why this level is also the depth cap
//!
//! [`MAX_FRAME_DEPTH`](super::super::MAX_FRAME_DEPTH) is exactly this level's ordinal: the standard chain
//! ends here. Deeper layering (a satellite's satellite, surface-local coordinates) should no longer be solved by stacking more frames -
//! that belongs to analytic propagation or to render-layer local coordinates, not to a dynamic frame. The point of the hard cap is
//! to stop the unbounded stacking of "a precision problem, so add another level".
//!
//! # Scale
//!
//! `1e5`-`1e9 m` (low orbit up to high or distant orbits). At this scale the ulp is about `1e-11` m,
//! finer than any real measurement, so the `1e-16` relative precision is fully delivered.

use super::LevelInfo;

/// Table entry for this level.
pub const INFO: LevelInfo = LevelInfo {
    rank: 7,
    name: "satellite",
    scale_m: 1.0e7,
    lattice_backed: false,
};
