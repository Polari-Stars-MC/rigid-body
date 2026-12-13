//! Planet - level `6`.
//!
//! # What it is
//!
//! A planet. Hangs under a star (or a barycentre), with satellite frames beneath it. A satellite frame is created with
//! [`FrameGraph::add_satellite`](super::super::FrameGraph::add_satellite), which only accepts a planet as its parent.
//!
//! # Why a planet is the typical host of a body-fixed frame
//!
//! A planet's rotation means its surface coordinate system turns relative to the star system. This crate expresses that with a **rotating frame**: the planet frame's
//! `rotation` is the orientation at the current epoch, `angular_velocity = (0, 0, rate)`, and the orientation advances by
//! `ω·dt` every step. A body living in such a frame automatically receives the Coriolis and centrifugal forces.
//!
//! Only **single-level** rotation is allowed: a planet spinning about its own axis with a non-rotating star system is legal; two rotating levels need hop-by-hop
//! coordinate transforms, which this crate does not implement,
//! [`check_single_level_rotation`](super::super::FrameGraph::check_single_level_rotation)
//! so they are rejected explicitly (the approximation is silently wrong when the axes are not coaxial).
//!
//! # Scale
//!
//! `1e6`-`1e9 m` (planet radius up to interplanetary distance).
//!

use super::LevelInfo;

/// Table entry for this level.
pub const INFO: LevelInfo = LevelInfo {
    rank: 6,
    name: "planet",
    scale_m: 1.0e7,
    lattice_backed: false,
};
