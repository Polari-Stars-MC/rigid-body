//! Multi-star barycentre - level `4`, the **common centre of mass** of several stars.
//!
//! # What it is
//!
//! In systems like binaries and triples that **have no single centre**, "who orbits whom" has no good answer:
//! both stars orbit the common centre of mass. This level is that centre of mass - a purely geometric anchor with no
//! physical entity of its own (no mass, no radius, no part in gravity).
//!
//! The star frames hang beneath it, so every star is anchored to **the same point** and a binary orbit naturally lands in the
//! right frame without answering "does A orbit B or B orbit A".
//!
//! A single-star system can skip this level entirely (skipping levels is allowed): the star frame can hang directly under a sector.
//!
//! # How it is built
//!
//! [`FrameGraph::set_barycenter`](super::super::FrameGraph::set_barycenter) computes the origin from the
//! mass-weighted barycentre:
//!
//! ```text
//! origin = Σ mᵢ·rᵢ / Σ mᵢ
//! ```
//!
//! Member coordinates must be given in the **parent frame of this frame**, not in root coordinates: the barycentre has to stay at this level's scale,
//! and computing it at `1e26` would wipe out a `1e16` separation completely.
//!
//! # Scale
//!
//! Order `1e9`-`1e13 m` (close binaries to wide binaries). It is far finer than a sector (`2^53 m`),
//! which is exactly why a separate level is needed.

use super::LevelInfo;

/// Table entry for this level.
pub const INFO: LevelInfo = LevelInfo {
    rank: 4,
    name: "barycenter",
    scale_m: 1.0e11,
    lattice_backed: false,
};
