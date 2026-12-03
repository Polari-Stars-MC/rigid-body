//! Universe - level `0`, the root of the whole chain.
//!
//! # What it is
//!
//! The topmost level of the inertial reference. In a universe frame there is no "who orbits whom", only absolute positions and orientations;
//! every other level is a tree beneath it. A world may have **several** universe roots (two unrelated
//! galaxies, one tree each), and asking for coordinates across roots returns
//! [`FrameError::DifferentRoot`](super::super::FrameError::DifferentRoot)——
//! which is exactly how "there is no common frame between them" is expressed.
//!
//! # Scale
//!
//! No scale: `f64::INFINITY`. At this level the magnitude of coordinates already exceeds what f64 can
//! resolve (the ulp at `1e26 m` is ≈ `2.2e10 m`), so universe-frame coordinates may **only serve as a display/cache
//! view** and must never be used to compute forces. Real force evaluation goes through the nearest common ancestor.
//!

use super::LevelInfo;

/// Table entry for this level.
pub const INFO: LevelInfo = LevelInfo {
    rank: 0,
    name: "universe",
    scale_m: f64::INFINITY,
    lattice_backed: false,
};
