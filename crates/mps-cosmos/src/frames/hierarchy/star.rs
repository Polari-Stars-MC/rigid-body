//! Star - level `5`.
//!
//! # What it is
//!
//! A star (including the central body of a single-star system). Its coordinates are usually given relative to
//! the [barycentre](super::barycenter) or to a sector, and planet frames hang beneath it.
//!
//! The star frame is the **carrier of a gravity centre**: a celestial source (`CelestialSource`) of `CosmosWorld` can
//! declare which frame it belongs to, so the "planet orbits star" force is computed at the star frame's scale instead of
//! in the galaxy frame (`1e21 m`) - the two differ by 5 orders of magnitude, and so does the error.
//!
//! # Scale
//!
//! `1e9`-`1e12 m` (stellar radius up to interstellar distance). At this scale the ulp is about `1e-7`-`1e-4 m`,
//! which is entirely sufficient for planetary orbits (`1e11 m` with velocity changes of order `1e-3 m/s`).

use super::LevelInfo;

/// Table entry for this level.
pub const INFO: LevelInfo = LevelInfo {
    rank: 5,
    name: "star",
    scale_m: 1.0e11,
    lattice_backed: false,
};
