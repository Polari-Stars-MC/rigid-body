//! Galaxy - level `2`.
//!
//! # What it is
//!
//! A gravitationally bound collection of star systems. In the standard chain it is "the first level with a real scale":
//! the universe frame only provides the inertial reference, and the galaxy frame is the first to say where this space actually is.
//!
//! A galaxy is **not** a lattice block - the sectors (`3`) below it are what cut space into uniform blocks. See
//! [`sector`](super::sector): lattice exactness requires the index to stay within `2^52`, and the number of sectors inside a galaxy (of order `1e5`) is
//! far inside that bound, while the galaxy itself does not need to be cut into blocks.
//!
//! # Scale
//!
//! Order `1e21 m` (about `1e5 ly`). Adding and subtracting in the galaxy frame has an ulp of about `1e5 m` - fine for stars
//! (`1e16 m` apart), not enough for planets (`1e11 m`), so the layering has to continue downwards.
//!
//! # How it is built
//!
//! `add_root_leveled(Galaxy)` or `add_child_leveled(universe, ..., Galaxy)`.
//! A sector may only hang under a galaxy (or something deeper), see
//! [`FrameGraph::add_sector`](super::super::FrameGraph::add_sector).

use super::LevelInfo;

/// Table entry for this level.
pub const INFO: LevelInfo = LevelInfo {
    rank: 2,
    name: "galaxy",
    scale_m: 1.0e21,
    lattice_backed: false,
};
