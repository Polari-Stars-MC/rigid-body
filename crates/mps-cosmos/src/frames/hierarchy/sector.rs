//! Sector - level `3`, a **uniform block** inside a galaxy.
//!
//! # What it is
//!
//! One block of space cut out of a galaxy by a uniform lattice. It is the **only** level in the whole chain that must be carried by an integer lattice
//! ([`LevelInfo::lattice_backed`] is `true`), because "which sector does a point belong to"
//! must be a **discrete, jitter-free** decision: near a boundary, floating-point division makes a body bounce back and forth between two adjacent sectors,
//! and every bounce changes the coordinate system, so the trajectory takes an unexplained kink.
//!
//! Exactness rests on three properties (all in [`crate::sector`]):
//!
//! 1. membership `floor(x / edge)`: with `edge = 2^k` the division only touches the exponent -> no rounding -> a unique integer;
//! 2. origin `index × 2^k`: for `|index| ≤ 2^52` the conversion from integer to float is exact;
//! 3. neighbour conversion: the difference between adjacent origins is **always exactly** `edge`, so one add or subtract suffices.
//!
//! # Two kinds of "sector frame", do not mix them up
//!
//! | built by | level | has a lattice index? | purpose |
//! | --- | --- | --- | --- |
//! | [`FrameGraph::add_sector`](super::super::FrameGraph::add_sector) | `Sector` | **yes** | a real block, origin computed from the lattice |
//! | [`FrameGraph::add_child_leveled`](super::super::FrameGraph::add_child_leveled)`(.., Sector)` | `Sector` | no | level tag only, used by pure level tests (e.g. NCA precision chains) |
//!
//! The latter not building a block is **deliberate**: it lets a graph that only cares about level order (a synthetic 5-level chain testing the nearest
//! common ancestor) avoid inventing lattice parameters just to pass validation. The cost is that such a frame's
//! [`Frame::sector`](super::super::Frame::sector) is `None` and `sector_of` skips it.
//! If a block is needed, use `add_sector`; on that path the origin is **not** accepted freely from the caller.
//!
//! # Scale
//!
//! The default edge length is `2^53 m ≈ 0.95 ly`, see [`crate::sector::DEFAULT_SECTOR_EDGE_EXP`].
//! Local coordinates inside a sector fall in `[0, edge)`, so the relative precision is `1e-16 × edge` rather than
//! `1e-16 × galaxy scale` - that is the quantitative meaning of "uniform sectors preserve precision".
//!

use super::LevelInfo;

/// Table entry for this level.
pub const INFO: LevelInfo = LevelInfo {
    rank: 3,
    name: "sector",
    scale_m: 9.007_199_254_740_992e15, // 2^53 m, i.e. the default edge length
    lattice_backed: true,
};
