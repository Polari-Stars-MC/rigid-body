//! The **formal table** of the standard levels: universe -> domain -> galaxy -> sector ->
//! barycenter -> star -> planet -> satellite.
//!
//! One file per level, each declaring what it is called, what its typical spatial scale is and whether it has to be a lattice
//! block. That way answering "what is a satellite" means opening `satellite.rs` instead of digging through a 900-line
//! file.
//!
//! # Division of labour between this table and `FrameLevel`
//!
//! - [`super::FrameLevel`] fixes the **numbering** (`0..=7`, the C ABI's `COSMOS_LEVEL_*` depends
//!   on it, so it cannot move);
//! - this module fixes the **meaning** (name, scale, constraints), which changes as understanding improves.
//!
//! Their consistency is pinned by the `const` assertions below: table length == 8, and `rank` of entry i == i.
//! In other words, "added a level to the enum but forgot the file" is red at **compile time**.
//!
//! # Why a "typical scale" at all
//!
//! It takes part in no computation and serves two things: it gives a human an order-of-magnitude anchor (a `1e7 m` planet vs
//! a `1e24 m` domain), and it gives diagnostics/recording a sanity check for "which level should this coordinate fall on".
//! It is data rather than a comment because a comment never makes it into a log.
//!

pub mod barycenter;
pub mod domain;
pub mod galaxy;
pub mod planet;
pub mod satellite;
pub mod sector;
pub mod star;
pub mod universe;

/// Metadata for one level. Every field is a compile-time constant, so `LEVELS` is a zero-cost static table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LevelInfo {
    /// Level ordinal (equal to the discriminant of [`super::FrameLevel`]).
    pub rank: u8,
    /// Fixed-width ASCII name (for diagnostics, logs and recording reconciliation; comparable across hosts).
    pub name: &'static str,
    /// Typical spatial scale (metres). **Not used in any computation**, only as an order-of-magnitude anchor and sanity check.
    /// The topmost level uses `f64::INFINITY` (the universe has no "scale").
    pub scale_m: f64,
    /// Whether this level **must** be carried by an integer lattice block (domains and sectors are).
    ///
    /// `true` means a legal instance should come from a construction method that takes lattice parameters
    /// (`FrameGraph::add_domain` / `FrameGraph::add_sector`) rather than
    /// `add_child_leveled`. See the notes in `domain.rs` / `sector.rs`.
    pub lattice_backed: bool,
}

/// All levels, in ascending `rank` order.
///
/// Order is depth (later entries are finer); [`super::MAX_FRAME_DEPTH`] is derived from this table's length.
pub const LEVELS: [LevelInfo; 8] = [
    universe::INFO,
    domain::INFO,
    galaxy::INFO,
    sector::INFO,
    barycenter::INFO,
    star::INFO,
    planet::INFO,
    satellite::INFO,
];

/// Look up a table entry by ordinal (returns `None` when out of range).
pub fn info(rank: u8) -> Option<&'static LevelInfo> {
    LEVELS.get(rank as usize)
}

/// The table length must equal the number of enum variants, and every `rank` must equal its index.
///
/// This turns "added a level but forgot the file / put them in the wrong order" into a compile error instead of a run-time
/// `LEVELS[rank]` out-of-bounds panic.
const _: () = {
    assert!(LEVELS.len() == 8);
    assert!(LEVELS[0].rank == 0);
    assert!(LEVELS[1].rank == 1);
    assert!(LEVELS[2].rank == 2);
    assert!(LEVELS[3].rank == 3);
    assert!(LEVELS[4].rank == 4);
    assert!(LEVELS[5].rank == 5);
    assert!(LEVELS[6].rank == 6);
    assert!(LEVELS[7].rank == 7);
    // Domains and sectors are the only two levels that must be lattice-backed.
    assert!(LEVELS[1].lattice_backed);
    assert!(LEVELS[3].lattice_backed);
};
