//! Domain - level `1`, one block of the universe, identified by a **BigInt lattice**.
//!
//! # What it is
//!
//! The universe is infinite in theory, so "the universe" itself cannot be built as a frame - it has no origin and no
//! boundary. What can be built is a **domain**: one block of the universe, identified by an arbitrary-precision integer lattice `(x, y, z)`.
//! So "domain number 0" and "domain number 10^40" are objects of the same kind, and `+1` never overflows.
//!
//! # Why this level uses `BigInt` instead of `i128`
//!
//! For sectors inside a galaxy (level `3`) `i128` is enough: the galaxy radius is `1e21 m` and the indices are of order `1e5`.
//! But the upper bound of a domain index is set by "how far the universe reaches", and that answer **has no upper bound**. Using `i128`
//! would quietly replace "infinite" with "within 1.7e38" - and in engineering those are not the same statement.
//!
//! Details in [`crate::domain`] (including the "unbounded type vs fixed-width encoding" trade-off and the order-of-magnitude argument for 256 bits).
//!
//! # How it is built
//!
//! [`FrameGraph::add_domain`](super::super::FrameGraph::add_domain): the origin is computed from the lattice and
//! a free offset is not accepted (the same reason as for sectors - a free offset silently breaks the "adjacent blocks are equidistant" property).
//!
//! # Scale, and "domains rarely change"
//!
//! The default edge length is `2^80 m ≈ 1.21e24 m` (about `1.28e8 ly`, supercluster scale). A domain is three levels coarser than a galaxy
//! and it is **static**: once built, a domain rarely moves. That is exactly why it sits at the outermost layer of the chain
//! and why "load / unload + state caching" is done at domain granularity - see
//! [`crate::world::DomainRegistry`].
//!

use super::LevelInfo;

/// Table entry for this level.
pub const INFO: LevelInfo = LevelInfo {
    rank: 1,
    name: "domain",
    scale_m: 1.208_925_819_614_629_2e24, // 2^80 m
    lattice_backed: true,
};
