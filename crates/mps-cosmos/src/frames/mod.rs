//! Frame graph (P1): the first piece of the multi-scale world.
//!
//! Today the engine is **one world frame + floating origin**: `CosmosWorld::recenter` translates the whole world so that
//! every object sits in a range f64 represents well. That cures "the whole scene is too far from the origin",
//! not "the scene itself spans too much" - a `1e6 m` ship and a `1e26 m` galaxy in the same
//! world frame: `recenter` only translates them together, the separation is unchanged, and the distant body still has only
//! `2.2e10 m` of resolution.
//!
//! This module adds the other axis: **a coordinate belongs to a frame**, every level's offset is small, so every
//! scale keeps roughly 1e-16 of **relative** precision without needing wider floats. The chained transform is the only
//! cross-scale channel, and the chain depth has a hard cap ([`MAX_FRAME_DEPTH`]) so rounding cannot accumulate without bound.
//!
//! # Transform convention
//!
//! Each frame records the displacement of its own origin in parent coordinates (`origin`) and the rotation of its orientation relative to the parent
//! (`rotation`, optional). A point's coordinates in the parent frame are:
//!
//! ```text
//! p_parent = origin + rotation * p_frame
//! ```
//!
//! So child-to-root is "rotate, then translate" level by level, and root-to-child is "translate, then rotate back" level by level.
//! With identity rotations and power-of-two offsets the round trip along the whole chain is **bit-exact** (addition is invertible),
//! and the gate test uses that property to prove the chained transform itself introduces no error.
//!
//! # File layout
//!
//! Split into "one concept per file" instead of one 900-line blob:
//!
//! ```text
//! frames/mod.rs            module docs + re-exports (the public path mps_cosmos::frames::* is unchanged)
//! frames/level.rs          FrameLevel enum + MAX_FRAME_DEPTH
//! frames/hierarchy/        the standard levels: one file per level, each declaring itself
//!     mod.rs               LevelInfo table + LEVELS + depth budget
//!     universe.rs  galaxy.rs  sector.rs  barycenter.rs
//!     star.rs  planet.rs  satellite.rs
//! frames/id.rs             FrameId
//! frames/frame.rs          Frame (single-frame record)
//! frames/error.rs          FrameError
//! frames/graph/mod.rs      FrameGraph itself + slot allocation
//! frames/graph/create.rs   building graphs: add_root* / add_child* / add_sector / add_satellite
//! frames/graph/edit.rs     changing state: set_* / advance_rotations / translate_all
//! frames/graph/query.rs    queries: depth / ancestors / root / interaction gate
//! frames/graph/transform.rs coordinate transforms: nearest common ancestor (NCA) / position / separation
//! ```
//!
//! The split follows the **verb** (build / edit / query / convert) and the **level** (universe ... satellite), not the line count:
//! to see how a satellite is defined go to `hierarchy/satellite.rs`, to find where the cross-scale subtraction happens
//! go to `graph/transform.rs`.
//!
//! # What this module does **not** do
//!
//! - it does not touch `CosmosWorld`, does not go through rapier and adds no C ABI (P1 is pure maths + graph, zero ABI cost);
//! - it does no time evolution: frame offsets are constants in P1. Epochs and linear drift are left to P2 (analytic propagation);
//! - it does not decide whether two bodies really touch: it only provides the **level** gate of [`FrameGraph::can_interact`]
//!   (only same-lineage ancestor relations are allowed); the spatial near-field criterion is still computed by the caller.
//!

mod anchored;
mod error;
mod frame;
mod graph;
mod id;
mod level;

/// The standard levels (universe -> galaxy -> sector -> barycenter -> star -> planet -> satellite).
///
/// Public so that the **Rust / JNI side** can enumerate how many levels exist, what each is called and how large it typically is,
/// without copying a constant table into host code. A C host cannot see this table (`cbindgen.toml` filters out
/// `LevelInfo` / `LEVELS` - they contain `&'static str` and `f64`, which mean nothing to C),
/// and the C side gets its level from the integer ordinal returned by `cosmos_frame_level()`.
///
pub mod hierarchy;

pub use anchored::Anchored;
pub use error::FrameError;
pub use frame::Frame;
pub use graph::FrameGraph;
pub use graph::{StructureIssue, StructureIssueKind};
pub use hierarchy::LevelInfo;
pub use id::FrameId;
pub use level::{FrameLevel, MAX_FRAME_DEPTH};
