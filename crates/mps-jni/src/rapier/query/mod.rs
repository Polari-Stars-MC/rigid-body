//! `rapier` entries whose purpose is `query`: spatial and numeric questions: casts, intersections, projections, evaluations.

pub mod bounds;
pub mod compat;
pub mod crbtree;
pub mod disasters;
pub mod matmech;
pub mod neural;
#[allow(clippy::module_inception)] // the purpose folder and its leaf share a name by design
pub mod query;
pub mod rtree;
pub mod spaceflight;
pub mod tyndall;
pub mod volcano;
pub mod voxel;
