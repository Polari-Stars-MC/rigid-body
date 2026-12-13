//! JNI bindings: the `org.polaris2023.mps.MPSNative` class on the Java side.
//!
//! The whole surface used to live in this file. It is now split twice over:
//!
//! 1. **by crate** -- `rapier` (`mps-core`), `cosmos` (`mps-cosmos`), `abi` (`mps-ffm`
//!    and the bridge slots), `anvilkit` (feature-gated);
//! 2. **by purpose** -- `lifecycle`, `state`, `simulate`, `query`, `readback`, `events`,
//!    `diagnostics`;
//! 3. **by domain** -- the MPS module the entries drive (`soft_body`, `collider`,
//!    `world`, ...); single-domain crates stop at the purpose.
//!
//! An entry lands in one file by two rules: the module it calls decides the domain, and
//! the first verb of its Java name decides the purpose (`Create`/`Build`/`Insert` ->
//! `lifecycle`, `Set`/`Get`/`Is` -> `state`, `Step`/`Apply` -> `simulate`, `Ray`/`Cast`/
//! `Project` -> `query`, `Read`/`Copy`/`Snapshot` -> `readback`, `Event`/`Sensor` ->
//! `events`, `LastError`/`Version` -> `diagnostics`).
//!
//! The leaf modules are re-exported below, so `mps::<entry>` keeps working for the
//! integration tests and for anything that links this crate as an rlib. The exported
//! symbol itself is `Java_org_polaris2023_mps_MPSNative_<entry>`, unchanged.

mod helper;

#[macro_use]
mod macros;
mod prelude;

/// The error slot, also reachable as `crate::er` from `helper.rs`.
pub(crate) use mps_core::rapier::error as er;

pub mod abi;
pub mod anvilkit;
pub mod cosmos;
// The access-mode bundle probe: which optional mode libraries (`mps-arena`,
// `mps-unsafe`) this deployment ships next to the host, and the three
// `MPSNative` methods that report it.
pub mod modes;
pub mod rapier;

// -- abi --
pub use self::abi::diagnostics::*;
pub use self::abi::readback::*;
pub use self::abi::state::*;
// -- anvilkit --
#[cfg(feature = "anvilkit-bridge")]
pub use self::anvilkit::lifecycle::*;
#[cfg(feature = "anvilkit-bridge")]
pub use self::anvilkit::query::*;
#[cfg(feature = "anvilkit-bridge")]
pub use self::anvilkit::simulate::*;
#[cfg(feature = "anvilkit-bridge")]
pub use self::anvilkit::state::*;
// -- cosmos --
pub use self::cosmos::lifecycle::builder::*;
pub use self::cosmos::lifecycle::orbit::*;
pub use self::cosmos::lifecycle::world::*;
pub use self::cosmos::query::world::*;
pub use self::cosmos::readback::domain::*;
pub use self::cosmos::readback::sector::*;
pub use self::cosmos::readback::world::*;
pub use self::cosmos::simulate::world::*;
pub use self::cosmos::state::builder::*;
pub use self::cosmos::state::domain::*;
pub use self::cosmos::state::radio::*;
pub use self::cosmos::state::sector::*;
pub use self::cosmos::state::world::*;
// -- rapier --
pub use self::rapier::diagnostics::fluid_pipeline::*;
pub use self::rapier::diagnostics::soft_pipeline::*;
pub use self::rapier::events::debug_recording::*;
pub use self::rapier::events::events::*;
pub use self::rapier::events::sensor::*;
// The Java push-listener entries live in the `events` purpose file itself (no
// extra leaf module), so they are re-exported here by name like the leaves.
pub use self::rapier::events::{
    COLLISION_SIGNATURE, CONTACT_FORCE_SIGNATURE, worldClearEventListeners,
    worldSetCollisionListener, worldSetContactForceListener,
};
pub use self::rapier::lifecycle::articulation::*;
pub use self::rapier::lifecycle::balloon::*;
pub use self::rapier::lifecycle::bounds::*;
pub use self::rapier::lifecycle::character_body::*;
pub use self::rapier::lifecycle::cloth::*;
pub use self::rapier::lifecycle::collider::*;
pub use self::rapier::lifecycle::collision_mode::*;
pub use self::rapier::lifecycle::compat::*;
pub use self::rapier::lifecycle::controller::*;
pub use self::rapier::lifecycle::crbtree::*;
pub use self::rapier::lifecycle::disasters::*;
pub use self::rapier::lifecycle::dop::*;
pub use self::rapier::lifecycle::events::*;
pub use self::rapier::lifecycle::fluid::*;
pub use self::rapier::lifecycle::fracture::*;
pub use self::rapier::lifecycle::fracture_mesh::*;
pub use self::rapier::lifecycle::granular::*;
pub use self::rapier::lifecycle::hair::*;
pub use self::rapier::lifecycle::joints::*;
pub use self::rapier::lifecycle::matmech::*;
pub use self::rapier::lifecycle::minecraft::*;
pub use self::rapier::lifecycle::neural::*;
pub use self::rapier::lifecycle::rigid_body::*;
pub use self::rapier::lifecycle::rope::*;
pub use self::rapier::lifecycle::rope_knot::*;
pub use self::rapier::lifecycle::rtree::*;
pub use self::rapier::lifecycle::servo_body::*;
pub use self::rapier::lifecycle::soft_body::*;
pub use self::rapier::lifecycle::soft_pipeline::*;
pub use self::rapier::lifecycle::tire_model::*;
pub use self::rapier::lifecycle::vehicle::*;
pub use self::rapier::lifecycle::volcano::*;
pub use self::rapier::lifecycle::voxel::*;
pub use self::rapier::lifecycle::world::*;
pub use self::rapier::query::bounds::*;
pub use self::rapier::query::compat::*;
pub use self::rapier::query::crbtree::*;
pub use self::rapier::query::disasters::*;
pub use self::rapier::query::matmech::*;
pub use self::rapier::query::neural::*;
pub use self::rapier::query::query::*;
pub use self::rapier::query::rtree::*;
pub use self::rapier::query::spaceflight::*;
pub use self::rapier::query::tyndall::*;
pub use self::rapier::query::volcano::*;
pub use self::rapier::query::voxel::*;
pub use self::rapier::readback::collider::*;
pub use self::rapier::readback::fluid_pipeline::*;
pub use self::rapier::readback::granular::*;
pub use self::rapier::readback::rigid_body::*;
pub use self::rapier::readback::soft_body::*;
pub use self::rapier::readback::soft_pipeline::*;
pub use self::rapier::readback::world::*;
pub use self::rapier::simulate::aerodynamics::*;
pub use self::rapier::simulate::character_body::*;
pub use self::rapier::simulate::controller::*;
pub use self::rapier::simulate::crbtree::*;
pub use self::rapier::simulate::disasters::*;
pub use self::rapier::simulate::events::*;
pub use self::rapier::simulate::fluid::*;
pub use self::rapier::simulate::granular::*;
pub use self::rapier::simulate::molecular::*;
pub use self::rapier::simulate::rigid_body::*;
pub use self::rapier::simulate::rtree::*;
pub use self::rapier::simulate::servo_body::*;
pub use self::rapier::simulate::soft_body::*;
pub use self::rapier::simulate::soft_pipeline::*;
pub use self::rapier::simulate::spaceflight::*;
pub use self::rapier::simulate::tire_model::*;
pub use self::rapier::simulate::trajectory::*;
pub use self::rapier::simulate::vehicle::*;
pub use self::rapier::simulate::volcano::*;
pub use self::rapier::simulate::world::*;
pub use self::rapier::state::articulation::*;
pub use self::rapier::state::character_body::*;
pub use self::rapier::state::collider::*;
pub use self::rapier::state::collision_mode::*;
pub use self::rapier::state::controller::*;
pub use self::rapier::state::crbtree::*;
pub use self::rapier::state::events::*;
pub use self::rapier::state::fluid_pipeline::*;
pub use self::rapier::state::granular::*;
pub use self::rapier::state::hair::*;
pub use self::rapier::state::joints::*;
pub use self::rapier::state::matmech::*;
pub use self::rapier::state::minecraft::*;
pub use self::rapier::state::molecular::*;
pub use self::rapier::state::neural::*;
pub use self::rapier::state::rigid_body::*;
pub use self::rapier::state::rope_knot::*;
pub use self::rapier::state::rtree::*;
pub use self::rapier::state::servo_body::*;
pub use self::rapier::state::soft_body::*;
pub use self::rapier::state::soft_pipeline::*;
pub use self::rapier::state::spaceflight::*;
pub use self::rapier::state::thermo::*;
pub use self::rapier::state::tire_model::*;
pub use self::rapier::state::vehicle::*;
pub use self::rapier::state::volcano::*;
pub use self::rapier::state::voxel::*;
pub use self::rapier::state::world::*;
