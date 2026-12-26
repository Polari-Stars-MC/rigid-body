//! Molecular-layer dynamics coupled to rigid bodies.
//!
//! `mps-molecular` evolves point particles under Lennard-Jones and Coulomb pair
//! forces and optionally springs them to rigid bodies. The molecular layer is a
//! pure Rust library: it never owns a world and it never depends on Rapier
//! types. Hosts implement [`RigidBodyAccess`] for their body storage; with the
//! default `rigid-body` feature, [`MpsCoreBodies`] is a ready adapter for an
//! `mps-core` world.
//!
//! The integrator is a deterministic symplectic Euler step with a pair cutoff,
//! optional Berendsen thermostat and no neighbour list or periodic boundaries.
//! That makes it suitable for small coupled demonstrations and for a host that
//! already has a rigid-body step of its own.

#[cfg(feature = "rigid-body")]
mod core_coupling;
pub mod coupling;
pub mod particle;
pub mod system;
pub mod vec3;

#[cfg(feature = "rigid-body")]
pub use core_coupling::MpsCoreBodies;
pub use coupling::{BodyLink, RigidBodyAccess};
pub use particle::Particle;
pub use system::{MolecularSystem, StepReport};
pub use vec3::Vec3;
