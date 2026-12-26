//! Adapter from the molecular coupling trait to an `mps-core` world.
//!
//! The adapter holds the real `WorldHandle`; the caller must keep that world
//! alive for the adapter's lifetime and must not create a second mutable alias
//! to it. It only reads body pose/velocity and enqueues a force, so it is safe
//! to use alongside a normal rigid-body step sequence.

use crate::coupling::RigidBodyAccess;
use crate::vec3::Vec3;
use mps_core::rapier::ffi::{Bool, RigidBodyHandleRaw, WorldHandle};
use mps_core::rapier::{error, rigid_body};

/// A borrowed `mps-core` world whose bodies can be driven by molecular links.
pub struct MpsCoreBodies {
    world: *mut WorldHandle,
}

impl MpsCoreBodies {
    /// Wraps a live world pointer.
    ///
    /// # Safety
    ///
    /// `world` must be a live pointer returned by `world_create` (or one of its
    /// variants) for the lifetime of this adapter, and the caller must not
    /// destroy it while the adapter is in use.
    pub unsafe fn new(world: *mut WorldHandle) -> Self {
        Self { world }
    }
}

impl RigidBodyAccess for MpsCoreBodies {
    fn body_position(&self, body: u64) -> Option<Vec3> {
        error::last_error_clear();
        let translation =
            rigid_body::rigid_body_get_translation(self.world, body as RigidBodyHandleRaw);
        if error::last_error_code() != 0 {
            return None;
        }
        let value = Vec3::new(translation.x, translation.y, translation.z);
        value.is_finite().then_some(value)
    }

    fn body_velocity(&self, body: u64) -> Option<Vec3> {
        error::last_error_clear();
        let velocity = rigid_body::rigid_body_get_linvel(self.world, body as RigidBodyHandleRaw);
        if error::last_error_code() != 0 {
            return None;
        }
        let value = Vec3::new(velocity.x, velocity.y, velocity.z);
        value.is_finite().then_some(value)
    }

    fn add_force(&mut self, body: u64, force: Vec3) {
        let force = mps_core::rapier::ffi::Vec3 {
            x: force.x,
            y: force.y,
            z: force.z,
        };
        rigid_body::rigid_body_add_force(self.world, body as RigidBodyHandleRaw, force, Bool::TRUE);
    }
}
