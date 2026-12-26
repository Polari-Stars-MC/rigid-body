//! Coupling between molecular particles and rigid bodies.
//!
//! The molecular layer deliberately depends on a small trait rather than on a
//! particular rigid-body container. The optional `rigid-body` feature supplies
//! an adapter for the `mps-core` world; other hosts can implement the same
//! three methods over their own body storage.

use crate::vec3::Vec3;

/// Read/write access to the rigid bodies that molecular particles can couple to.
///
/// `body` is the host's stable body identifier. The molecular layer never
/// creates or destroys bodies; it only reads their pose/velocity and adds a
/// reaction force.
pub trait RigidBodyAccess {
    /// Returns the body's centre position in the molecular layer's coordinates.
    fn body_position(&self, body: u64) -> Option<Vec3>;
    /// Returns the body's centre velocity.
    fn body_velocity(&self, body: u64) -> Option<Vec3>;
    /// Adds a force to the body. The host is responsible for waking it and for
    /// applying the force during its next rigid-body step.
    fn add_force(&mut self, body: u64, force: Vec3);
}

/// A spring-damper tether from one particle to a point fixed relative to a body.
///
/// The particle force is
/// `F = -k (x_particle - (x_body + rest_offset)) - c (v_particle - v_body)`;
/// the body receives `-F`. The offset is in world orientation; a rotating
/// body's local anchor is not modelled here.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyLink {
    pub particle: usize,
    pub body: u64,
    pub rest_offset: Vec3,
    pub stiffness: f64,
    pub damping: f64,
}

impl BodyLink {
    /// Constructs a tether, rejecting negative stiffness/damping or a
    /// non-finite offset.
    pub fn new(
        particle: usize,
        body: u64,
        rest_offset: Vec3,
        stiffness: f64,
        damping: f64,
    ) -> Option<Self> {
        (rest_offset.is_finite()
            && stiffness.is_finite()
            && stiffness >= 0.0
            && damping.is_finite()
            && damping >= 0.0)
            .then_some(Self {
                particle,
                body,
                rest_offset,
                stiffness,
                damping,
            })
    }
}
