//! Molecular particles and their per-particle force-field parameters.

use crate::vec3::Vec3;

/// A point particle evolved by the molecular layer.
///
/// `epsilon` and `sigma` are the Lennard-Jones well depth and size parameter;
/// `epsilon == 0` disables the Lennard-Jones term for this particle while
/// `sigma` still has to be positive. `charge` is the electrostatic coupling
/// strength in the molecular layer's own units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Particle {
    pub position: Vec3,
    pub velocity: Vec3,
    pub mass: f64,
    pub charge: f64,
    pub epsilon: f64,
    pub sigma: f64,
    /// Fixed particles keep their position and velocity during integration.
    pub fixed: bool,
}

impl Particle {
    /// Constructs a mobile particle, returning `None` for an invalid parameter.
    pub fn new(
        position: Vec3,
        velocity: Vec3,
        mass: f64,
        charge: f64,
        epsilon: f64,
        sigma: f64,
    ) -> Option<Self> {
        let particle = Self {
            position,
            velocity,
            mass,
            charge,
            epsilon,
            sigma,
            fixed: false,
        };
        particle.valid().then_some(particle)
    }

    /// Returns a copy of this particle flagged as fixed.
    pub fn fixed(mut self) -> Self {
        self.fixed = true;
        self
    }

    /// Returns true when the particle parameters are usable by the integrator.
    pub fn valid(&self) -> bool {
        self.position.is_finite()
            && self.velocity.is_finite()
            && self.mass.is_finite()
            && self.mass > 0.0
            && self.charge.is_finite()
            && self.epsilon.is_finite()
            && self.epsilon >= 0.0
            && self.sigma.is_finite()
            && self.sigma > 0.0
    }

    pub(crate) fn to_formula(self) -> mps_formula::ffi::MolecularParticle {
        mps_formula::ffi::MolecularParticle {
            position: mps_formula::ffi::Vec3 {
                x: self.position.x,
                y: self.position.y,
                z: self.position.z,
            },
            velocity: mps_formula::ffi::Vec3 {
                x: self.velocity.x,
                y: self.velocity.y,
                z: self.velocity.z,
            },
            mass: self.mass,
            charge: self.charge,
            epsilon: self.epsilon,
            sigma: self.sigma,
        }
    }
}
