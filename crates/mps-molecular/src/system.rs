//! Time evolution of a molecular particle system.
//!
//! The system uses the Lennard-Jones and Coulomb pair formulas from
//! `mps-formula`, a symplectic Euler integrator and optional spring-damper
//! links to rigid bodies. It is intentionally small and deterministic: there is
//! no neighbour list, no random thermostat and no periodic boundary condition.

use crate::coupling::{BodyLink, RigidBodyAccess};
use crate::particle::Particle;
use crate::vec3::Vec3;
use mps_formula::constants::K_B;
use mps_formula::ffi::{Bool, MolecularForceLaw};
use mps_formula::molecular::compute_pair_interaction;

/// A pair-force configuration and a set of particles.
#[derive(Clone, Debug, Default)]
pub struct MolecularSystem {
    pub particles: Vec<Particle>,
    /// Pair interaction cutoff; `0` disables the cutoff.
    pub cutoff_radius: f64,
    /// Dielectric constant of the medium.
    pub relative_permittivity: f64,
    /// Coulomb constant; `0` selects the formula layer's vacuum value.
    pub coulomb_constant: f64,
    /// Softening length in the separation distance.
    pub softening: f64,
    pub lennard_jones_enabled: bool,
    pub coulomb_enabled: bool,
    pub time: f64,
}

/// Diagnostics returned by one molecular step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepReport {
    pub kinetic_energy: f64,
    pub potential_energy: f64,
    pub total_energy: f64,
    /// Kinetic temperature in the molecular layer's units; zero for no mobile
    /// particles.
    pub temperature: f64,
}

impl MolecularSystem {
    /// Creates a system with the default pair-field configuration.
    pub fn new(particles: Vec<Particle>) -> Option<Self> {
        let system = Self {
            particles,
            cutoff_radius: 0.0,
            relative_permittivity: 1.0,
            coulomb_constant: 0.0,
            softening: 0.0,
            lennard_jones_enabled: true,
            coulomb_enabled: true,
            time: 0.0,
        };
        system.is_valid().then_some(system)
    }

    /// Returns true when all particles and force-field parameters are usable.
    pub fn is_valid(&self) -> bool {
        self.particles.iter().all(Particle::valid)
            && self.cutoff_radius.is_finite()
            && self.cutoff_radius >= 0.0
            && self.relative_permittivity.is_finite()
            && self.relative_permittivity > 0.0
            && self.coulomb_constant.is_finite()
            && self.softening.is_finite()
            && self.softening >= 0.0
            && self.time.is_finite()
    }

    /// Sum of pair potentials and forces. The returned force vector has one
    /// entry per particle and is not stored in the system.
    fn internal_forces(&self) -> Option<(Vec<Vec3>, f64)> {
        if !self.is_valid() {
            return None;
        }
        let formula_particles: Vec<_> = self
            .particles
            .iter()
            .copied()
            .map(Particle::to_formula)
            .collect();
        let law = MolecularForceLaw {
            coulomb_constant: self.coulomb_constant,
            relative_permittivity: self.relative_permittivity,
            cutoff_radius: self.cutoff_radius,
            softening: self.softening,
            lennard_jones_enabled: if self.lennard_jones_enabled {
                Bool::TRUE
            } else {
                Bool::FALSE
            },
            coulomb_enabled: if self.coulomb_enabled {
                Bool::TRUE
            } else {
                Bool::FALSE
            },
        };
        let mut forces = vec![Vec3::zero(); self.particles.len()];
        let mut potential = 0.0;
        for i in 0..self.particles.len() {
            for j in (i + 1)..self.particles.len() {
                let report =
                    compute_pair_interaction(formula_particles[i], formula_particles[j], law)?;
                let force = Vec3::new(
                    report.total_force.x,
                    report.total_force.y,
                    report.total_force.z,
                );
                forces[i] += force;
                forces[j] -= force;
                potential += report.total_potential;
            }
        }
        potential.is_finite().then_some((forces, potential))
    }

    fn integrate(&mut self, dt: f64, forces: &[Vec3]) -> f64 {
        let mut kinetic = 0.0;
        for (particle, force) in self.particles.iter_mut().zip(forces.iter()) {
            if particle.fixed {
                continue;
            }
            particle.velocity += *force * (dt / particle.mass);
            particle.position += particle.velocity * dt;
            kinetic += 0.5 * particle.mass * particle.velocity.norm_sq();
        }
        kinetic
    }

    fn report(&self, kinetic: f64, potential: f64) -> StepReport {
        let mobile = self
            .particles
            .iter()
            .filter(|particle| !particle.fixed)
            .count();
        let temperature = if mobile == 0 {
            0.0
        } else {
            2.0 * kinetic / (3.0 * mobile as f64 * K_B)
        };
        StepReport {
            kinetic_energy: kinetic,
            potential_energy: potential,
            total_energy: kinetic + potential,
            temperature,
        }
    }

    /// Advances the particles by one symplectic Euler step.
    pub fn step(&mut self, dt: f64) -> Option<StepReport> {
        if !dt.is_finite() || dt <= 0.0 {
            return None;
        }
        let (forces, potential) = self.internal_forces()?;
        let kinetic = self.integrate(dt, &forces);
        self.time += dt;
        let report = self.report(kinetic, potential);
        report.total_energy.is_finite().then_some(report)
    }

    /// Advances the particles and applies the reaction of every body link.
    ///
    /// All links are validated before any reaction force is written. The body
    /// force is `-F` for the particle force `F`; the host should step the
    /// rigid-body world after this call.
    pub fn step_coupled(
        &mut self,
        dt: f64,
        links: &[BodyLink],
        bodies: &mut impl RigidBodyAccess,
    ) -> Option<StepReport> {
        if !dt.is_finite() || dt <= 0.0 {
            return None;
        }
        let (mut forces, potential) = self.internal_forces()?;
        let mut reactions = Vec::with_capacity(links.len());
        let mut link_potential = 0.0;
        for link in links {
            if link.particle >= self.particles.len()
                || !link.rest_offset.is_finite()
                || !link.stiffness.is_finite()
                || link.stiffness < 0.0
                || !link.damping.is_finite()
                || link.damping < 0.0
            {
                return None;
            }
            let body_position = bodies.body_position(link.body)?;
            let body_velocity = bodies.body_velocity(link.body)?;
            if !body_position.is_finite() || !body_velocity.is_finite() {
                return None;
            }
            let particle = self.particles[link.particle];
            let displacement = particle.position - (body_position + link.rest_offset);
            let relative_velocity = particle.velocity - body_velocity;
            let force = displacement * (-link.stiffness) + relative_velocity * (-link.damping);
            if !force.is_finite() {
                return None;
            }
            forces[link.particle] += force;
            link_potential += 0.5 * link.stiffness * displacement.norm_sq();
            reactions.push((link.body, force));
        }
        for (body, force) in reactions {
            bodies.add_force(body, -force);
        }
        let kinetic = self.integrate(dt, &forces);
        self.time += dt;
        let report = self.report(kinetic, potential + link_potential);
        report.total_energy.is_finite().then_some(report)
    }

    /// Current kinetic energy of the mobile particles.
    pub fn kinetic_energy(&self) -> f64 {
        self.particles
            .iter()
            .filter(|particle| !particle.fixed)
            .map(|particle| 0.5 * particle.mass * particle.velocity.norm_sq())
            .sum()
    }

    /// Current kinetic temperature; zero when there is no mobile particle.
    pub fn temperature(&self) -> f64 {
        let mobile = self
            .particles
            .iter()
            .filter(|particle| !particle.fixed)
            .count();
        if mobile == 0 {
            0.0
        } else {
            2.0 * self.kinetic_energy() / (3.0 * mobile as f64 * K_B)
        }
    }

    /// Berendsen velocity-rescaling thermostat.
    ///
    /// `lambda = sqrt(1 + (dt/tau)(T_target/T - 1))`; returns `None` when the
    /// current temperature is zero or a parameter is invalid.
    pub fn apply_berendsen_thermostat(
        &mut self,
        target_temperature: f64,
        tau: f64,
        dt: f64,
    ) -> Option<()> {
        if !target_temperature.is_finite()
            || target_temperature <= 0.0
            || !tau.is_finite()
            || tau <= 0.0
            || !dt.is_finite()
            || dt <= 0.0
        {
            return None;
        }
        let current = self.temperature();
        if !current.is_finite() || current <= 0.0 {
            return None;
        }
        let factor = (1.0 + (dt / tau) * (target_temperature / current - 1.0)).sqrt();
        if !factor.is_finite() || factor <= 0.0 {
            return None;
        }
        for particle in self.particles.iter_mut().filter(|particle| !particle.fixed) {
            particle.velocity *= factor;
        }
        Some(())
    }

    /// Total linear momentum of all particles.
    pub fn total_momentum(&self) -> Vec3 {
        self.particles
            .iter()
            .map(|particle| particle.velocity * particle.mass)
            .fold(Vec3::zero(), |sum, value| sum + value)
    }

    /// Centre of mass of all particles, or `None` when the system is empty.
    pub fn center_of_mass(&self) -> Option<Vec3> {
        let total_mass: f64 = self.particles.iter().map(|particle| particle.mass).sum();
        if total_mass <= 0.0 || !total_mass.is_finite() {
            return None;
        }
        let weighted = self
            .particles
            .iter()
            .map(|particle| particle.position * particle.mass)
            .fold(Vec3::zero(), |sum, value| sum + value);
        Some(weighted / total_mass)
    }
}
