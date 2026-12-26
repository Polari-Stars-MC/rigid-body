#[cfg(test)]
mod tests {
    use mps_molecular::{BodyLink, MolecularSystem, Particle, RigidBodyAccess, Vec3};

    struct TestBodies {
        id: u64,
        position: Vec3,
        velocity: Vec3,
        force: Vec3,
        mass: f64,
    }

    impl RigidBodyAccess for TestBodies {
        fn body_position(&self, body: u64) -> Option<Vec3> {
            (body == self.id).then_some(self.position)
        }

        fn body_velocity(&self, body: u64) -> Option<Vec3> {
            (body == self.id).then_some(self.velocity)
        }

        fn add_force(&mut self, body: u64, force: Vec3) {
            if body == self.id {
                self.force += force;
            }
        }
    }

    #[test]
    fn lennard_jones_pair_evolves_with_equal_and_opposite_momentum() {
        let mut system = MolecularSystem::new(vec![
            Particle::new(Vec3::zero(), Vec3::zero(), 1.0, 0.0, 1.0, 1.0).unwrap(),
            Particle::new(Vec3::new(1.0, 0.0, 0.0), Vec3::zero(), 1.0, 0.0, 1.0, 1.0).unwrap(),
        ])
        .expect("valid system");
        system.coulomb_enabled = false;

        let report = system.step(0.001).expect("valid step");
        assert!(report.potential_energy.is_finite());
        assert!(system.particles[0].velocity.x < 0.0);
        assert!(system.particles[1].velocity.x > 0.0);
        let momentum = system.total_momentum();
        assert!(momentum.x.abs() < 1.0e-12);
    }

    #[test]
    fn body_link_transfers_the_reaction_force() {
        let particle = Particle::new(Vec3::new(1.0, 0.0, 0.0), Vec3::zero(), 1.0, 0.0, 0.0, 1.0)
            .expect("valid particle");
        let mut system = MolecularSystem::new(vec![particle]).expect("valid system");
        let mut body = TestBodies {
            id: 7,
            position: Vec3::zero(),
            velocity: Vec3::zero(),
            force: Vec3::zero(),
            mass: 1.0,
        };
        let link = BodyLink::new(0, 7, Vec3::zero(), 1.0, 0.0).expect("valid link");

        system
            .step_coupled(0.01, &[link], &mut body)
            .expect("valid step");
        assert!(system.particles[0].velocity.x < 0.0);
        assert!(body.force.x > 0.0);

        body.velocity += body.force * (0.01 / body.mass);
        let after = system.total_momentum().x + body.velocity.x * body.mass;
        assert!(after.abs() < 1.0e-12);
    }

    #[test]
    fn thermostat_scales_the_kinetic_temperature() {
        let particle = Particle::new(Vec3::zero(), Vec3::new(1.0, 0.0, 0.0), 1.0, 0.0, 0.0, 1.0)
            .expect("valid particle");
        let mut system = MolecularSystem::new(vec![particle]).expect("valid system");
        let before = system.temperature();
        system
            .apply_berendsen_thermostat(2.0 * before, 1.0, 0.1)
            .expect("valid thermostat");
        assert!(system.temperature() > before);
        assert!(
            system
                .apply_berendsen_thermostat(2.0 * before, 0.0, 0.1)
                .is_none()
        );
    }

    #[test]
    fn invalid_particles_are_rejected() {
        assert!(Particle::new(Vec3::zero(), Vec3::zero(), 0.0, 0.0, 1.0, 1.0).is_none());
        assert!(Particle::new(Vec3::zero(), Vec3::zero(), 1.0, 0.0, 1.0, 0.0).is_none());
        assert!(Particle::new(Vec3::zero(), Vec3::zero(), 1.0, 0.0, 0.0, 1.0).is_some());
    }
}
