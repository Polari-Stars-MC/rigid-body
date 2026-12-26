#[cfg(test)]
mod tests {
    use mps_molecular::{Particle, Vec3};

    #[test]
    fn particle_constructor_rejects_invalid_force_fields() {
        assert!(Particle::new(Vec3::zero(), Vec3::zero(), 1.0, 0.0, 1.0, 1.0).is_some());
        assert!(Particle::new(Vec3::zero(), Vec3::zero(), 0.0, 0.0, 1.0, 1.0).is_none());
        assert!(Particle::new(Vec3::zero(), Vec3::zero(), 1.0, 0.0, 1.0, 0.0).is_none());
        assert!(Particle::new(Vec3::zero(), Vec3::zero(), 1.0, 0.0, 0.0, 1.0).is_some());
    }

    #[test]
    fn fixed_flag_survives_copying() {
        let particle = Particle::new(Vec3::zero(), Vec3::zero(), 1.0, 0.0, 0.0, 1.0)
            .expect("valid particle")
            .fixed();
        assert!(particle.fixed);
        assert!(particle.valid());
    }
}
