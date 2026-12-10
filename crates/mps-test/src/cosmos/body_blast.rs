//! Test mirror for `mps_cosmos::body_blast`.
//!
//! A 2 kg body at rest takes a 10 N·s blast along a non-unit +Z normal and
//! gains 5 m/s on Z. A negative impulse is rejected and leaves the velocity
//! at zero. `lib.rs` is not modified by this file.

#[cfg(test)]
mod tests {
    use mps_cosmos::Vector;
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::body_blast::apply_blast_impulse;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig};

    #[test]
    fn blast_along_non_unit_normal_sets_z_speed() {
        let mut world = CosmosWorld::new(CosmosWorldConfig::default());
        let handle = world.insert_body(satellite_builder(2.0, Vector::ZERO, Vector::ZERO, 1.0));

        let applied = apply_blast_impulse(&mut world, handle, 10.0, Vector::new(0.0, 0.0, 2.0));
        assert!(applied);

        let velocity = world.body_linvel(handle).expect("body exists");
        assert!(velocity.x.abs() < 1.0e-12);
        assert!(velocity.y.abs() < 1.0e-12);
        assert!((velocity.z - 5.0).abs() < 1.0e-12);
        assert!((world.body_mass(handle).expect("body exists") - 2.0).abs() < 1.0e-12);
    }

    #[test]
    fn negative_impulse_is_rejected_and_velocity_stays_zero() {
        let mut world = CosmosWorld::new(CosmosWorldConfig::default());
        let handle = world.insert_body(satellite_builder(2.0, Vector::ZERO, Vector::ZERO, 1.0));

        let applied = apply_blast_impulse(&mut world, handle, -10.0, Vector::new(0.0, 0.0, 2.0));
        assert!(!applied);

        let velocity = world.body_linvel(handle).expect("body exists");
        assert_eq!(velocity, Vector::ZERO);
    }
}
