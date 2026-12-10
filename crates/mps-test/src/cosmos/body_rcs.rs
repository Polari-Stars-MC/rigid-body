//! RCS torque: a finite positive `dt` must spin the body, and `dt == 0` must not.

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig};
    use rapier3d::prelude::Vector;

    #[test]
    fn torque_over_positive_dt_spins_about_z() {
        let mut world = CosmosWorld::new(CosmosWorldConfig::default());
        let handle = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 1.0));
        let applied = mps_cosmos::body_rcs::apply_rcs_torque(
            &mut world,
            handle,
            Vector::new(0.0, 0.0, 10.0),
            0.1,
        );
        assert!(applied, "known handle and finite positive dt must apply");
        let angvel = world.body_angvel(handle).expect("body exists");
        assert!(
            angvel.z != 0.0,
            "z angular velocity must be non-zero after the torque, got {angvel:?}"
        );
    }

    #[test]
    fn zero_dt_leaves_angular_velocity_at_rest() {
        let mut world = CosmosWorld::new(CosmosWorldConfig::default());
        let handle = world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 1.0));
        let applied = mps_cosmos::body_rcs::apply_rcs_torque(
            &mut world,
            handle,
            Vector::new(0.0, 0.0, 10.0),
            0.0,
        );
        assert!(!applied, "dt == 0 must refuse the impulse");
        let angvel = world.body_angvel(handle).expect("body exists");
        assert_eq!(angvel, Vector::ZERO);
    }
}
