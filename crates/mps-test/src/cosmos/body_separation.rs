//! Stage separation applied to two satellites already in a cosmos world.
//!
//! The impulse is split by the formula layer and written back as linear
//! velocity. Neither satellite is spawned by the separation call, and neither
//! mass changes.

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig};
    use rapier3d::prelude::Vector;

    const TOLERANCE: f64 = 1.0e-9;

    #[test]
    fn separation_adds_opposite_velocities_and_keeps_both_masses() {
        let mut world = CosmosWorld::new(CosmosWorldConfig::default());
        let upper = world.insert_body(satellite_builder(500.0, Vector::ZERO, Vector::ZERO, 1.0));
        let lower = world.insert_body(satellite_builder(250.0, Vector::ZERO, Vector::ZERO, 1.0));

        let applied = mps_cosmos::body_separation::apply_separation(
            &mut world,
            upper,
            lower,
            1000.0,
            Vector::new(0.0, 2.0, 0.0),
        );
        assert!(applied, "finite impulse on two live bodies must be written");

        let upper_velocity = world.body_linvel(upper).expect("upper still exists");
        let lower_velocity = world.body_linvel(lower).expect("lower still exists");
        assert!((upper_velocity.x).abs() < TOLERANCE);
        assert!((upper_velocity.y - 2.0).abs() < TOLERANCE);
        assert!((upper_velocity.z).abs() < TOLERANCE);
        assert!((lower_velocity.x).abs() < TOLERANCE);
        assert!((lower_velocity.y - (-4.0)).abs() < TOLERANCE);
        assert!((lower_velocity.z).abs() < TOLERANCE);

        let upper_mass = world.body_mass(upper).expect("upper mass");
        let lower_mass = world.body_mass(lower).expect("lower mass");
        assert!((upper_mass - 500.0).abs() < TOLERANCE);
        assert!((lower_mass - 250.0).abs() < TOLERANCE);
    }
}
