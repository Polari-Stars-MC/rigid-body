//! `body_slosh` integration: a slosh torque impulse changes one angular-velocity component.

#[cfg(test)]
mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig};
    use mps_formula::spaceflight::slosh_torque;
    use rapier3d::prelude::{RigidBodyHandle, Vector};

    fn insert_body(world: &mut CosmosWorld) -> RigidBodyHandle {
        world.insert_body(satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 1.0))
    }

    #[test]
    fn slosh_torque_impulse_spins_about_the_axis() {
        let mut world = CosmosWorld::new(CosmosWorldConfig::default());
        let body = insert_body(&mut world);
        let angle = 0.2;
        let mass = 2.0;
        let length = 1.5;
        let gravity = 9.81;
        let dt = 0.05;
        let torque = slosh_torque(mass, length, angle, gravity).expect("finite slosh torque");
        assert!(
            mps_cosmos::body_slosh::apply_slosh_torque(
                &mut world,
                body,
                mass,
                length,
                angle,
                gravity,
                Vector::new(0.0, 0.0, 1.0),
                dt,
            ),
            "a finite single-axis slosh impulse must be applied"
        );
        let av = world.body_angvel(body).expect("angvel");
        let expected = torque * dt;
        assert!(
            av.z != 0.0 && av.z.signum() == expected.signum(),
            "z angular velocity must be nonzero and share the sign of slosh_torque * dt, got {av:?}, expected sign of {expected}"
        );
    }

    #[test]
    fn zero_angle_leaves_angular_velocity_at_rest() {
        let mut world = CosmosWorld::new(CosmosWorldConfig::default());
        let body = insert_body(&mut world);
        assert!(mps_cosmos::body_slosh::apply_slosh_torque(
            &mut world,
            body,
            2.0,
            1.5,
            0.0,
            9.81,
            Vector::new(0.0, 0.0, 1.0),
            0.05,
        ));
        let av = world.body_angvel(body).expect("angvel");
        assert_eq!(
            av,
            Vector::ZERO,
            "angle 0 must leave angular velocity at rest"
        );
    }
}
