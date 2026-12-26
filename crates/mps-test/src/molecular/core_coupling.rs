#[cfg(test)]
mod tests {
    use mps_core::rapier::ffi::BodyStatus;
    use mps_core::rapier::{rigid_body, world};
    use mps_molecular::{BodyLink, MolecularSystem, MpsCoreBodies, Particle, Vec3};

    #[test]
    fn adapter_applies_a_reaction_to_the_rigid_body() {
        let world_handle = world::world_create(mps_core::rapier::ffi::Vec3::default());
        let builder = rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body::rigid_body_builder_set_additional_mass(builder, 1.0);
        let body = rigid_body::rigid_body_builder_build(builder);
        let handle = rigid_body::world_insert_rigid_body(world_handle, body);

        let particle = Particle::new(Vec3::new(1.0, 0.0, 0.0), Vec3::zero(), 1.0, 0.0, 0.0, 1.0)
            .expect("valid particle");
        let mut system = MolecularSystem::new(vec![particle]).expect("valid system");
        let link = BodyLink::new(0, handle as u64, Vec3::zero(), 1.0, 0.0).expect("valid link");
        let mut bodies = unsafe { MpsCoreBodies::new(world_handle) };

        system
            .step_coupled(0.01, &[link], &mut bodies)
            .expect("valid step");
        world::world_step(world_handle, 1.0 / 60.0);
        let velocity = rigid_body::rigid_body_get_linvel(world_handle, handle);
        assert!(velocity.x > 0.0);
        world::world_destroy(world_handle);
    }
}
