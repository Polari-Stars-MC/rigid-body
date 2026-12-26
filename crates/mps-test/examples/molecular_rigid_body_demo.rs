use mps_core::rapier::ffi::{BodyStatus, Vec3 as CoreVec3};
use mps_core::rapier::{rigid_body, world};
use mps_molecular::{BodyLink, MolecularSystem, MpsCoreBodies, Particle, Vec3};

fn main() {
    let world = world::world_create(CoreVec3::default());
    let builder = rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body::rigid_body_builder_set_additional_mass(builder, 1.0);
    let body = rigid_body::rigid_body_builder_build(builder);
    let handle = rigid_body::world_insert_rigid_body(world, body);

    let particle = Particle::new(Vec3::new(1.0, 0.0, 0.0), Vec3::zero(), 1.0, 0.0, 0.0, 1.0)
        .expect("valid particle");
    let mut system = MolecularSystem::new(vec![particle]).expect("valid system");
    let link = BodyLink::new(0, handle as u64, Vec3::zero(), 1.0, 0.0).expect("valid link");
    let mut bodies = unsafe { MpsCoreBodies::new(world) };

    for _ in 0..100 {
        system
            .step_coupled(0.001, &[link], &mut bodies)
            .expect("valid molecular step");
        world::world_step(world, 0.001);
    }
    let velocity = rigid_body::rigid_body_get_linvel(world, handle);
    let position = rigid_body::rigid_body_get_translation(world, handle);
    println!(
        "particle x={:.4} vx={:.4} body x={:.4} vx={:.4}",
        system.particles[0].position.x, system.particles[0].velocity.x, position.x, velocity.x
    );
    world::world_destroy(world);
}
