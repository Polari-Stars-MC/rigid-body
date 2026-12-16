//! `mps_cosmos::bodies` tests -- migrated from `crates/mps-cosmos/src/bodies.rs`.

#[cfg(test)]
use mps_cosmos::bodies::{CosmosRigidBodyBuilder, fixed_body_builder, satellite_builder};
#[cfg(test)]
use rapier3d::prelude::{ColliderSet, Vector};

#[test]
fn satellite_builder_sets_mass_and_kinematics() {
    let builder = satellite_builder(
        1000.0,
        Vector::new(7e6, 0.0, 0.0),
        Vector::new(0.0, 7800.0, 0.0),
        1.0,
    );
    let mut body = builder.build();
    // build() only stashes additional_mass_properties into additional_local_mprops,
    // it does not fold them into local_mprops; RigidBody::mass() reads local_mprops.inv_mass.
    // So mass() cannot see 1000.0 until the first step (or an explicit recompute).
    // Recompute explicitly here to verify the builder setting really reaches the mass properties.
    body.recompute_mass_properties_from_colliders(&ColliderSet::new());
    assert!((body.mass() - 1000.0).abs() < 1e-6);
    assert!((body.translation().x - 7e6).abs() < 1e-6);
    assert!((body.linvel().y - 7800.0).abs() < 1e-6);
    assert!(body.is_dynamic());
}

#[test]
fn fixed_builder_is_not_dynamic() {
    let body = fixed_body_builder(Vector::new(1.0, 2.0, 3.0)).build();
    assert!(body.is_fixed());
}

#[test]
fn handle_shells_are_much_smaller_than_the_real_objects() {
    let (world_shell, builder_shell) = mps_cosmos::ffi::cosmos_handle_shell_bytes();
    let (world_shell_align, builder_shell_align) = mps_cosmos::ffi::cosmos_handle_shell_alignment();
    let world_real = std::mem::size_of::<mps_cosmos::world::CosmosWorld>();
    let builder_real = std::mem::size_of::<CosmosRigidBodyBuilder>();
    let world_real_align = std::mem::align_of::<mps_cosmos::world::CosmosWorld>();
    let builder_real_align = std::mem::align_of::<CosmosRigidBodyBuilder>();
    eprintln!(
        "handle shells: world={world_shell} bytes/{world_shell_align}-byte aligned, \
         builder={builder_shell} bytes/{builder_shell_align}-byte aligned; \
         real objects: world={world_real} bytes/{world_real_align}-byte aligned, \
         builder={builder_real} bytes/{builder_real_align}-byte aligned"
    );
    assert!(
        world_shell * 8 < world_real,
        "world handle shell ({world_shell} bytes) must be far smaller than the real world ({world_real} bytes)"
    );
    assert!(
        builder_shell * 8 < builder_real,
        "builder handle shell ({builder_shell} bytes) must be far smaller than the real builder ({builder_real} bytes)"
    );
    assert!(
        world_shell_align >= world_real_align,
        "world handle shell alignment ({world_shell_align}) must cover the real world alignment ({world_real_align})"
    );
    assert!(
        builder_shell_align >= builder_real_align,
        "builder handle shell alignment ({builder_shell_align}) must cover the real builder alignment ({builder_real_align})"
    );
}

#[test]
fn builder_accessors_are_unchanged() {
    let mut builder =
        CosmosRigidBodyBuilder::new(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
    builder.as_inner_mut().linear_damping = 0.125;
    assert_eq!(builder.as_inner().linear_damping, 0.125);
    let inner = builder.into_inner();
    assert_eq!(inner.linear_damping, 0.125);
    assert!(inner.build().is_dynamic());
}

/// Replays the full Java `SpaceWorld.step` call chain: create world -> insert star (fixed) + planet (satellite) -> advance -> read back.
/// Any step that returns 0/null becomes visible here (especially an internal panic in `satellite_builder` swallowed by ffi_guard).
#[test]
fn cosmos_gravity_source_insert_and_readback_end_to_end() {
    #[cfg(test)]
    use mps_cosmos::ffi::{
        cosmos_body_linvel_out, cosmos_body_translation_out, cosmos_fixed_body_builder,
        cosmos_satellite_builder, cosmos_world_create, cosmos_world_insert_body_as_gravity_source,
        cosmos_world_step,
    };
    use mps_formula::ffi::Vec3;

    let world = cosmos_world_create(0.01, 4, 1, 1, 1, 1.0e6);
    assert!(!world.is_null(), "cosmos_world_create returned null");

    let sun_builder = cosmos_fixed_body_builder(0.0, 0.0, 0.0);
    assert!(!sun_builder.is_null(), "fixed_body_builder returned null");
    let sun = cosmos_world_insert_body_as_gravity_source(world, sun_builder, 1.99e30);
    assert_ne!(sun, 0, "star insertion failed (returned 0)");

    let earth_builder = cosmos_satellite_builder(
        5.97e24,
        1.53e10,
        1.0876018e7,
        -1.47e11,
        30185.0,
        1.90,
        2951.0,
        6.371e6,
    );
    assert!(
        !earth_builder.is_null(),
        "satellite_builder returned null (internal panic)"
    );
    let earth = cosmos_world_insert_body_as_gravity_source(world, earth_builder, 5.97e24);
    assert_ne!(earth, 0, "planet insertion failed (returned 0)");

    let mut out = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    let rc = cosmos_body_translation_out(world, earth, &mut out as *mut Vec3);
    assert_eq!(rc, 1, "read-back right after insertion failed");
    let start = (out.x, out.y, out.z);

    for _ in 0..2000 {
        cosmos_world_step(world, 0.01);
    }

    let rc = cosmos_body_translation_out(world, earth, &mut out as *mut Vec3);
    assert_eq!(rc, 1, "read-back after step failed");
    let mut vel = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    let rc_vel = cosmos_body_linvel_out(world, earth, &mut vel as *mut Vec3);
    assert_eq!(rc_vel, 1, "linear-velocity read-back after step failed");

    println!(
        "start=({:.3e},{:.3e},{:.3e}) now=({:.3e},{:.3e},{:.3e}) v=({:.3e},{:.3e},{:.3e})",
        start.0, start.1, start.2, out.x, out.y, out.z, vel.x, vel.y, vel.z
    );
    assert!(
        (out.x, out.y, out.z) != start,
        "position unchanged: the orbit did not advance"
    );

    // 20 seconds: solar gravity a = G*M_sun/r^2 ~ 6.08e-3 m/s^2 -> |dv| ~ 0.12 m/s.
    // If the star were a "fixed body whose gm is overwritten with 0 inside refresh", dv would be 0 here.
    let dv = ((vel.x - 30185.0).powi(2) + (vel.y - 1.90).powi(2) + (vel.z - 2951.0).powi(2)).sqrt();
    println!("Δv(20s) = {:.5} m/s", dv);
    assert!(
        dv > 0.05,
        "almost no velocity change within 20 seconds (dv={dv}): solar gravity did not take effect"
    );
}
