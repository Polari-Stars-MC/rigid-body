//! Integration tests for the Ev2 contact-impulse ABI (`contact_impulse.rs`).
//!
//! Every test builds a real world with a fixed halfspace ground and dynamic
//! cuboid feet exactly like the Ev2 Python adapter does, then reads solver
//! impulses through the pair-filtered FFI after completed steps.

use mps_core::rapier::ContactPairImpulseReport;
use mps_core::rapier::compat::world_insert_dynamic_cuboids;
use mps_core::rapier::contact_impulse::world_get_contact_pair_impulses;
use mps_core::rapier::ffi::{
    Bool, ColliderHandleRaw, Quat, RigidBodyHandleRaw, Vec3, WorldHandle, pack_collider_handle,
    unpack_rigid_body_handle,
};
use mps_core::rapier::rigid_body::rigid_body_set_linvel;
use mps_core::rapier::world::{world_create, world_destroy, world_step};

/// One dynamic cuboid (center xyz + half extents xyz), matching the Ev2 ABI.
const CUBOID: [f64; 6] = [0.0, 0.0, 0.0, 0.225, 0.056_25, 0.112_5];

struct Fixture {
    world: *mut WorldHandle,
    foot_body: RigidBodyHandleRaw,
    foot_collider: ColliderHandleRaw,
    ground_collider: ColliderHandleRaw,
}

fn foot_collider(world: *mut WorldHandle, body: RigidBodyHandleRaw) -> ColliderHandleRaw {
    let body = unpack_rigid_body_handle(body);
    let (handle, _) = unsafe { (*world).inner.colliders.iter() }
        .find(|(_, collider)| collider.parent() == Some(body))
        .expect("dynamic cuboid must own a collider");
    pack_collider_handle(handle)
}

/// Build a world with a static halfspace ground and one dynamic cuboid body,
/// spawned `spawn_lift` above the ground like the Python backend.
fn fixture(spawn_lift: f64) -> Fixture {
    let world = world_create(Vec3 {
        x: 0.0,
        y: -9.8,
        z: 0.0,
    });
    assert!(!world.is_null());
    let ground_builder = mps_core::rapier::collider::collider_builder_create_halfspace(Vec3 {
        x: 0.0,
        y: 1.0,
        z: 0.0,
    });
    mps_core::rapier::collider::collider_builder_set_friction(ground_builder, 0.6);
    let ground_collider = mps_core::rapier::collider::collider_builder_build(ground_builder);
    let ground_handle = mps_core::rapier::collider::world_insert_collider(world, ground_collider);
    assert_ne!(ground_handle, 0, "ground collider handle must be live");

    let foot = world_insert_dynamic_cuboids(
        world,
        Vec3 {
            x: 0.0,
            y: CUBOID[4] + spawn_lift,
            z: 0.0,
        },
        Quat {
            i: 0.0,
            j: 0.0,
            k: 0.0,
            w: 1.0,
        },
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        CUBOID.as_ptr(),
        1,
        1000.0,
        0.6,
        0.0,
        mps_core::rapier::ffi::InteractionGroupsDesc {
            memberships: 0x2,
            filter: 0x1,
        },
        mps_core::rapier::ffi::InteractionGroupsDesc {
            memberships: 0x2,
            filter: 0x1,
        },
    );
    assert_ne!(foot, 0, "foot body must insert");
    Fixture {
        world,
        foot_body: foot,
        foot_collider: foot_collider(world, foot),
        ground_collider: ground_handle,
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        unsafe { world_destroy(self.world) };
    }
}

#[test]
fn pair_impulses_reject_null_world_and_outputs() {
    let world = world_create(Vec3 {
        x: 0.0,
        y: -9.8,
        z: 0.0,
    });
    assert!(!world.is_null());
    let mut report = ContactPairImpulseReport::default();
    unsafe {
        assert_eq!(
            world_get_contact_pair_impulses(std::ptr::null(), 1, 2, &mut report),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_NULL_POINTER
        );
        assert_eq!(
            world_get_contact_pair_impulses(world, 1, 2, std::ptr::null_mut()),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_NULL_POINTER
        );
        // Identical handles and zero handles are rejected as invalid arguments.
        assert_eq!(
            world_get_contact_pair_impulses(world, 1, 1, &mut report),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_INVALID_ARGUMENT
        );
        assert_eq!(
            world_get_contact_pair_impulses(world, 0, 2, &mut report),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_INVALID_ARGUMENT
        );
        // No completed step yet; handles 1/2 do not exist in a bare world, so
        // the stale-handle check fires first and reports NOT_FOUND.
        assert_eq!(
            world_get_contact_pair_impulses(world, 1, 2, &mut report),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_NOT_FOUND
        );
        world_destroy(world);
    }
}

#[test]
fn resting_cuboid_reports_positive_normal_and_masked_zero_tangent() {
    let fx = fixture(0.01);
    let world = fx.world;
    // Let the cuboid settle onto the halfspace; every step leaves the solver's
    // latest impulses readable through the pair query.
    for _ in 0..30 {
        world_step(world, 1.0 / 60.0);
    }
    let ground = fx.ground_collider;
    let mut report = ContactPairImpulseReport::default();
    unsafe {
        assert_eq!(
            world_get_contact_pair_impulses(world, fx.foot_collider, ground, &mut report),
            Bool::TRUE
        );
    }
    assert!(
        report.normal_impulse > 0.0,
        "resting contact needs compression"
    );
    assert!(report.contact_count >= 1);
    assert_eq!(report.step_index, 30);
    // Tangent impulses exist per contact, but a resting body has near-zero
    // tangential solver output; the world vector must stay tiny either way.
    let tangent_magnitude = (report.tangent_impulse_world.x.powi(2)
        + report.tangent_impulse_world.y.powi(2)
        + report.tangent_impulse_world.z.powi(2))
    .sqrt();
    assert!(
        tangent_magnitude < 1.0,
        "resting tangent impulse should be small, got {tangent_magnitude}"
    );
    // The normal direction is the accumulated impulse direction and must be
    // finite; for a flat Y-up halfspace it points along ±Y.
    assert!(
        report.normal_world.y.abs() > 0.9,
        "normal must be Y-aligned"
    );
}

#[test]
fn sliding_cuboid_reports_nonzero_tangent_impulse() {
    let fx = fixture(0.01);
    let world = fx.world;
    // Push the cuboid sideways while it is in contact, so friction acts.
    for _ in 0..4 {
        world_step(world, 1.0 / 60.0);
    }
    assert_eq!(
        rigid_body_set_linvel(
            world,
            fx.foot_body,
            Vec3 {
                x: 4.0,
                y: 0.0,
                z: 0.0,
            },
            Bool::TRUE,
        ),
        Bool::TRUE
    );
    for _ in 0..20 {
        world_step(world, 1.0 / 60.0);
    }
    let mut report = ContactPairImpulseReport::default();
    unsafe {
        assert_eq!(
            world_get_contact_pair_impulses(
                world,
                fx.foot_collider,
                fx.ground_collider,
                &mut report
            ),
            Bool::TRUE
        );
    }
    assert!(report.normal_impulse > 0.0);
    let tangent_magnitude = (report.tangent_impulse_world.x.powi(2)
        + report.tangent_impulse_world.y.powi(2)
        + report.tangent_impulse_world.z.powi(2))
    .sqrt();
    assert!(
        tangent_magnitude > 1.0e-4,
        "a sliding contact must accumulate tangent impulse, got {tangent_magnitude}"
    );
}

#[test]
fn airborne_cuboid_reports_valid_zero_impulses() {
    let fx = fixture(0.5);
    let world = fx.world;
    world_step(world, 1.0 / 60.0);
    let mut report = ContactPairImpulseReport::default();
    // An airborne body has no contact pair; the query must still answer for
    // live colliders with a valid zero report and never fabricate impulses.
    unsafe {
        assert_eq!(
            world_get_contact_pair_impulses(
                world,
                fx.foot_collider,
                fx.ground_collider,
                &mut report
            ),
            Bool::TRUE
        );
    }
    assert_eq!(report.normal_impulse, 0.0);
    assert_eq!(report.contact_count, 0);
    assert_eq!(report.tangent_impulse_world.x, 0.0);
    assert_eq!(report.tangent_impulse_world.y, 0.0);
    assert_eq!(report.tangent_impulse_world.z, 0.0);
}

#[test]
fn stale_handle_reports_not_found_without_fabrication() {
    let mut fx = fixture(0.01);
    let world = fx.world;
    world_step(world, 1.0 / 60.0);
    // A packed handle of u64::MAX can never exist (the packing adds one).
    let bogus: ColliderHandleRaw = u64::MAX;
    let mut report = ContactPairImpulseReport::default();
    unsafe {
        assert_eq!(
            world_get_contact_pair_impulses(world, bogus, fx.ground_collider, &mut report),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_NOT_FOUND
        );
        // The output buffer must be untouched on failure.
        assert_eq!(report.normal_impulse, 0.0);
        assert_eq!(report.step_index, 0);
    }
}
