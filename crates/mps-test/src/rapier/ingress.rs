#![cfg(test)]

//! Lock-free force/torque ingress tests.
//!
//! The point of the ingress is that a force write never takes the world gate, so
//! these tests care about three things: the queue is off until asked, queued
//! commands really are applied by the next step, and many concurrent writers all
//! land (with the full-ring and unknown-handle cases counted, not lost).

use mps_core::rapier::ffi::*;
use mps_core::rapier::ingress::*;
use mps_core::rapier::rigid_body::*;
use mps_core::rapier::world::*;

fn world() -> *mut WorldHandle {
    world_create(Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    })
}

fn insert_body(world: *mut WorldHandle) -> u64 {
    let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
    rigid_body_builder_set_additional_mass(builder, 1.0);
    let body = rigid_body_builder_build(builder);
    let handle = world_insert_rigid_body(world, body);
    assert_ne!(handle, 0);
    handle
}

fn stats(world: *mut WorldHandle) -> (u64, u64, u64, u64) {
    let mut queued = 0u64;
    let mut applied = 0u64;
    let mut dropped = 0u64;
    let mut rejected = 0u64;
    assert_eq!(
        world_ingress_stats(
            world,
            &mut queued,
            &mut applied,
            &mut dropped,
            &mut rejected,
        ),
        4
    );
    (queued, applied, dropped, rejected)
}

#[test]
fn ingress_is_off_by_default_so_forces_apply_immediately() {
    let world = world();
    let handle = insert_body(world);

    assert_eq!(
        rigid_body_add_force(
            world,
            handle,
            Vec3 {
                x: 0.0,
                y: 5.0,
                z: 0.0
            },
            Bool::TRUE
        ),
        Bool::TRUE
    );
    // Nothing was queued: the call went through the locked path.
    assert_eq!(stats(world), (0, 0, 0, 0));
    assert_eq!(world_ingress_pending(world), 0);
    world_step(world, 1.0 / 60.0);
    assert_eq!(stats(world), (0, 0, 0, 0));
    world_destroy(world);
}

#[test]
fn a_queued_force_is_applied_by_the_next_step() {
    let world = world();
    let handle = insert_body(world);
    assert_eq!(world_ingress_enable(world, 64), Bool::TRUE);

    assert_eq!(
        rigid_body_add_force(
            world,
            handle,
            Vec3 {
                x: 0.0,
                y: 120.0,
                z: 0.0
            },
            Bool::TRUE
        ),
        Bool::TRUE
    );
    let (queued, applied, _, _) = stats(world);
    assert_eq!(queued, 1);
    assert_eq!(
        applied, 0,
        "a queued force must not be applied before the step"
    );
    assert_eq!(world_ingress_pending(world), 1);

    world_step(world, 1.0 / 60.0);

    let (queued, applied, dropped, rejected) = stats(world);
    assert_eq!((queued, applied, dropped, rejected), (1, 1, 0, 0));
    assert_eq!(world_ingress_pending(world), 0);

    // The force reached the body: with gravity off, the only velocity is from it.
    let linvel = rigid_body_get_linvel(world, handle);
    assert!(
        linvel.y > 0.0,
        "queued force never reached the body: linvel.y = {}",
        linvel.y
    );
    world_destroy(world);
}

#[test]
fn a_queued_torque_is_applied_by_the_next_step() {
    let world = world();
    let handle = insert_body(world);
    assert_eq!(world_ingress_enable(world, 64), Bool::TRUE);
    assert_eq!(
        rigid_body_add_torque(
            world,
            handle,
            Vec3 {
                x: 0.0,
                y: 30.0,
                z: 0.0
            },
            Bool::TRUE
        ),
        Bool::TRUE
    );
    world_step(world, 1.0 / 60.0);
    let (queued, applied, _, rejected) = stats(world);
    assert_eq!((queued, applied, rejected), (1, 1, 0));
    world_destroy(world);
}

#[test]
fn a_full_ring_reports_capacity_and_recovers_after_a_step() {
    let world = world();
    let handle = insert_body(world);
    // Enabling rounds up to a power of two, so 2 slots stay 2.
    assert_eq!(world_ingress_enable(world, 2), Bool::TRUE);
    let force = Vec3 {
        x: 1.0,
        y: 0.0,
        z: 0.0,
    };
    assert_eq!(
        rigid_body_add_force(world, handle, force, Bool::TRUE),
        Bool::TRUE
    );
    assert_eq!(
        rigid_body_add_force(world, handle, force, Bool::TRUE),
        Bool::TRUE
    );
    assert_eq!(
        rigid_body_add_force(world, handle, force, Bool::TRUE),
        Bool::FALSE,
        "a full ring must reject instead of blocking"
    );
    let (_, _, dropped, _) = stats(world);
    assert_eq!(dropped, 1);

    world_step(world, 1.0 / 60.0);
    assert_eq!(
        rigid_body_add_force(world, handle, force, Bool::TRUE),
        Bool::TRUE
    );
    world_destroy(world);
}

#[test]
fn an_unknown_handle_is_counted_as_rejected() {
    let world = world();
    let handle = insert_body(world);
    assert_eq!(world_ingress_enable(world, 16), Bool::TRUE);
    // Handle validation happens at drain time: an unknown body is rejected there
    // rather than failing the call that queued the command.
    assert_eq!(
        rigid_body_add_force(
            world,
            999_999,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0
            },
            Bool::TRUE
        ),
        Bool::TRUE
    );
    world_step(world, 1.0 / 60.0);
    let (queued, applied, dropped, rejected) = stats(world);
    assert_eq!((queued, applied, dropped), (1, 0, 0));
    assert_eq!(rejected, 1);
    // The real body is untouched.
    let linvel = rigid_body_get_linvel(world, handle);
    assert_eq!(linvel.y, 0.0);
    world_destroy(world);
}

#[test]
fn concurrent_writers_never_wait_for_the_step() {
    let world = world();
    let handle = insert_body(world);
    assert_eq!(world_ingress_enable(world, 8192), Bool::TRUE);

    let addr = world as usize;
    let start = std::sync::Arc::new(std::sync::Barrier::new(5));
    let writers: Vec<_> = (0..4)
        .map(|_| {
            let start = std::sync::Arc::clone(&start);
            std::thread::spawn(move || {
                let world = addr as *mut WorldHandle;
                start.wait();
                let mut accepted = 0usize;
                for _ in 0..1_000 {
                    if rigid_body_add_force(
                        world,
                        handle,
                        Vec3 {
                            x: 0.0,
                            y: 0.001,
                            z: 0.0,
                        },
                        Bool::TRUE,
                    ) == Bool::TRUE
                    {
                        accepted += 1;
                    }
                }
                mps_core::rapier::error::last_error_clear();
                accepted
            })
        })
        .collect();

    start.wait();
    for _ in 0..100 {
        world_step(world, 1.0 / 60.0);
    }
    let accepted: usize = writers.into_iter().map(|w| w.join().unwrap()).sum();
    // A 8192-slot ring drained by 100 steps must take every write.
    assert_eq!(accepted, 4_000, "some force writes were rejected");
    world_step(world, 1.0 / 60.0);
    let (queued, applied, dropped, rejected) = stats(world);
    assert_eq!((queued, applied, dropped, rejected), (4_000, 4_000, 0, 0));
    assert_eq!(world_ingress_pending(world), 0);
    world_destroy(world);
}

#[test]
fn ingress_enable_rejects_an_impossible_capacity() {
    let world = world();
    assert_eq!(world_ingress_enable(world, 0), Bool::FALSE);
    assert_eq!(
        world_ingress_enable(world, MAX_INGRESS_SLOTS + 1),
        Bool::FALSE
    );
    // Disabling a world that never enabled the ring is a harmless no-op.
    assert_eq!(world_ingress_disable(world), Bool::TRUE);
    world_destroy(world);
}
