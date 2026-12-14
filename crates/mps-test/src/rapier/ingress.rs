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

fn assert_wake_up_parity(add: extern "C" fn(*mut WorldHandle, u64, Vec3, Bool) -> Bool) {
    let sleeping_after_step = |queued: bool, wake_up: Bool| {
        let world = world();
        let handle = insert_body(world);
        // Process insertion before putting the body to sleep.
        world_step(world, 1.0 / 60.0);
        assert_eq!(rigid_body_sleep(world, handle), Bool::TRUE);
        assert_eq!(rigid_body_is_sleeping(world, handle), Bool::TRUE);
        if queued {
            assert_eq!(world_ingress_enable(world, 64), Bool::TRUE);
        }
        let value = Vec3 {
            x: 0.0,
            y: 30.0,
            z: 0.0,
        };
        assert_eq!(add(world, handle, value, wake_up), Bool::TRUE);
        let count = u64::from(queued);
        assert_eq!(stats(world), (count, 0, 0, 0));
        assert_eq!(world_ingress_pending(world), u32::from(queued));
        world_step(world, 1.0 / 60.0);
        assert_eq!(stats(world), (count, count, 0, 0));
        assert_eq!(world_ingress_pending(world), 0);
        let sleeping = rigid_body_is_sleeping(world, handle);
        world_destroy(world);
        sleeping
    };

    let states = |queued| [Bool::FALSE, Bool::TRUE].map(|wake| sleeping_after_step(queued, wake));
    let direct = states(false);
    assert_eq!(direct, [Bool::TRUE, Bool::FALSE]);
    assert_eq!(states(true), direct, "sleeping for wake_up = [false, true]");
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

    assert_wake_up_parity(rigid_body_add_force);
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

    assert_wake_up_parity(rigid_body_add_torque);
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
    // A null world is a null pointer, not an invalid argument: both control
    // entries used to report ERR_INVALID_ARGUMENT here and hid the distinction.
    use mps_core::rapier::error::{ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, last_error_code};
    assert_eq!(world_ingress_enable(std::ptr::null_mut(), 16), Bool::FALSE);
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
    assert_eq!(world_ingress_disable(std::ptr::null_mut()), Bool::FALSE);
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
    // A non-null pointer that is not a live `world_create` handle keeps the
    // accessor's own code.
    assert_eq!(
        world_ingress_enable(0x1000 as *mut WorldHandle, 16),
        Bool::FALSE
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    // Disabling a world that never enabled the ring is a harmless no-op.
    assert_eq!(world_ingress_disable(world), Bool::TRUE);
    world_destroy(world);
}

// ── The publication, driven by hand ──────────────────────────────────────────
//
// A producer that straddles a re-enable is a producer holding the publication
// from before it. `push` reads that publication as one word, so the test can
// perform the read itself, re-enable, and then push - the exact interval the
// scheduler would otherwise have to hit on its own. The queue is driven here
// without a world, because the interleaving is a property of the ring.
//
// The two command kinds are `pub(crate)` in `mps-core` (they are not part of the
// C header), so they are spelled out here.
const FORCE: u64 = 0;
const TORQUE: u64 = 1;

/// The slot count is published *with* the buffer, so a reader cannot pair a
/// retired count with the new, smaller buffer.
#[test]
fn a_publication_keeps_the_slot_count_of_its_own_buffer() {
    let ingress = CommandIngress::new();
    assert!(ingress.enable(4096));
    let retired = ingress.published();
    assert_eq!(retired.capacity(), 4096);
    assert_eq!(retired.words(), 4096 * 9);

    // A shrink is the direction a torn read gets wrong: the retired count is
    // wider than the new buffer, so it indexes memory the buffer does not own.
    assert!(ingress.enable(1));
    let live = ingress.published();
    assert_eq!(live.capacity(), 1);
    assert_eq!(live.words(), 9);
    assert_ne!(retired.slots_ptr(), live.slots_ptr());
    assert_eq!(live.slot_offset(1), 0, "one slot wraps at once");
    assert_eq!(
        live.with_capacity(retired.capacity()).slot_offset(1),
        live.words(),
        "the retired count puts ticket 1 one word past the live buffer"
    );

    // Both commands go through the retired publication, so neither indexes the
    // live buffer, and both still round-trip.
    for value in [1.0, 2.0] {
        assert!(
            ingress.push_into(retired, FORCE, 7, [value, 0.0, 0.0], [0.0; 3]),
            "the retired publication is not full"
        );
    }
    let mut seen = Vec::new();
    ingress.drain_into(retired, |kind, handle, a| {
        assert_eq!((kind, handle), (FORCE, 7));
        seen.push(a[0]);
        true
    });
    assert_eq!(
        seen,
        vec![1.0, 2.0],
        "the payload survives the interleaving"
    );

    // The tickets moved in step with those writes, so the live ring is still
    // usable afterwards and the counters are back at zero.
    assert_eq!(ingress.pending(), 0);
    assert_eq!(
        ingress.push(FORCE, 7, [3.0, 0.0, 0.0], [0.0; 3]),
        Some(true)
    );
    let mut live_seen = Vec::new();
    ingress.drain(|_, _, a| {
        live_seen.push(a[0]);
        true
    });
    assert_eq!(live_seen, vec![3.0]);
    assert_eq!(ingress.stats().0, 3);
    assert_eq!(ingress.pending(), 0);
}

/// Disabling clears only the enable bit: the publication still names its buffer,
/// so commands queued before the call are handed over by the next drain.
#[test]
fn a_disabled_ring_still_hands_over_what_was_queued() {
    let ingress = CommandIngress::new();
    assert!(ingress.enable(8));
    assert_eq!(
        ingress.push(TORQUE, 3, [4.0, 0.0, 0.0], [0.0; 3]),
        Some(true)
    );
    ingress.disable();
    let published = ingress.published();
    assert!(
        published.is_allocated(),
        "the buffer is retained, not dropped"
    );
    assert!(!published.is_enabled());
    assert_eq!(published.capacity(), 8, "the count survives the disable");
    assert_eq!(
        ingress.push(FORCE, 3, [0.0; 3], [0.0; 3]),
        None,
        "a disabled ring takes no new command"
    );
    let mut applied = 0;
    ingress.drain(|kind, handle, _| {
        assert_eq!((kind, handle), (TORQUE, 3));
        applied += 1;
        true
    });
    assert_eq!(applied, 1);
    assert_eq!(ingress.pending(), 0);
}

fn retry_full_ring(stop: &std::sync::atomic::AtomicBool, mut push: impl FnMut() -> Option<bool>) {
    while !stop.load(std::sync::atomic::Ordering::Relaxed) && push() == Some(false) {
        std::hint::spin_loop();
    }
}

/// The threaded twin: real producers beside real resizes. Only statistical -
/// the scheduler decides whether a producer actually straddles a publish, and
/// `a_publication_keeps_the_slot_count_of_its_own_buffer` is the proof for that
/// interval. What this adds is the ring under load: nothing may be corrupted or
/// rejected while the capacity changes.
#[test]
fn resizing_while_writers_run_keeps_the_ring_consistent() {
    // Retry the first full ring, then request stop on the second attempt.
    // Fail immediately if the writer tries a third time.
    let simulated_stop = std::sync::atomic::AtomicBool::new(false);
    let push_attempts = std::cell::Cell::new(0);
    retry_full_ring(&simulated_stop, || {
        let attempt = push_attempts.get() + 1;
        push_attempts.set(attempt);
        match attempt {
            1 => Some(false),
            2 => {
                simulated_stop.store(true, std::sync::atomic::Ordering::Relaxed);
                Some(false)
            }
            _ => panic!("full-ring retry continued after stop was requested"),
        }
    });
    assert_eq!(push_attempts.get(), 2);

    let ingress = std::sync::Arc::new(CommandIngress::new());
    let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    assert!(ingress.enable(1024));

    let start = std::sync::Arc::new(std::sync::Barrier::new(5));
    let writers: Vec<_> = (0..4)
        .map(|_| {
            let start = std::sync::Arc::clone(&start);
            let ingress = std::sync::Arc::clone(&ingress);
            let stop = std::sync::Arc::clone(&stop);
            std::thread::spawn(move || {
                start.wait();
                // A full ring is retried rather than dropped, so no writer is
                // lost to the fills the main thread does not drain.
                for _ in 0..100_000 {
                    if stop.load(std::sync::atomic::Ordering::Relaxed) {
                        break;
                    }
                    retry_full_ring(&stop, || ingress.push(FORCE, 7, [1.0, 0.0, 0.0], [0.0; 3]));
                }
            })
        })
        .collect();

    start.wait();
    // Every resize is surrounded by a wait for queued work, so the loop cannot
    // outrun the writers and finish while nothing is in flight.
    let wait_for_work = |ingress: &CommandIngress| {
        for _ in 0..10_000_000 {
            if ingress.pending() > 0 {
                return;
            }
            std::hint::spin_loop();
        }
        panic!("no writer made progress");
    };
    wait_for_work(&ingress);
    for capacity in [4096, 1024, 8192, 1024] {
        assert!(ingress.enable(capacity));
        wait_for_work(&ingress);
    }
    stop.store(true, std::sync::atomic::Ordering::Relaxed);
    for writer in writers {
        writer.join().unwrap();
    }

    // Whatever is still pending is drained from whichever publication is live
    // now; a resize retires commands that were still in flight, so the drained
    // count is only bounded.
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    while ingress.pending() > 0 && std::time::Instant::now() < deadline {
        ingress.drain(|_, _, _| true);
        std::thread::yield_now();
    }
    let (_, applied, _, rejected) = ingress.stats();
    assert_eq!(ingress.pending(), 0, "the drain deadline expired");
    assert_eq!(rejected, 0);
    assert!(applied > 0, "nothing was drained at all");
}
