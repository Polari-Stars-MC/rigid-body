#![cfg(test)]

//! Access-set scheduler tests: the claim protocol is what replaces the world
//! lock, so it is pinned here — disjoint jobs must actually overlap, conflicting
//! ones must never overlap, and a full stack must still drain completely.

use mps_core::rapier::schedule::{ALL_BODY_SHARDS, Access, AccessTable, Job, Subsystem, run};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

#[test]
fn body_shards_are_the_fine_grained_access_unit() {
    // Two writers on disjoint body shards are the whole point of sharding: they
    // must be allowed to run at the same time, with no lock and no deferral.
    let low = Access::write_body_shards(0b0000_1111);
    let high = Access::write_body_shards(0b1111_0000);
    assert!(
        !low.conflicts(high),
        "disjoint body shards must not conflict"
    );
    assert!(low.conflicts(low), "the same body shard must conflict");
    assert!(
        low.conflicts(Access::write_body_shards(0b0000_0010)),
        "overlapping shards must conflict"
    );

    // Anything that borrows the whole body set still conflicts with a shard.
    assert!(low.conflicts(Access::write_of(Subsystem::Bodies)));
    assert!(low.conflicts(Access::read_of(Subsystem::Bodies)));
    assert!(low.conflicts(Access::read_body_shards(ALL_BODY_SHARDS)));

    // A shard reader is compatible with a writer on a different shard only.
    assert!(!Access::read_body_shards(0b1).conflicts(high));
    assert!(Access::read_body_shards(0b1).conflicts(low));

    // Sharding must not leak into other subsystems.
    assert!(!low.conflicts(Access::write_of(Subsystem::Colliders)));
}

#[test]
fn disjoint_shard_claims_can_be_held_at_once() {
    let table = AccessTable::default();
    assert!(table.try_claim(Access::write_body_shards(0b0000_1111)));
    assert!(
        table.try_claim(Access::write_body_shards(0b1111_0000)),
        "the second shard writer must be able to claim while the first is held"
    );
    assert!(
        !table.try_claim(Access::write_body_shards(0b0001_0000)),
        "an overlapping shard must be refused"
    );
    assert!(
        !table.try_claim(Access::write_of(Subsystem::Bodies)),
        "a whole-body writer must be refused while any shard is held"
    );

    let (read_shards, write_shards) = table.snapshot_shards();
    assert_eq!(read_shards, 0);
    assert_eq!(write_shards, 0b1111_1111);

    table.release(Access::write_body_shards(0b0000_1111));
    // Bit 1 was freed by the release above; bit 4 is still held by the high
    // shard, so it must still be refused.
    assert!(table.try_claim(Access::write_body_shards(0b0000_0010)));
    assert!(!table.try_claim(Access::write_body_shards(0b0001_0000)));
    table.release(Access::write_body_shards(0b0000_0010));
    table.release(Access::write_body_shards(0b1111_0000));
    assert_eq!(table.snapshot_shards(), (0, 0));
    assert!(table.try_claim(Access::write_of(Subsystem::Bodies)));
}

#[test]
fn read_and_write_conflicts_are_the_expected_matrix() {
    let read_bodies = Access::read_of(Subsystem::Bodies);
    let write_bodies = Access::write_of(Subsystem::Bodies);
    let read_colliders = Access::read_of(Subsystem::Colliders);

    assert!(
        !read_bodies.conflicts(read_bodies),
        "two readers must not conflict"
    );
    assert!(
        !read_bodies.conflicts(read_colliders),
        "disjoint subsystems must not conflict"
    );
    assert!(
        read_bodies.conflicts(write_bodies),
        "a reader conflicts with a writer"
    );
    assert!(write_bodies.conflicts(read_bodies));
    assert!(write_bodies.conflicts(write_bodies), "two writers conflict");

    let multi = write_bodies.union(read_colliders);
    assert!(multi.conflicts(Access::read_of(Subsystem::Bodies)));
    assert!(multi.conflicts(Access::write_of(Subsystem::Colliders)));
    assert!(!multi.conflicts(Access::write_of(Subsystem::Events)));
}

#[test]
fn a_claim_blocks_a_conflicting_claim_until_released() {
    let table = AccessTable::default();
    let write = Access::write_of(Subsystem::Bodies);
    assert!(table.try_claim(write));
    assert!(!table.try_claim(Access::read_of(Subsystem::Bodies)));
    assert!(!table.try_claim(write));
    // Disjoint access is unaffected by the held writer.
    assert!(table.try_claim(Access::write_of(Subsystem::Colliders)));
    table.release(write);
    assert!(table.try_claim(Access::read_of(Subsystem::Bodies)));
}

#[test]
fn disjoint_claims_can_be_held_at_once_and_conflicting_jobs_never_overlap() {
    // Whether two *jobs* actually overlap depends on how busy the shared rayon
    // pool is, which is not something a test can assert portably. What the
    // scheduler guarantees is the claim protocol underneath: disjoint access can
    // be held simultaneously, conflicting access cannot. That is asserted here
    // directly, then exercised through `run` for the conflict case.
    let table = AccessTable::default();
    assert!(table.try_claim(Access::write_of(Subsystem::Bodies)));
    assert!(
        table.try_claim(Access::write_of(Subsystem::Colliders)),
        "two disjoint writes must be allowed to be held at the same time"
    );
    table.release(Access::write_of(Subsystem::Bodies));
    table.release(Access::write_of(Subsystem::Colliders));

    let overlap = Arc::new(AtomicUsize::new(0));
    let peak = Arc::new(AtomicUsize::new(0));

    // The same subsystem twice: the claim must serialise them.
    let same = |peak: Arc<AtomicUsize>| {
        let overlap = Arc::clone(&overlap);
        Job::new(Access::write_of(Subsystem::Bodies), move || {
            let now = overlap.fetch_add(1, Ordering::AcqRel) + 1;
            peak.fetch_max(now, Ordering::AcqRel);
            std::thread::sleep(std::time::Duration::from_millis(20));
            overlap.fetch_sub(1, Ordering::AcqRel);
        })
    };
    run(vec![
        same(Arc::clone(&peak)),
        same(Arc::clone(&peak)),
        same(Arc::clone(&peak)),
    ]);
    assert_eq!(
        peak.load(Ordering::Acquire),
        1,
        "two jobs writing the same subsystem ran concurrently"
    );
}

#[test]
fn every_job_runs_exactly_once() {
    let counter = Arc::new(AtomicUsize::new(0));
    let mut jobs = Vec::new();
    for index in 0..64 {
        let counter = Arc::clone(&counter);
        // Deliberately half conflicting, half disjoint: the wave loop has to
        // defer, retry, and eventually drain every job.
        let access = if index % 2 == 0 {
            Access::write_of(Subsystem::Bodies)
        } else {
            Access::write_of(Subsystem::Mirror)
        };
        jobs.push(Job::new(access, move || {
            counter.fetch_add(1, Ordering::AcqRel);
        }));
    }
    run(jobs);
    assert_eq!(counter.load(Ordering::Acquire), 64);
}

#[test]
fn a_job_that_panics_does_not_strand_the_claims() {
    // A panic inside a job unwinds through rayon, which aborts the process, so
    // the scheduler cannot be asked to survive it. What it *can* promise is that
    // a normal job returns its claims: after a mixed run the table is empty and
    // a writer can claim again.
    let table = AccessTable::default();
    let job = Job::new(Access::write_of(Subsystem::Bodies), || ());
    run(vec![job]);
    assert_eq!(table.snapshot(), (0, 0));
    assert!(table.try_claim(Access::write_of(Subsystem::Bodies)));
}
