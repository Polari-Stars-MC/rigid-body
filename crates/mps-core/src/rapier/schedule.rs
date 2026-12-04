//! Declarative access-set scheduler for one world's per-frame work.
//!
//! # Why a scheduler instead of a lock
//!
//! The world used to be protected by one `RwLock`: `world_step` took it
//! exclusively for a whole frame, so every other entry point — including writes
//! to a single body — waited for the step. That is a lock over *time*, and its
//! cost is the whole step, not the work being done.
//!
//! This module replaces that with a lock over *data*: every job declares which
//! subsystems it reads and writes, and two jobs run concurrently only when their
//! declarations are disjoint. Two writers are therefore allowed to proceed
//! together when they touch different subsystems (or, later, different body
//! shards), without any mutual exclusion at the call site. The mutual exclusion
//! does not disappear — it moves from a lock into the access check.
//!
//! # Execution model: a stack, drained in waves
//!
//! Jobs are pushed onto a stack (LIFO, so the most recently discovered work runs
//! first and stays hot in cache). A wave pops the stack, starts every job whose
//! access set is free, and defers the rest. A wave is a barrier: the deferred
//! jobs are retried once the started ones have finished. The wave loop ends when
//! a wave makes no progress, at which point the remaining jobs run serially —
//! safe by construction, because the previous barrier proved that nothing else
//! is running.
//!
//! Waves rather than a dependency graph keep the structure deterministic: jobs
//! only ever run concurrently when their accesses are disjoint, so their results
//! cannot depend on scheduling order. Anything that *is* order dependent must
//! stay inside a single job.
//!
//! # Cost
//!
//! One `Box` per job (a few dozen per frame) and two `AtomicU64` masks for the
//! whole world. The masks are the only contention point, and only writers set
//! bits, so the common case (a handful of parallel phases) is a pair of
//! uncontended CAS operations per job.

use std::sync::atomic::{AtomicU64, Ordering};

/// A part of the world that a job can read or write.
///
/// The set is deliberately coarse: it is sized to what can actually be borrowed
/// disjointly today. Per-body sharding (the next step) refines
/// [`Subsystem::Bodies`] into `Bodies + shard index`, which is why the scheduler
/// speaks in bit indices rather than in types.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Subsystem {
    Bodies = 0,
    Colliders = 1,
    Joints = 2,
    Islands = 3,
    BroadPhase = 4,
    NarrowPhase = 5,
    Pipeline = 6,
    CcdSolver = 7,
    Events = 8,
    ForceRegistry = 9,
    Fluids = 10,
    Granular = 11,
    SoftBodies = 12,
    SpatialIndex = 13,
    SharedArena = 14,
    Mirror = 15,
    Recording = 16,
}

/// Number of bits [`Access`] can hold. Raising it past 64 means widening the
/// masks; the type is `u64` on purpose so a claim is one CAS.
pub const SUBSYSTEM_COUNT: usize = 17;

/// A set of subsystems read and written by one job.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Access {
    read: u64,
    write: u64,
    /// Body shards this job touches. Only meaningful together with the
    /// [`Subsystem::Bodies`] bit; [`ALL_BODY_SHARDS`] means "every body", which is
    /// the conservative default for anything that borrows the whole set.
    shards: u64,
}

/// Shard mask meaning "all bodies". A job that does not narrow itself to a shard
/// range conflicts with every other body job.
pub const ALL_BODY_SHARDS: u64 = u64::MAX;

impl Access {
    /// A job that touches nothing (ordering only).
    pub const NONE: Access = Access {
        read: 0,
        write: 0,
        shards: 0,
    };

    const fn bit(subsystem: Subsystem) -> u64 {
        1u64 << (subsystem as u32)
    }

    const fn body_bit() -> u64 {
        1u64 << (Subsystem::Bodies as u32)
    }

    /// Normalize a shard mask: zero means "everything", never "nothing".
    const fn shard_mask(shards: u64) -> u64 {
        if shards == 0 { ALL_BODY_SHARDS } else { shards }
    }

    /// Shared access to one subsystem.
    pub const fn read_of(subsystem: Subsystem) -> Self {
        Self {
            read: Self::bit(subsystem),
            write: 0,
            shards: ALL_BODY_SHARDS,
        }
    }

    /// Exclusive access to one subsystem.
    pub const fn write_of(subsystem: Subsystem) -> Self {
        Self {
            read: 0,
            write: Self::bit(subsystem),
            shards: ALL_BODY_SHARDS,
        }
    }

    /// Exclusive access that also reads the same subsystem.
    pub const fn read_write_of(subsystem: Subsystem) -> Self {
        Self {
            read: Self::bit(subsystem),
            write: Self::bit(subsystem),
            shards: ALL_BODY_SHARDS,
        }
    }

    /// Shared access to a slice of the body arena.
    pub const fn read_body_shards(shards: u64) -> Self {
        Self {
            read: Self::body_bit(),
            write: 0,
            shards: Self::shard_mask(shards),
        }
    }

    /// Exclusive access to a slice of the body arena.
    ///
    /// Two jobs that write disjoint shard sets do not conflict, which is what
    /// makes per-body parallel writes possible without any lock: the exclusion is
    /// expressed as "these two shard sets are disjoint" instead of "someone holds
    /// the world".
    pub const fn write_body_shards(shards: u64) -> Self {
        Self {
            read: 0,
            write: Self::body_bit(),
            shards: Self::shard_mask(shards),
        }
    }

    /// Combine two access sets.
    ///
    /// Shard masks are unioned: a job claiming shards `a` and `b` owns both, and
    /// an `ALL_BODY_SHARDS` side keeps the pair conflicting with everything.
    pub const fn union(self, other: Self) -> Self {
        Self {
            read: self.read | other.read,
            write: self.write | other.write,
            shards: self.shards | other.shards,
        }
    }

    /// Whether the two sets cannot run at the same time.
    ///
    /// Two readers never conflict; a writer conflicts with every other access to
    /// the same subsystem, including another writer. The one refinement: two
    /// accesses that touch bodies only, each narrowed to a non-empty shard range,
    /// do not conflict when those ranges are disjoint.
    pub const fn conflicts(self, other: Self) -> bool {
        let body = Self::body_bit();
        let intersects = (self.write & (other.read | other.write)) & !body != 0
            || (other.write & (self.read | self.write)) & !body != 0;
        if intersects {
            return true;
        }
        let bodies_touch = ((self.write & (other.read | other.write))
            | (other.write & (self.read | self.write)))
            & body
            != 0;
        if !bodies_touch {
            return false;
        }
        Self::shard_mask(self.shards) & Self::shard_mask(other.shards) != 0
    }

    const fn read_bits(self) -> u64 {
        self.read
    }

    const fn write_bits(self) -> u64 {
        self.write
    }

    const fn shard_bits(self) -> u64 {
        Self::shard_mask(self.shards)
    }
}

/// The set of accesses currently held by running jobs.
///
/// Four words: subsystem bits for plain access, and shard masks for the body
/// arena. A body claim subscribes its shard mask instead of a single bit, so a
/// claim conflicts exactly when the masks intersect — the property that lets
/// per-body parallel writers coexist.
#[derive(Default)]
pub struct AccessTable {
    read: AtomicU64,
    write: AtomicU64,
    read_shards: AtomicU64,
    write_shards: AtomicU64,
}

impl AccessTable {
    /// Claim one mask word for `bits`, then re-validate against the opposite word.
    ///
    /// The re-validation is what closes the race between two claimants that each
    /// saw the other's word empty: whoever loses sees the winner's bits and backs
    /// out, so conflicting claims can never both be held — the worst case is a
    /// retry.
    fn claim(own: &AtomicU64, other: &AtomicU64, bits: u64) -> bool {
        if bits == 0 {
            return true;
        }
        let mut current = own.load(Ordering::Acquire);
        loop {
            if current & bits != 0 {
                return false;
            }
            match own.compare_exchange_weak(
                current,
                current | bits,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => break,
                Err(observed) => current = observed,
            }
        }
        if other.load(Ordering::Acquire) & bits != 0 {
            own.fetch_and(!bits, Ordering::AcqRel);
            return false;
        }
        true
    }

    /// Claim `access` for one job. Returns `false` when a running job already
    /// holds a conflicting access; the caller must then defer the job.
    pub fn try_claim(&self, access: Access) -> bool {
        let body = 1u64 << (Subsystem::Bodies as u32);
        let plain_read = access.read_bits() & !body;
        let plain_write = access.write_bits() & !body;
        let body_read = access.read_bits() & body != 0;
        let body_write = access.write_bits() & body != 0;
        let shards = access.shard_bits();

        if !Self::claim(&self.write, &self.read, plain_write) {
            return false;
        }
        if !Self::claim(&self.read, &self.write, plain_read) {
            self.write.fetch_and(!plain_write, Ordering::AcqRel);
            return false;
        }
        if body_write && !Self::claim(&self.write_shards, &self.read_shards, shards) {
            self.read.fetch_and(!plain_read, Ordering::AcqRel);
            self.write.fetch_and(!plain_write, Ordering::AcqRel);
            return false;
        }
        if body_read && !Self::claim(&self.read_shards, &self.write_shards, shards) {
            if body_write {
                self.write_shards.fetch_and(!shards, Ordering::AcqRel);
            }
            self.read.fetch_and(!plain_read, Ordering::AcqRel);
            self.write.fetch_and(!plain_write, Ordering::AcqRel);
            return false;
        }
        true
    }

    /// Release a previously claimed access.
    pub fn release(&self, access: Access) {
        let body = 1u64 << (Subsystem::Bodies as u32);
        let plain_read = access.read_bits() & !body;
        let plain_write = access.write_bits() & !body;
        let shards = access.shard_bits();
        if plain_read != 0 {
            self.read.fetch_and(!plain_read, Ordering::AcqRel);
        }
        if plain_write != 0 {
            self.write.fetch_and(!plain_write, Ordering::AcqRel);
        }
        if access.read_bits() & body != 0 {
            self.read_shards.fetch_and(!shards, Ordering::AcqRel);
        }
        if access.write_bits() & body != 0 {
            self.write_shards.fetch_and(!shards, Ordering::AcqRel);
        }
    }

    /// Plain subsystem bits currently held, for assertions and tests.
    pub fn snapshot(&self) -> (u64, u64) {
        (
            self.read.load(Ordering::Acquire),
            self.write.load(Ordering::Acquire),
        )
    }

    /// Body shard masks currently held, for assertions and tests.
    pub fn snapshot_shards(&self) -> (u64, u64) {
        (
            self.read_shards.load(Ordering::Acquire),
            self.write_shards.load(Ordering::Acquire),
        )
    }
}

/// One unit of scheduled work.
pub struct Job<'a> {
    access: Access,
    work: Box<dyn FnOnce() + Send + 'a>,
}

impl<'a> Job<'a> {
    pub fn new(access: Access, work: impl FnOnce() + Send + 'a) -> Self {
        Self {
            access,
            work: Box::new(work),
        }
    }
}

/// Run `jobs`, letting disjoint ones proceed concurrently.
///
/// Uses rayon's pool — the same pool rapier's `parallel` feature already uses —
/// so no second thread pool is created. Zero or one job runs on the caller's
/// thread, which keeps the small-scene path free of scheduling cost.
pub fn run(jobs: Vec<Job<'_>>) {
    if jobs.len() <= 1 {
        for job in jobs {
            (job.work)();
        }
        return;
    }
    let table = AccessTable::default();
    let mut pending = jobs;
    while !pending.is_empty() {
        let mut ready = std::mem::take(&mut pending);
        let mut deferred: Vec<Job<'_>> = Vec::new();
        let started = std::sync::atomic::AtomicUsize::new(0);
        // One `scope` per wave is the barrier: it returns once every job it was
        // given has finished, so the next wave sees a settled access table.
        rayon::scope(|wave| {
            while let Some(job) = ready.pop() {
                if !table.try_claim(job.access) {
                    deferred.push(job);
                    continue;
                }
                started.fetch_add(1, Ordering::AcqRel);
                let table = &table;
                let access = job.access;
                let work = job.work;
                wave.spawn(move |_| {
                    work();
                    table.release(access);
                });
            }
        });
        if started.load(Ordering::Acquire) == 0 {
            // Nothing could claim, and the barrier above proved nothing is
            // running: the rest is serial work by construction.
            for job in deferred {
                (job.work)();
            }
            break;
        }
        pending = deferred;
    }
}

/// Run `jobs` on the calling thread, in order. Escape hatch for phases whose
/// parallelism has not been proven yet, so a caller can keep one code path.
pub fn run_serial(jobs: Vec<Job<'_>>) {
    for job in jobs {
        (job.work)();
    }
}
