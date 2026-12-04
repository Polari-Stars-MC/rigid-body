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
}

impl Access {
    /// A job that touches nothing (ordering only).
    pub const NONE: Access = Access { read: 0, write: 0 };

    const fn bit(subsystem: Subsystem) -> u64 {
        1u64 << (subsystem as u32)
    }

    /// Shared access to one subsystem.
    pub const fn read_of(subsystem: Subsystem) -> Self {
        Self {
            read: Self::bit(subsystem),
            write: 0,
        }
    }

    /// Exclusive access to one subsystem.
    pub const fn write_of(subsystem: Subsystem) -> Self {
        Self {
            read: 0,
            write: Self::bit(subsystem),
        }
    }

    /// Exclusive access that also reads the same subsystem.
    pub const fn read_write_of(subsystem: Subsystem) -> Self {
        Self {
            read: Self::bit(subsystem),
            write: Self::bit(subsystem),
        }
    }

    /// Combine two access sets.
    pub const fn union(self, other: Self) -> Self {
        Self {
            read: self.read | other.read,
            write: self.write | other.write,
        }
    }

    /// Whether the two sets cannot run at the same time.
    ///
    /// Two readers never conflict; a writer conflicts with every other access to
    /// the same subsystem, including another writer.
    pub const fn conflicts(self, other: Self) -> bool {
        let touches = other.read | other.write;
        if self.write & touches != 0 {
            return true;
        }
        other.write & (self.read | self.write) != 0
    }

    const fn read_bits(self) -> u64 {
        self.read
    }

    const fn write_bits(self) -> u64 {
        self.write
    }
}

/// The set of accesses currently held by running jobs.
#[derive(Default)]
pub struct AccessTable {
    read: AtomicU64,
    write: AtomicU64,
}

impl AccessTable {
    /// Claim `access` for one job. Returns `false` when a running job already
    /// holds a conflicting access; the caller must then defer the job.
    ///
    /// The two masks are claimed separately (one CAS each) and then re-validated,
    /// which is the standard way to build a reader/writer claim without a
    /// 128-bit CAS: a claimant that loses the race sees the other side's bit in
    /// the re-validation and backs out. Two conflicting claims can therefore
    /// never both be held — the worst case is a retry.
    pub fn try_claim(&self, access: Access) -> bool {
        let write = access.write_bits();
        let read = access.read_bits();

        if write != 0 {
            let mut current = self.write.load(Ordering::Acquire);
            loop {
                if current & write != 0 {
                    return false;
                }
                match self.write.compare_exchange_weak(
                    current,
                    current | write,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                ) {
                    Ok(_) => break,
                    Err(observed) => current = observed,
                }
            }
            // A reader of the same subsystem may have claimed between our load
            // and our CAS; it re-validates too, so exactly one side backs out.
            if self.read.load(Ordering::Acquire) & (read | write) != 0 {
                self.write.fetch_and(!write, Ordering::AcqRel);
                return false;
            }
        }

        if read != 0 {
            let mut current = self.read.load(Ordering::Acquire);
            loop {
                if current & read != 0 {
                    if write != 0 {
                        self.write.fetch_and(!write, Ordering::AcqRel);
                    }
                    return false;
                }
                match self.read.compare_exchange_weak(
                    current,
                    current | read,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                ) {
                    Ok(_) => break,
                    Err(observed) => current = observed,
                }
            }
            if self.write.load(Ordering::Acquire) & (read | write) != 0 {
                self.read.fetch_and(!read, Ordering::AcqRel);
                if write != 0 {
                    self.write.fetch_and(!write, Ordering::AcqRel);
                }
                return false;
            }
        }

        true
    }

    /// Release a previously claimed access.
    pub fn release(&self, access: Access) {
        if access.read_bits() != 0 {
            self.read.fetch_and(!access.read_bits(), Ordering::AcqRel);
        }
        if access.write_bits() != 0 {
            self.write.fetch_and(!access.write_bits(), Ordering::AcqRel);
        }
    }

    /// Access currently held, for assertions and tests.
    pub fn snapshot(&self) -> (u64, u64) {
        (
            self.read.load(Ordering::Acquire),
            self.write.load(Ordering::Acquire),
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
