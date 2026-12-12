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
//! One `Box` per job (a few dozen per frame) and one atomic word per held
//! access kind for the whole world: a writer claims bits in a mask, a reader
//! bumps one counter per subsystem it reads. Nothing is allocated per claim, and
//! a reader only touches the counters it declared, so the common case (a handful
//! of parallel phases) is one uncontended CAS for a writer and one `fetch_add`
//! per read subsystem for a reader.

use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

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

/// Number of body shards an [`Access`] can name, one bit each.
const BODY_SHARD_COUNT: usize = 64;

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
    /// This is exactly the predicate [`AccessTable::try_claim`] enforces. Two
    /// readers never conflict; a writer conflicts with every other access to the
    /// same subsystem, including another writer. The one refinement: two
    /// accesses that touch bodies only, each narrowed to a non-empty shard range,
    /// do not conflict when those ranges are disjoint. A write implies a read of
    /// the same subsystem, so `read_write_of(x)` conflicts exactly like
    /// `write_of(x)` and a writer never has to exclude itself.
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
/// Three kinds of state, one per conflict rule:
///
/// - **Readers** are counters, one per subsystem. Two readers of the same
///   subsystem must both be admitted, and one bit cannot tell "one reader" from
///   "two": a bit-based read mask can only serialise readers, which is exactly
///   the defect this table had. A counter has no such problem.
/// - **Writers** are bits in one mask, because a writer is unique by definition,
///   so claiming one is a single CAS.
/// - **Body access** is a shard mask on each side. A body writer owns exactly the
///   shards it declares, so writers on disjoint shards coexist; body readers
///   count in `body_read_all` (whole arena, the common `read_of(Bodies)` case) or
///   per shard in `shard_reads` (a narrowed reader), so readers never exclude
///   each other and a writer only waits for the readers whose shards it touches.
///
/// # Why no conflicting pair can both be admitted
///
/// Every field is only ever touched with `SeqCst`, so all claims share one total
/// order. A reader (1) checks the writer word, (2) increments its counters, (3)
/// checks the writer word again and backs out on a hit. A writer (1) claims its
/// bits with a CAS, (2) loads the reader counters and backs out on a hit. In the
/// total order either the writer's claim precedes the reader's second check (the
/// reader sees the bits and backs out) or the reader's increment precedes the
/// writer's load (the writer sees the count and backs out), so the two can never
/// both believe they hold the same subsystem. Plain `Acquire`/`Release` ordering
/// would not be enough: a store followed by a load, and the symmetric load
/// followed by a store, can be reordered on a weak memory model, which lets both
/// sides slip past each other's check. The `SeqCst` cost is per claim, not per
/// body, so it is invisible next to the work a job does.
pub struct AccessTable {
    /// Plain (non-body) write bits currently held.
    write: AtomicU64,
    /// Reader count per subsystem, indexed by `Subsystem as usize`.
    read_counts: [AtomicUsize; SUBSYSTEM_COUNT],
    /// Jobs currently reading the whole body arena.
    body_read_all: AtomicUsize,
    /// Reader count per body shard.
    shard_reads: [AtomicUsize; BODY_SHARD_COUNT],
    /// Body shards currently written.
    write_shards: AtomicU64,
}

impl Default for AccessTable {
    fn default() -> Self {
        Self {
            write: AtomicU64::new(0),
            read_counts: std::array::from_fn(|_| AtomicUsize::new(0)),
            body_read_all: AtomicUsize::new(0),
            shard_reads: std::array::from_fn(|_| AtomicUsize::new(0)),
            write_shards: AtomicU64::new(0),
        }
    }
}

/// One access, split into the four things the table has to track.
///
/// `body_read` and `body_write` are shard masks, not booleans: `0` means the
/// access does not touch the body arena that way. Read bits that are also
/// written are dropped, because a writer can always read what it writes and the
/// write claim already excludes every other access — a job must never conflict
/// with itself.
struct Claim {
    plain_read: u64,
    plain_write: u64,
    body_read: u64,
    body_write: u64,
}

impl Claim {
    fn of(access: Access) -> Self {
        let body = Access::body_bit();
        let shards = access.shard_bits();
        let body_write = access.write_bits() & body != 0;
        let body_read = access.read_bits() & body != 0 && !body_write;
        let plain_write = access.write_bits() & !body;
        let plain_read = access.read_bits() & !body & !plain_write;
        Self {
            plain_read,
            plain_write,
            body_read: if body_read { shards } else { 0 },
            body_write: if body_write { shards } else { 0 },
        }
    }
}

impl AccessTable {
    /// Claim every bit of `bits` in `word`, or leave the word untouched.
    ///
    /// The CAS is what makes writers mutually exclusive: the first claimant to
    /// observe a bit clear wins it, every other claimant retries, observes the
    /// bit and fails, so a loser never leaves a partial claim behind.
    fn acquire_bits(word: &AtomicU64, bits: u64) -> bool {
        if bits == 0 {
            return true;
        }
        let mut current = word.load(Ordering::SeqCst);
        loop {
            if current & bits != 0 {
                return false;
            }
            match word.compare_exchange_weak(
                current,
                current | bits,
                Ordering::SeqCst,
                Ordering::SeqCst,
            ) {
                Ok(_) => return true,
                Err(observed) => current = observed,
            }
        }
    }

    /// Release every bit of `bits`; a no-op for an empty mask.
    fn release_bits(word: &AtomicU64, bits: u64) {
        if bits != 0 {
            word.fetch_and(!bits, Ordering::SeqCst);
        }
    }

    /// Claim `access` for one job. Returns `false` when a running job already
    /// holds a conflicting access; the caller must then defer the job.
    ///
    /// A partially claimed access is always undone before returning `false`, so a
    /// refused job leaves the table exactly as it found it.
    pub fn try_claim(&self, access: Access) -> bool {
        let claim = Claim::of(access);
        if !self.claim_writes(&claim) {
            return false;
        }
        if !self.claim_reads(&claim) {
            self.release_writes(&claim);
            return false;
        }
        true
    }

    /// Claim the write parts of one access, then make sure no reader slipped in.
    fn claim_writes(&self, claim: &Claim) -> bool {
        if !Self::acquire_bits(&self.write, claim.plain_write) {
            return false;
        }
        // A reader may have incremented between the CAS above and this load; the
        // `SeqCst` total order guarantees that one of the two checks fires.
        if has_readers(&self.read_counts, claim.plain_write) {
            Self::release_bits(&self.write, claim.plain_write);
            return false;
        }
        // A pure reader declares no body write, and it must not be asked to
        // exclude the readers that already hold the arena: only a body *writer*
        // waits for them. Skipping the block when `body_write == 0` also keeps
        // the `body_read_all` check from rejecting the second reader of the same
        // arena.
        if claim.body_write != 0 {
            if !Self::acquire_bits(&self.write_shards, claim.body_write) {
                Self::release_bits(&self.write, claim.plain_write);
                return false;
            }
            if self.body_read_all.load(Ordering::SeqCst) != 0
                || has_readers(&self.shard_reads, claim.body_write)
            {
                Self::release_bits(&self.write_shards, claim.body_write);
                Self::release_bits(&self.write, claim.plain_write);
                return false;
            }
        }
        true
    }

    /// Claim the read parts of one access, then re-check the writer words.
    fn claim_reads(&self, claim: &Claim) -> bool {
        if self.write.load(Ordering::SeqCst) & claim.plain_read != 0 {
            return false;
        }
        add_readers(&self.read_counts, claim.plain_read);
        if self.write.load(Ordering::SeqCst) & claim.plain_read != 0 {
            remove_readers(&self.read_counts, claim.plain_read);
            return false;
        }
        if !self.claim_body_read(claim.body_read) {
            remove_readers(&self.read_counts, claim.plain_read);
            return false;
        }
        true
    }

    /// Claim shared access to the body shards named by `shards`
    /// ([`ALL_BODY_SHARDS`] covers the whole arena).
    fn claim_body_read(&self, shards: u64) -> bool {
        if shards == 0 {
            return true;
        }
        if shards == ALL_BODY_SHARDS {
            if self.write_shards.load(Ordering::SeqCst) != 0 {
                return false;
            }
            self.body_read_all.fetch_add(1, Ordering::SeqCst);
            if self.write_shards.load(Ordering::SeqCst) != 0 {
                self.body_read_all.fetch_sub(1, Ordering::SeqCst);
                return false;
            }
            return true;
        }
        if self.write_shards.load(Ordering::SeqCst) & shards != 0 {
            return false;
        }
        add_readers(&self.shard_reads, shards);
        if self.write_shards.load(Ordering::SeqCst) & shards != 0 {
            remove_readers(&self.shard_reads, shards);
            return false;
        }
        true
    }

    /// Release a previously claimed access.
    pub fn release(&self, access: Access) {
        let claim = Claim::of(access);
        self.release_reads(&claim);
        self.release_writes(&claim);
    }

    /// Undo exactly what [`Self::claim_writes`] claimed.
    fn release_writes(&self, claim: &Claim) {
        Self::release_bits(&self.write_shards, claim.body_write);
        Self::release_bits(&self.write, claim.plain_write);
    }

    /// Undo exactly what [`Self::claim_reads`] claimed.
    fn release_reads(&self, claim: &Claim) {
        if claim.body_read == ALL_BODY_SHARDS {
            self.body_read_all.fetch_sub(1, Ordering::SeqCst);
        } else {
            remove_readers(&self.shard_reads, claim.body_read);
        }
        remove_readers(&self.read_counts, claim.plain_read);
    }

    /// Plain subsystem bits currently held: every subsystem with at least one
    /// reader, plus every subsystem with a writer. For assertions and tests.
    pub fn snapshot(&self) -> (u64, u64) {
        let mut readers = 0;
        for (index, count) in self.read_counts.iter().enumerate() {
            if count.load(Ordering::SeqCst) != 0 {
                readers |= 1u64 << index;
            }
        }
        // Body readers live in their own counters, so fold their presence into the
        // `Bodies` bit to keep this a subsystem-level answer.
        if self.body_read_all.load(Ordering::SeqCst) != 0
            || self
                .shard_reads
                .iter()
                .any(|count| count.load(Ordering::SeqCst) != 0)
        {
            readers |= Access::body_bit();
        }
        (readers, self.write.load(Ordering::SeqCst))
    }

    /// Body shard masks currently held: every shard with at least one reader
    /// (whole-arena readers count as every shard), plus every written shard. For
    /// assertions and tests.
    pub fn snapshot_shards(&self) -> (u64, u64) {
        let mut readers = if self.body_read_all.load(Ordering::SeqCst) != 0 {
            ALL_BODY_SHARDS
        } else {
            0
        };
        for (index, count) in self.shard_reads.iter().enumerate() {
            if count.load(Ordering::SeqCst) != 0 {
                readers |= 1u64 << index;
            }
        }
        (readers, self.write_shards.load(Ordering::SeqCst))
    }
}

/// Call `f` with the index of every set bit in `bits`, lowest first.
fn for_each_bit(mut bits: u64, mut f: impl FnMut(usize)) {
    while bits != 0 {
        let index = bits.trailing_zeros() as usize;
        bits &= bits - 1;
        f(index);
    }
}

/// Increment the counter of every subsystem/shard named in `bits`.
fn add_readers<const N: usize>(counts: &[AtomicUsize; N], bits: u64) {
    for_each_bit(bits, |index| {
        counts[index].fetch_add(1, Ordering::SeqCst);
    });
}

/// Decrement the counter of every subsystem/shard named in `bits`.
fn remove_readers<const N: usize>(counts: &[AtomicUsize; N], bits: u64) {
    for_each_bit(bits, |index| {
        counts[index].fetch_sub(1, Ordering::SeqCst);
    });
}

/// Whether any subsystem/shard named in `bits` currently has a reader.
fn has_readers<const N: usize>(counts: &[AtomicUsize; N], bits: u64) -> bool {
    let mut found = false;
    for_each_bit(bits, |index| {
        found |= counts[index].load(Ordering::SeqCst) != 0;
    });
    found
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
