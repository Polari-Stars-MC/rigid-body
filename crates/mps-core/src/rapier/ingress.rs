//! Lock-free ingress for force and torque writes.
//!
//! # Why
//!
//! `rigid_body_add_force` and `rigid_body_add_torque` are the two hottest write
//! entries a game host calls: a frame with a thousand dynamic bodies issues
//! thousands of them, and each one used to take the world gate exclusively. That
//! serialised every writer against every other writer *and* against a running
//! `world_step`, even though a force write only needs to append to one body's
//! accumulator inside the step.
//!
//! With the ingress enabled those entries only append a 72-byte command to a
//! bounded multi-producer / single-consumer ring and return. `world_step` drains
//! the ring at the start of the frame, on the thread that already owns the
//! exclusive side. Writers therefore never touch the world at all, so any number
//! of them can run concurrently with each other and with a step in progress.
//!
//! # Semantics (documented in the C header)
//!
//! * A queued force is applied at the **next** `world_step`, not immediately.
//!   That is when a force has an effect anyway: forces are consumed by the step.
//! * Handle validation and the finite check move to drain time, so a bad handle
//!   no longer fails the call that queued it; it is counted in
//!   [`CommandIngress::rejected`] instead.
//! * A full ring reports `FALSE` + `ERR_CAPACITY` rather than blocking: a host
//!   that overruns a 4096-slot ring in one frame is already producing more
//!   commands than a step can apply.
//!
//! # Memory
//!
//! Nothing is allocated until `world_ingress_enable` runs. Enabled, the ring is
//! `capacity * 72` bytes: 4096 slots is 288 KiB, 1024 is 72 KiB. The buffer is
//! leaked on re-enable (a reader may still be walking it), which is the same
//! trade the pose mirror makes.
//!
//! # Publication
//!
//! The slot buffer and its slot count are published in **one** atomic word
//! (`CommandIngress::control`), not as a buffer pointer beside a separate
//! counter. Both are needed together to compute a slot offset, so two atomics
//! could be read from either side of a re-enable - the pointer from the retired
//! buffer with the count of the new one, or the reverse - and the offset would
//! then index past whichever buffer was smaller. One word cannot tear, so a
//! reader always holds a pointer with the count that describes *that* buffer.
//!
//! The enable bit lives in the same word for the same reason: `push` needs one
//! load to answer "is there a ring, and where is it". Its value is derived from
//! the word (`0` = never allocated, bit clear = disabled, bit set = enabled), so
//! `drain` can still reach a ring that was disabled with commands pending.
//!
//! What a caller can still observe: a producer that overlaps an `enable` keeps
//! the word it already read, so it writes into the **retired** buffer. The
//! memory is safe - the buffer is leaked, and the offset is the one of that same
//! word - but the command is not seen by the next drain, and a producer that
//! reserved its ticket just after the counters were reset can no longer reach the
//! live slot. Both forms are bounded: the wait for such a ticket runs on
//! `SPIN_BUDGET` and gives up, counting the ticket as `dropped`, so a resize
//! can cost a command but never stalls the step thread. `world_ingress_enable`
//! is still meant for a quiesced producer set; enabling once before the first
//! step is the normal shape, and the mirror tests drive the interval by hand
//! (`PublishedSlots`).

use std::alloc::Layout;
use std::mem::size_of;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

use crate::rapier::error::{ERR_CAPACITY, ERR_INVALID_ARGUMENT, clear_error, ffi_guard, set_error};
use crate::rapier::ffi::Bool;
use crate::rapier::ffi::types::{WorldHandle, world_handle_unlocked};

/// Payload: `kind`, `handle`, three vector components and three auxiliary words.
/// Force and torque use `b[0]` to suppress waking. Zero preserves the default.
const SLOTS_PER_ENTRY: usize = 8;

const NO_WAKE: f64 = 1.0;

/// Words one slot occupies: its readiness word plus its payload.
const WORDS_PER_SLOT: usize = SLOTS_PER_ENTRY + 1;

/// Upper bound on the reserved slot count. The C ABI passes a bare count.
pub const MAX_INGRESS_SLOTS: u32 = 1 << 16;

/// Command kinds understood by the drain.
pub(crate) const KIND_FORCE: u64 = 0;
pub(crate) const KIND_TORQUE: u64 = 1;

/// Bits of the control word that carry `log2(capacity)`.
const SHIFT_BITS: u32 = 5;

/// Mask of the shift field. `MAX_INGRESS_SLOTS` is `1 << 16` and two is the
/// smallest capacity, so the field covers every legal value.
const SHIFT_MASK: usize = (1 << SHIFT_BITS) - 1;

/// Set while the ring accepts commands, clear while it merely still holds them.
const ENABLED: usize = 1 << SHIFT_BITS;

/// Alignment of the slot buffer: high enough that the address leaves both low
/// fields of the control word free, low enough not to waste a page.
const SLOT_ALIGN: usize = 1 << (SHIFT_BITS + 1);

/// Spins a readiness wait tolerates before it declares the counterpart stuck.
///
/// A few tens of milliseconds at a `pause` per iteration: long enough that only a
/// producer whose slot is no longer in the live buffer trips it, short enough
/// that a step thread does not stall on one.
const SPIN_BUDGET: u32 = 1 << 20;

/// Wait until `ready` holds `expected`, and say whether it got there.
fn wait_until(ready: &AtomicU64, expected: u64) -> bool {
    for _ in 0..SPIN_BUDGET {
        if ready.load(Ordering::Acquire) == expected {
            return true;
        }
        std::hint::spin_loop();
    }
    ready.load(Ordering::Acquire) == expected
}

/// One publication of the control word: the slot buffer, the slot count and the
/// enable bit, read together.
///
/// A producer that straddles a re-enable is exactly a holder of a publication
/// captured before it, which is why this is a value and not an accessor pair:
/// the mirror tests capture one, re-enable, and then push with it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PublishedSlots(usize);

impl PublishedSlots {
    /// The slot count this publication was made with.
    pub fn capacity(self) -> usize {
        1 << (self.0 & SHIFT_MASK)
    }

    /// Whether any buffer was ever published.
    pub fn is_allocated(self) -> bool {
        self.0 != 0
    }

    /// Whether the ring accepted commands when this word was published. A
    /// publication taken while disabled still names its buffer, so a pending
    /// command can be drained after `disable`.
    pub fn is_enabled(self) -> bool {
        self.0 & ENABLED != 0
    }

    /// Slot 0's first payload word. Null before the first `enable`.
    pub fn slots_ptr(self) -> *mut u64 {
        (self.0 & !(SLOT_ALIGN - 1)) as *mut u64
    }

    /// Word offset of `ticket`'s slot inside this publication's buffer.
    pub fn slot_offset(self, ticket: usize) -> usize {
        (ticket & (self.capacity() - 1)) * WORDS_PER_SLOT
    }

    /// Words this publication's buffer spans.
    pub fn words(self) -> usize {
        self.capacity() * WORDS_PER_SLOT
    }

    /// Re-stamp the count while keeping the buffer - the pair a reader that was
    /// split into two loads would have ended up holding.
    pub fn with_capacity(self, capacity: usize) -> Self {
        Self((self.0 & !SHIFT_MASK) | (capacity.trailing_zeros() as usize & SHIFT_MASK))
    }
}

/// A bounded multi-producer / single-consumer ring of force commands.
pub struct CommandIngress {
    /// The publication, in one word: buffer address in the bits at and above
    /// [`SLOT_ALIGN`], the count's shift below it, and [`ENABLED`] between the
    /// two. Zero means "nothing was ever allocated".
    ///
    /// One word is the point: a reader that took this apart could pair a buffer
    /// with a count it does not have.
    control: AtomicUsize,
    /// Next ticket to hand out.
    enqueue: AtomicUsize,
    /// Next ticket the step thread will consume.
    dequeue: AtomicUsize,
    queued: AtomicU64,
    applied: AtomicU64,
    dropped: AtomicU64,
    rejected: AtomicU64,
}

impl CommandIngress {
    pub const fn new() -> Self {
        Self {
            control: AtomicUsize::new(0),
            enqueue: AtomicUsize::new(0),
            dequeue: AtomicUsize::new(0),
            queued: AtomicU64::new(0),
            applied: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
            rejected: AtomicU64::new(0),
        }
    }

    /// The current publication, read as one word.
    pub fn published(&self) -> PublishedSlots {
        PublishedSlots(self.control.load(Ordering::Acquire))
    }

    pub fn is_enabled(&self) -> bool {
        self.control.load(Ordering::Acquire) & ENABLED != 0
    }

    /// Reserve `capacity` slots (rounded up to a power of two) and turn the ring
    /// on. Returns `false` for zero / oversized capacities, and for an allocation
    /// the system refused.
    pub fn enable(&self, capacity: u32) -> bool {
        let capacity = capacity as usize;
        if capacity == 0 || capacity > MAX_INGRESS_SLOTS as usize {
            return false;
        }
        let capacity = capacity.next_power_of_two();
        // Off first: a producer that reads from here on backs out to the locked
        // path instead of writing into the buffer this call retires.
        self.control.store(0, Ordering::Release);
        // The counters are reset *before* the word is published, so a producer
        // that sees the new publication also sees them at zero (release/acquire),
        // and a failed allocation below leaves a ring that reports nothing
        // pending rather than the retired buffer's backlog.
        self.enqueue.store(0, Ordering::Release);
        self.dequeue.store(0, Ordering::Release);
        self.queued.store(0, Ordering::Release);
        self.applied.store(0, Ordering::Release);
        self.dropped.store(0, Ordering::Release);
        self.rejected.store(0, Ordering::Release);
        // One readiness word + SLOTS_PER_ENTRY payload words per slot, zeroed so
        // every slot starts as "unwritten", and leaked: a producer may still be
        // holding the previous buffer.
        let words = capacity * WORDS_PER_SLOT;
        let Ok(layout) = Layout::from_size_align(words * size_of::<u64>(), SLOT_ALIGN) else {
            return false;
        };
        // SAFETY: the layout is non-zero (both factors are at least one).
        let slots = unsafe { std::alloc::alloc_zeroed(layout) } as *mut u64;
        if slots.is_null() {
            return false;
        }
        let shift = capacity.trailing_zeros() as usize;
        self.control.store(
            slots as usize | (shift & SHIFT_MASK) | ENABLED,
            Ordering::Release,
        );
        true
    }

    pub fn disable(&self) {
        // The buffer stays reachable: commands queued before this call are still
        // applied by the next step.
        let published = self.published();
        if published.is_allocated() {
            self.control
                .store(published.0 & !ENABLED, Ordering::Release);
        }
    }

    pub fn pending(&self) -> usize {
        self.enqueue
            .load(Ordering::Acquire)
            .wrapping_sub(self.dequeue.load(Ordering::Acquire))
    }

    pub fn stats(&self) -> (u64, u64, u64, u64) {
        (
            self.queued.load(Ordering::Relaxed),
            self.applied.load(Ordering::Relaxed),
            self.dropped.load(Ordering::Relaxed),
            self.rejected.load(Ordering::Relaxed),
        )
    }

    /// Append one command. `None` when the ring is off, `Some(false)` when it is
    /// full.
    ///
    /// Producer protocol: reserve a ticket only while `enqueue - dequeue < cap`,
    /// so a producer never wraps onto a slot the consumer still owns, then write
    /// the payload and publish it with a release store. The consumer clears the
    /// readiness word before it advances `dequeue`, which is what lets the slot be
    /// reused without a second handshake.
    pub fn push(&self, kind: u64, handle: u64, a: [f64; 3], b: [f64; 3]) -> Option<bool> {
        let published = self.published();
        if !published.is_enabled() {
            return None;
        }
        Some(self.push_into(published, kind, handle, a, b))
    }

    /// Append one command through an already-read publication.
    ///
    /// `push_into(published(), ..)` is `push` with the single load left to the
    /// caller, so a test can hold that word across an `enable` and reproduce the
    /// interval a real producer straddles. The buffer and the count are both
    /// taken from `published`, never mixed.
    pub fn push_into(
        &self,
        published: PublishedSlots,
        kind: u64,
        handle: u64,
        a: [f64; 3],
        b: [f64; 3],
    ) -> bool {
        if !published.is_allocated() {
            return false;
        }
        let capacity = published.capacity();
        let slots = published.slots_ptr();
        let mut ticket = self.enqueue.load(Ordering::Acquire);
        loop {
            if ticket.wrapping_sub(self.dequeue.load(Ordering::Acquire)) >= capacity {
                self.dropped.fetch_add(1, Ordering::Relaxed);
                return false;
            }
            match self.enqueue.compare_exchange_weak(
                ticket,
                ticket.wrapping_add(1),
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => break,
                Err(observed) => ticket = observed,
            }
        }

        let index = published.slot_offset(ticket);
        // SAFETY: `slots` is a leaked allocation of `published.words()` words and
        // `index < words` by construction.
        let base = unsafe { slots.add(index) };
        // The ticket protocol above guarantees this slot is free; wait only if a
        // consumer is a few instructions behind clearing the previous word. A
        // wait that times out means the slot belongs to a buffer this publication
        // no longer names, and the write goes ahead: overwriting is the only
        // thing left to do, and the slot it lands in is the one this word uses.
        let ready = unsafe { &*base.cast::<AtomicU64>() };
        wait_until(ready, 0);
        let payload =
            unsafe { std::slice::from_raw_parts(base.add(1).cast::<AtomicU64>(), SLOTS_PER_ENTRY) };
        payload[0].store(kind, Ordering::Relaxed);
        payload[1].store(handle, Ordering::Relaxed);
        payload[2].store(a[0].to_bits(), Ordering::Relaxed);
        payload[3].store(a[1].to_bits(), Ordering::Relaxed);
        payload[4].store(a[2].to_bits(), Ordering::Relaxed);
        payload[5].store(b[0].to_bits(), Ordering::Relaxed);
        payload[6].store(b[1].to_bits(), Ordering::Relaxed);
        payload[7].store(b[2].to_bits(), Ordering::Relaxed);
        ready.store(ticket.wrapping_add(1) as u64, Ordering::Release);
        self.queued.fetch_add(1, Ordering::Relaxed);
        true
    }

    /// Drain every published command, handing each to `apply`.
    ///
    /// Called by `world_step` while it holds the exclusive gate, so `apply` may
    /// borrow the world mutably.
    pub fn drain(&self, apply: impl FnMut(u64, u64, [f64; 3]) -> bool) {
        self.drain_into(self.published(), apply);
    }

    /// Drain through an already-read publication, the consumer's twin of
    /// [`CommandIngress::push_into`].
    ///
    /// The enabled bit is not consulted: a ring that was disabled with commands
    /// pending still has to hand them over. A ticket whose producer can no longer
    /// reach the slot - it reserved it around a resize - is waited for on
    /// `SPIN_BUDGET`, then counted as `dropped` and skipped, so the wait always
    /// ends.
    pub fn drain_into(
        &self,
        published: PublishedSlots,
        mut apply: impl FnMut(u64, u64, [f64; 3]) -> bool,
    ) {
        self.drain_into_with_wake(published, |kind, handle, value, _| {
            apply(kind, handle, value)
        });
    }

    pub(super) fn drain_into_with_wake(
        &self,
        published: PublishedSlots,
        mut apply: impl FnMut(u64, u64, [f64; 3], bool) -> bool,
    ) {
        if !published.is_allocated() {
            return;
        }
        let slots = published.slots_ptr();
        loop {
            let ticket = self.dequeue.load(Ordering::Acquire);
            if ticket == self.enqueue.load(Ordering::Acquire) {
                break;
            }
            let index = published.slot_offset(ticket);
            // SAFETY: same leaked allocation as in `push`.
            let base = unsafe { slots.add(index) };
            let ready = unsafe { &*base.cast::<AtomicU64>() };
            // A producer that reserved `ticket` from the counters of a buffer a
            // resize has since retired cannot reach this slot any more, so the
            // wait would never end. Skip the ticket and count it instead of
            // stalling the step thread for good.
            if !wait_until(ready, ticket.wrapping_add(1) as u64) {
                self.dropped.fetch_add(1, Ordering::Relaxed);
                self.dequeue
                    .store(ticket.wrapping_add(1), Ordering::Release);
                continue;
            }
            let payload = unsafe {
                std::slice::from_raw_parts(base.add(1).cast::<AtomicU64>(), SLOTS_PER_ENTRY)
            };
            let kind = payload[0].load(Ordering::Relaxed);
            let handle = payload[1].load(Ordering::Relaxed);
            let a = [
                f64::from_bits(payload[2].load(Ordering::Relaxed)),
                f64::from_bits(payload[3].load(Ordering::Relaxed)),
                f64::from_bits(payload[4].load(Ordering::Relaxed)),
            ];
            let wake_up = !matches!(kind, KIND_FORCE | KIND_TORQUE)
                || payload[5].load(Ordering::Relaxed) != NO_WAKE.to_bits();
            ready.store(0, Ordering::Release);
            self.dequeue
                .store(ticket.wrapping_add(1), Ordering::Release);
            if apply(kind, handle, a, wake_up) {
                self.applied.fetch_add(1, Ordering::Relaxed);
            } else {
                self.rejected.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

impl Default for CommandIngress {
    fn default() -> Self {
        Self::new()
    }
}

/// Queue a force or torque command if the world's ingress is enabled.
///
/// Returns `None` when the ingress is off (the caller must fall back to the
/// locked path), and `Some(result)` when the command was queued or dropped.
///
/// This path never takes the world gate, which is the whole point: it is safe to
/// call from any thread at any time, including during `world_step`.
///
/// # Safety
/// `world` may be any pointer; it is dereferenced only after the registry
/// confirms it, and only the shell's lock-free fields are touched.
pub(crate) unsafe fn try_queue(
    world: *const WorldHandle,
    kind: u64,
    handle: u64,
    value: [f64; 3],
    wake_up: bool,
) -> Option<Bool> {
    let world = unsafe { world_handle_unlocked(world) }?;
    if !value.iter().all(|component| component.is_finite()) {
        set_error(ERR_INVALID_ARGUMENT, "non-finite body force or torque");
        return Some(Bool::FALSE);
    }
    // One load decides "off" and names the ring: `None` is the locked path.
    let flags = [if wake_up { 0.0 } else { NO_WAKE }, 0.0, 0.0];
    match world.ingress.push(kind, handle, value, flags) {
        None => None,
        Some(true) => {
            clear_error();
            Some(Bool::TRUE)
        }
        Some(false) => {
            set_error(
                ERR_CAPACITY,
                "force command ring is full; the command was dropped",
            );
            Some(Bool::FALSE)
        }
    }
}

/// Enable the lock-free ingress with `capacity` slots (rounded up to a power of
/// two).
///
/// While it is enabled, `rigid_body_add_force` / `rigid_body_add_torque` no
/// longer take the world gate: they queue a command that the next `world_step`
/// applies. Disable it to get the immediate, gate-taking behaviour back.
///
/// Returns `FALSE` for a null world (`ERR_NULL_POINTER`), a pointer that is not a
/// live `world_create` handle (`ERR_INVALID_ARGUMENT`), or a capacity outside
/// `1..=MAX_INGRESS_SLOTS` (`ERR_INVALID_ARGUMENT`).
///
/// # Safety
/// `world` must be a pointer returned by `world_create` or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_ingress_enable(world: *mut WorldHandle, capacity: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_gate, world)) = (unsafe { crate::rapier::ffi::types::world_mut(world) }) else {
            // `world_mut` already reported the accurate code and message: a null
            // pointer is `ERR_NULL_POINTER`, a misaligned/stale handle is
            // `ERR_INVALID_ARGUMENT`, and a nested call is `ERR_UNSUPPORTED`.
            // Writing one fixed code here (as this entry used to) overwrote the
            // null-pointer case with `ERR_INVALID_ARGUMENT` and hid the others.
            return Bool::FALSE;
        };
        if !world.ingress.enable(capacity) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "world_ingress_enable: capacity must be in 1..=MAX_INGRESS_SLOTS",
            );
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Disable the lock-free ingress. Commands already queued are still applied by
/// the next step; further force writes take the gate again.
///
/// Returns `FALSE` for a null world (`ERR_NULL_POINTER`), a pointer that is not a
/// live `world_create` handle, or a nested call (`ERR_INVALID_ARGUMENT` /
/// `ERR_UNSUPPORTED`, reported by the world accessor).
///
/// # Safety
/// `world` must be a valid world pointer and must not be stepped concurrently.
#[unsafe(no_mangle)]
pub extern "C" fn world_ingress_disable(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_gate, world)) = (unsafe { crate::rapier::ffi::types::world_mut(world) }) else {
            // Same delegation as `world_ingress_enable`: the accessor owns the
            // null / stale / nested distinction.
            return Bool::FALSE;
        };
        world.ingress.disable();
        clear_error();
        Bool::TRUE
    })
}

/// Ingress counters: `queued`, `applied`, `dropped` (ring full), `rejected`
/// (bad handle or non-finite value at drain). Lock-free; reads the shell only.
///
/// # Safety
/// `world` must be a pointer returned by `world_create` or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_ingress_stats(
    world: *const WorldHandle,
    queued: *mut u64,
    applied: *mut u64,
    dropped: *mut u64,
    rejected: *mut u64,
) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world_handle_unlocked(world) }) else {
            return 0;
        };
        let (q, a, d, r) = world.ingress.stats();
        // SAFETY: each non-null pointer is documented as a writable `u64`.
        unsafe {
            if !queued.is_null() {
                *queued = q;
            }
            if !applied.is_null() {
                *applied = a;
            }
            if !dropped.is_null() {
                *dropped = d;
            }
            if !rejected.is_null() {
                *rejected = r;
            }
        }
        4
    })
}

/// Commands queued but not yet applied. Lock-free.
///
/// # Safety
/// `world` must be a pointer returned by `world_create` or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_ingress_pending(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some(world) = (unsafe { world_handle_unlocked(world) }) else {
            return 0;
        };
        world.ingress.pending() as u32
    })
}
