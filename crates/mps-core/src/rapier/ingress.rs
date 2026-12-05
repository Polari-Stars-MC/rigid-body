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

use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicU64, AtomicUsize, Ordering};

use crate::rapier::error::{ERR_CAPACITY, ERR_INVALID_ARGUMENT, clear_error, ffi_guard, set_error};
use crate::rapier::ffi::Bool;
use crate::rapier::ffi::types::{WorldHandle, world_handle_unlocked};

/// Slots per entry: `kind`, `handle`, three force components, three point
/// components. Eight `u64` keeps a slot one cache line wide.
const SLOTS_PER_ENTRY: usize = 8;

/// Upper bound on the reserved slot count. The C ABI passes a bare count.
pub const MAX_INGRESS_SLOTS: u32 = 1 << 16;

/// Command kinds understood by the drain.
pub(crate) const KIND_FORCE: u64 = 0;
pub(crate) const KIND_TORQUE: u64 = 1;

/// A bounded multi-producer / single-consumer ring of force commands.
pub(crate) struct CommandIngress {
    enabled: AtomicBool,
    /// Slot count, a power of two. Zero means "not allocated".
    capacity: AtomicUsize,
    /// Leaked `capacity * SLOTS_PER_ENTRY` atomics plus one readiness word per
    /// slot; never freed, replaced only by a fresh allocation on re-enable.
    slots: AtomicPtr<u64>,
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
    pub(crate) const fn new() -> Self {
        Self {
            enabled: AtomicBool::new(false),
            capacity: AtomicUsize::new(0),
            slots: AtomicPtr::new(std::ptr::null_mut()),
            enqueue: AtomicUsize::new(0),
            dequeue: AtomicUsize::new(0),
            queued: AtomicU64::new(0),
            applied: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
            rejected: AtomicU64::new(0),
        }
    }

    pub(crate) fn is_enabled(&self) -> bool {
        self.enabled.load(Ordering::Acquire)
    }

    /// Reserve `capacity` slots (rounded up to a power of two) and turn the ring
    /// on. Returns `false` for zero / oversized capacities.
    pub(crate) fn enable(&self, capacity: u32) -> bool {
        let capacity = capacity as usize;
        if capacity == 0 || capacity > MAX_INGRESS_SLOTS as usize {
            return false;
        }
        let capacity = capacity.next_power_of_two();
        self.enabled.store(false, Ordering::Release);
        // One readiness word + SLOTS_PER_ENTRY payload words per slot.
        let words = capacity * (SLOTS_PER_ENTRY + 1);
        let slots = Box::into_raw(
            (0..words)
                .map(|_| 0u64)
                .collect::<Vec<_>>()
                .into_boxed_slice(),
        ) as *mut u64;
        self.slots.store(slots, Ordering::Release);
        self.capacity.store(capacity, Ordering::Release);
        self.enqueue.store(0, Ordering::Release);
        self.dequeue.store(0, Ordering::Release);
        self.queued.store(0, Ordering::Release);
        self.applied.store(0, Ordering::Release);
        self.dropped.store(0, Ordering::Release);
        self.rejected.store(0, Ordering::Release);
        self.enabled.store(true, Ordering::Release);
        true
    }

    pub(crate) fn disable(&self) {
        self.enabled.store(false, Ordering::Release);
    }

    pub(crate) fn pending(&self) -> usize {
        self.enqueue
            .load(Ordering::Acquire)
            .wrapping_sub(self.dequeue.load(Ordering::Acquire))
    }

    pub(crate) fn stats(&self) -> (u64, u64, u64, u64) {
        (
            self.queued.load(Ordering::Relaxed),
            self.applied.load(Ordering::Relaxed),
            self.dropped.load(Ordering::Relaxed),
            self.rejected.load(Ordering::Relaxed),
        )
    }

    /// Append one command. Returns `false` when the ring is full.
    ///
    /// Producer protocol: reserve a ticket only while `enqueue - dequeue < cap`,
    /// so a producer never wraps onto a slot the consumer still owns, then write
    /// the payload and publish it with a release store. The consumer clears the
    /// readiness word before it advances `dequeue`, which is what lets the slot be
    /// reused without a second handshake.
    pub(crate) fn push(&self, kind: u64, handle: u64, a: [f64; 3], b: [f64; 3]) -> bool {
        let capacity = self.capacity.load(Ordering::Acquire);
        let slots = self.slots.load(Ordering::Acquire);
        if capacity == 0 || slots.is_null() {
            return false;
        }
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

        let index = (ticket & (capacity - 1)) * (SLOTS_PER_ENTRY + 1);
        // SAFETY: `slots` is a leaked allocation of `capacity * (SLOTS+1)` words
        // and `index` is in range by construction.
        let base = unsafe { slots.add(index) };
        // The ticket protocol above guarantees this slot is free; spin only if a
        // consumer is a few instructions behind clearing the previous word.
        let ready = unsafe { &*base.cast::<AtomicU64>() };
        while ready.load(Ordering::Acquire) != 0 {
            std::hint::spin_loop();
        }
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
    pub(crate) fn drain(&self, mut apply: impl FnMut(u64, u64, [f64; 3]) -> bool) {
        let capacity = self.capacity.load(Ordering::Acquire);
        let slots = self.slots.load(Ordering::Acquire);
        if capacity == 0 || slots.is_null() {
            return;
        }
        loop {
            let ticket = self.dequeue.load(Ordering::Acquire);
            if ticket == self.enqueue.load(Ordering::Acquire) {
                break;
            }
            let index = (ticket & (capacity - 1)) * (SLOTS_PER_ENTRY + 1);
            // SAFETY: same leaked allocation as in `push`.
            let base = unsafe { slots.add(index) };
            let ready = unsafe { &*base.cast::<AtomicU64>() };
            while ready.load(Ordering::Acquire) != ticket.wrapping_add(1) as u64 {
                std::hint::spin_loop();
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
            ready.store(0, Ordering::Release);
            self.dequeue
                .store(ticket.wrapping_add(1), Ordering::Release);
            if apply(kind, handle, a) {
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
) -> Option<Bool> {
    let world = unsafe { world_handle_unlocked(world) }?;
    if !world.ingress.is_enabled() {
        return None;
    }
    if !value.iter().all(|component| component.is_finite()) {
        set_error(ERR_INVALID_ARGUMENT, "non-finite body force or torque");
        return Some(Bool::FALSE);
    }
    if world.ingress.push(kind, handle, value, [0.0; 3]) {
        clear_error();
        return Some(Bool::TRUE);
    }
    set_error(
        ERR_CAPACITY,
        "force command ring is full; the command was dropped",
    );
    Some(Bool::FALSE)
}

/// Enable the lock-free ingress with `capacity` slots (rounded up to a power of
/// two).
///
/// While it is enabled, `rigid_body_add_force` / `rigid_body_add_torque` no
/// longer take the world gate: they queue a command that the next `world_step`
/// applies. Disable it to get the immediate, gate-taking behaviour back.
///
/// Returns `FALSE` for a null/stale world or a capacity outside
/// `1..=MPS_INGRESS_MAX_SLOTS`.
///
/// # Safety
/// `world` must be a pointer returned by `world_create` or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_ingress_enable(world: *mut WorldHandle, capacity: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_gate, world)) = (unsafe { crate::rapier::ffi::types::world_mut(world) }) else {
            set_error(ERR_INVALID_ARGUMENT, "world is null or stale");
            return Bool::FALSE;
        };
        if !world.ingress.enable(capacity) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "world_ingress_enable: capacity must be in 1..=MPS_INGRESS_MAX_SLOTS",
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
/// # Safety
/// `world` must be a valid world pointer and must not be stepped concurrently.
#[unsafe(no_mangle)]
pub extern "C" fn world_ingress_disable(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_gate, world)) = (unsafe { crate::rapier::ffi::types::world_mut(world) }) else {
            set_error(ERR_INVALID_ARGUMENT, "world is null or stale");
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
