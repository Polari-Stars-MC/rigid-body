//! Collision/contact-force event collection and dispatch.
//!
//! # Threading model
//!
//! Events flow through three channels, each with its own thread contract:
//!
//! * **Legacy Vec queues** (`collision_events` / `contact_force_events`) —
//!   `Mutex`-protected, safe for arbitrary concurrent access.
//! * **SPSC ring buffers** (`EventRing<T>` inside the `producer_cache`
//!   `UnsafeCell`) — single producer (the physics thread, while inside
//!   `pipeline.step`) / single consumer (the Java drain thread), synchronized
//!   through Release/Acquire atomics on the cursors. The backing buffer is
//!   allocated once at init time and never reallocated while stepping.
//! * **Callback slots** (`CallbackSlot`) — typed function pointers behind a
//!   `Mutex`; dispatch happens on the physics thread.
//!
//! ## Callback re-entrancy contract (read before registering any callback)
//!
//! Event callbacks are dispatched **inside `pipeline.step`, while the physics
//! thread holds the exclusive side of the world gate** (the `RwLock` in
//! `WorldGate`, see `ffi/types.rs`). Therefore a callback MUST NOT call back
//! into any FFI entry that takes the gate: every `query_*` entry takes the
//! shared side, while `world_step`, `rigid_body_set_*`, `world_insert_*`,
//! `joints`, `controller`, `character_body` take the exclusive side.
//!
//! This contract is **enforced, not merely documented**: a nested call on the
//! same world from the thread that already owns the gate is refused with
//! `ERR_UNSUPPORTED` before any lock is taken and before any reference is
//! fabricated. `parking_lot::RwLock` is not re-entrant, so the shared side would
//! block the physics thread behind a queued writer, and the exclusive side would
//! alias the step's live `&mut PhysicsWorld`. Enforced refusal replaced an older
//! "best effort" re-entrancy table that silently produced that aliasing.
//!
//! Safe callback behaviour is limited to: recording the event (e.g. into a
//! Java-side buffer via JNI — do not call back into mps), or pushing into an
//! application-owned queue that is drained *after* `world_step` returns. Ring
//! drains (`world_drain_*_event_ring`, `*_ring_len`, `*_ring_stats`) are safe
//! from callbacks because they only take the drain counter, never the gate.
//!
//! ## External pair-filter and contact-modification hooks (s219)
//!
//! `world_set_contact_pair_filter_callback`,
//! `world_set_intersection_pair_filter_callback` and
//! `world_set_contact_modification_callback` register host callbacks that
//! rapier's `PhysicsHooks` consults from inside `pipeline.step`, on the physics
//! thread, while the exclusive gate is held. They follow the rapier C
//! bindings' contract (`RprPairFilter` / `RprModifyContacts`): the callback
//! receives **POD values only** — packed collider and body handles, world
//! translations, the manifold's numbers — and never a reference into the
//! physics world, so it can neither inspect nor retain engine state. The same
//! enforced re-entrancy rule as for event callbacks applies: a callback that
//! calls back into any gate-taking entry is refused with `ERR_UNSUPPORTED`
//! before a second reference is fabricated.
//!
//! Registration is gate-serialised (exclusive side), so it cannot race a step
//! on another thread; the slots themselves are plain atomics, and no new lock
//! is introduced for the dispatch path. rapier consults a hook only for pairs
//! where at least one collider carries the matching `ActiveHooks` bit, so a
//! registration stamps that bit on every collider of the world: the hook sync
//! at the top of `step_frame` (tracked by `FrameWorkBuffers::hooks_applied_bits`)
//! applies and later clears the bits in one O(n) pass whenever the requirement
//! changes or the collider count does.
//!
//! Init-time-only operations (ring (re-)init, callback registration, dispatch
//! mode changes) take `&mut` to the `UnsafeCell` producer cache and therefore
//! must **not** run concurrently with `world_step`, with each other, **or with
//! an in-flight drain-side call** (`world_drain_*` / `*_ring_len` /
//! `*_ring_stats` / `world_clear_event_rings`). This contract is enforced at
//! runtime: `world_step` raises `state` for its whole duration, drain-side
//! calls raise `drain_active`, and every init-time FFI entry takes
//! `init_guard()` (which checks both); a violation fails with
//! `ERR_UNSUPPORTED` instead of causing undefined behavior. The
//! raw-address→function-pointer transmutes in
//! `collision_callback_from_raw` / `contact_force_callback_from_raw` are a
//! frozen-ABI requirement (Java passes callback addresses as `usize`) and
//! happen exactly once at registration; the caller must pass the address of a
//! function with the exact documented signature.
//!
//! # Verification
//!
//! The SPSC ring logic is covered by unit/integration tests
//! (`mps-test/src/rapier/events.rs`) exercising wrap-around, drop counters and
//! concurrent drain-during-step. For formal model checking of the lock-free
//! cursor protocol, the `EventRing` push/drain pair is small enough to be
//! ported into a loom harness; Miri can validate the `UnsafeCell` accesses
//! under the single-threaded test suite.

use crate::rapier::ffi::types::{world_mut, world_ref};

use parking_lot::{Mutex, RwLock};
use rapier3d::geometry::{CollisionEvent, CollisionEventFlags, ContactPair, SolverFlags};
use rapier3d::prelude::{
    ActiveHooks, ColliderSet, ContactForceEvent, EventHandler, PhysicsHooks, Real, RigidBodyHandle,
    RigidBodySet, Vector,
};
use smallvec::SmallVec;
use std::cell::UnsafeCell;
use std::mem;
use std::sync::atomic::{AtomicPtr, AtomicU8, AtomicU32, AtomicUsize, Ordering};

use crate::rapier::error::{
    ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_UNSUPPORTED, clear_error, ffi_guard,
    set_error,
};
use crate::rapier::ffi::{
    AirDragLaw, Bool, ColliderHandleRaw, CollisionEventRecord, ContactForceEventRecord,
    CoulombFrictionLaw, CustomPhysicsReport, DynamicalFrictionLaw, EddingtonRadiationPressureLaw,
    EventDispatchMode, ExternalForceLaw, JeansEscapeLaw, MAX_OUTPUT_CAPACITY, MonDGravityLaw,
    NewtonGravityLaw, PulsarMagneticDipoleLaw, RigidBodyHandleRaw, SolarWindPressureLaw, Vec3,
    WorldHandle, XrayIrradiationLaw, pack_collider_handle, pack_rigid_body_handle, vec3_finite,
    vec3_from_rapier, vec3_to_rapier,
};

const MAX_EVENT_RECORDS: usize = 16_384;

#[derive(Clone, Debug, Default)]
pub(crate) struct CustomPhysicsState {
    pub(crate) coulomb_friction: Option<CoulombFrictionLaw>,
    pub(crate) air_drag: Option<AirDragLaw>,
    pub(crate) external_force: Option<ExternalForceLaw>,
    pub(crate) newton_gravity: Option<NewtonGravityLaw>,
    pub(crate) last_report: CustomPhysicsReport,
}

#[derive(Default)]
pub(crate) struct CollectingEventHandler {
    collision_events: Mutex<Vec<CollisionEventRecord>>,
    contact_force_events: Mutex<Vec<ContactForceEventRecord>>,
    custom_physics: RwLock<CustomPhysicsState>,
    /// Lock-free producer cache — safe: single-producer (physics thread) writes, drains use atomics.
    producer_cache: UnsafeCell<ProducerCache>,
    /// Runtime contract guard: raised for the whole duration of `world_step`.
    /// Init-time-only FFI calls check it via `init_guard()` and fail with
    /// `ERR_UNSUPPORTED` instead of aliasing the `UnsafeCell` producer cache.
    state: AtomicU8,
    /// Number of drain-side FFI calls (ring drain / len / stats / clear)
    /// currently in flight on this world. Ring (re-)initialization *replaces*
    /// the ring buffers behind the `UnsafeCell`, so it must not run while any
    /// drain-side reader still holds `&*producer_cache.get()` — this counter
    /// closes that init-vs-drain use-after-free window (checked in
    /// [`CollectingEventHandler::init_guard`]).
    drain_active: AtomicUsize,
}

/// RAII guard released when an init-time-only FFI call returns. Created by
/// [`CollectingEventHandler::init_guard`]; while alive, no other init-time
/// call can begin on this world.
pub(crate) struct EventInitGuard<'a> {
    events: &'a CollectingEventHandler,
}

impl Drop for EventInitGuard<'_> {
    fn drop(&mut self) {
        self.events.state.store(0, Ordering::Release);
    }
}

/// RAII guard that marks `world_step` as in-flight; released on scope exit.
pub(crate) struct StepGuard<'a> {
    events: &'a CollectingEventHandler,
}

impl Drop for StepGuard<'_> {
    fn drop(&mut self) {
        self.events.state.store(0, Ordering::Release);
    }
}

/// RAII guard marking one drain-side FFI call as in-flight; released on scope
/// exit. Created by [`CollectingEventHandler::drain_begin`]. While at least
/// one is alive, init-time re-initialization of the rings is rejected by
/// `init_guard()` (it would free/replace the ring buffers being read).
pub(crate) struct DrainGuard<'a> {
    events: &'a CollectingEventHandler,
}

impl Drop for DrainGuard<'_> {
    fn drop(&mut self) {
        self.events.drain_active.fetch_sub(1, Ordering::AcqRel);
    }
}

// SAFETY: CollectingEventHandler is Send + Sync under the following thread
// contract for the `producer_cache` UnsafeCell:
// * Producer: the cache is written (via `UnsafeCell`) only by the single
//   physics thread, and only while it is inside `pipeline.step` (the
//   `EventHandler` callbacks). Dispatch touches atomics (plus a Mutex for the
//   typed callback slots) and pushes into the `EventRing` SPSC rings.
// * Consumer: Java drains the rings from a single thread via explicit FFI
//   calls; drain reads synchronize with the producer through the
//   Release/Acquire atomics inside `EventRing`.
// * Registration and ring (re-)initialization take
//   `&mut *producer_cache.get()` and are therefore **init-time only**. This is
//   enforced at runtime: `world_step` holds `step_active` and every init-time
//   FFI entry must acquire `init_guard()` first; a violation fails with
//   `ERR_UNSUPPORTED` instead of causing undefined behavior — see the `# Safety`
//   docs on the `world_init_*_event_ring` and `world_register_*_callback` FFI
//   functions.
unsafe impl Send for CollectingEventHandler {}
unsafe impl Sync for CollectingEventHandler {}

impl CollectingEventHandler {
    /// Mark `world_step` as in-flight until the returned guard drops. Fails
    /// (returns `None`) if an init-time call currently holds the producer
    /// cache — stepping then would race the init-time `&mut`.
    pub(crate) fn step_guard(&self) -> Option<StepGuard<'_>> {
        self.state
            .compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire)
            .ok()
            .map(|_| StepGuard { events: self })
    }

    /// Begin an init-time-only producer-cache mutation. Fails (returns
    /// `None`) when `world_step` is in flight, another init-time call is
    /// active, **or a drain-side reader is in flight** (re-initializing the
    /// rings would free the buffer that reader holds) — the caller must
    /// report an error instead of touching the `UnsafeCell` producer cache.
    pub(crate) fn init_guard(&self) -> Option<EventInitGuard<'_>> {
        if self.drain_active.load(Ordering::Acquire) != 0 {
            return None;
        }
        self.state
            .compare_exchange(0, 2, Ordering::AcqRel, Ordering::Acquire)
            .ok()
            .map(|_| EventInitGuard { events: self })
    }

    /// Mark one drain-side FFI call (ring drain / len / stats / clear) as
    /// in-flight until the returned guard drops. Init-time re-initialization
    /// checks this counter via `init_guard()`.
    pub(crate) fn drain_begin(&self) -> DrainGuard<'_> {
        self.drain_active.fetch_add(1, Ordering::AcqRel);
        DrainGuard { events: self }
    }

    pub(crate) fn clear(&self) {
        self.collision_events.lock().clear();
        self.contact_force_events.lock().clear();
    }

    pub(crate) fn collision_event_count(&self) -> usize {
        self.collision_events.lock().len()
    }

    pub(crate) fn collision_event(&self, index: usize) -> Option<CollisionEventRecord> {
        self.collision_events.lock().get(index).copied()
    }

    pub(crate) fn collision_events(&self, out: &mut [CollisionEventRecord]) -> u32 {
        let events = self.collision_events.lock();
        let count = out.len().min(events.len());
        out[..count].copy_from_slice(&events[..count]);
        count as u32
    }

    pub(crate) fn contact_force_event_count(&self) -> usize {
        self.contact_force_events.lock().len()
    }

    pub(crate) fn contact_force_event(&self, index: usize) -> Option<ContactForceEventRecord> {
        self.contact_force_events.lock().get(index).copied()
    }

    pub(crate) fn contact_force_events(&self, out: &mut [ContactForceEventRecord]) -> u32 {
        let events = self.contact_force_events.lock();
        let count = out.len().min(events.len());
        out[..count].copy_from_slice(&events[..count]);
        count as u32
    }

    /// B2 snapshot entry point: copy out the current legacy contact-force event queue
    /// (for `world_auto_fracture_from_contact_forces` to consume while holding the gate).
    pub(crate) fn contact_force_event_slice(&self) -> Vec<ContactForceEventRecord> {
        self.contact_force_events.lock().clone()
    }

    /// B2: clear the legacy contact-force event queue after consuming it (single-consumer
    /// semantics — called by `world_auto_fracture_from_contact_forces` once it holds the lock).
    pub(crate) fn clear_contact_forces(&self) {
        self.contact_force_events.lock().clear();
    }

    pub(crate) fn custom_physics(&self) -> CustomPhysicsState {
        self.custom_physics.read().clone()
    }

    pub(crate) fn set_last_custom_physics_report(&self, report: CustomPhysicsReport) {
        self.custom_physics.write().last_report = report;
    }
}

fn push_event<T>(events: &mut Vec<T>, event: T) {
    if events.len() < MAX_EVENT_RECORDS {
        events.push(event);
    }
}

// ---------------------------------------------------------------------------
// Lock-free ring buffer for zero-allocation event caching
// ---------------------------------------------------------------------------

use crate::rapier::ffi::{
    CollisionEventCallback, ContactForceEventCallback, EventCallbackHandle, EventRingBufferStats,
};

/// Single-producer (Rust physics thread), single-consumer (Java drain thread)
/// lock-free ring buffer for event records.
///
/// Thread contract: `push` may only be called from the single physics thread
/// while it is inside `world_step` (the `EventHandler` callbacks). `drain`,
/// `len`, `stats` and `clear` may run on the single consumer thread (the Java
/// drain thread) concurrently with `push` — the two sides synchronize through
/// the Release/Acquire atomics on the read/write cursors. The backing buffer
/// is allocated once at init time and never reallocated while stepping; ring
/// (re-)initialization concurrent with `push` is undefined behavior (see the
/// `# Safety` docs on `world_init_*_event_ring`).
pub(crate) struct EventRing<T> {
    buf: Box<[UnsafeCell<T>]>,
    write: AtomicU32,
    read: AtomicU32,
    dropped: AtomicU32,
}

// SAFETY: SPSC ring buffer — single producer (physics thread during
// `world_step`), single consumer (Java drain thread). The producer writes a
// slot and then publishes it with a Release store to `write`; the consumer
// loads `write` with Acquire before copying slots out, and publishes its
// progress with a Release store to `read` which the producer reads with
// Acquire. The `UnsafeCell` buffer is never reallocated after init, so the
// two sides never touch the same slot concurrently. `T: Send` is required
// because record copies cross from the producer thread to the consumer.
unsafe impl<T: Send> Send for EventRing<T> {}
unsafe impl<T: Send> Sync for EventRing<T> {}

impl<T: Copy + Default> std::fmt::Debug for EventRing<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("EventRing")
            .field("len", &self.len())
            .finish()
    }
}

impl<T: Copy + Default> EventRing<T> {
    fn new(capacity: u32) -> Self {
        let cap = capacity.clamp(1, MAX_OUTPUT_CAPACITY) as usize;
        Self {
            buf: (0..cap).map(|_| UnsafeCell::new(T::default())).collect(),
            write: AtomicU32::new(0),
            read: AtomicU32::new(0),
            dropped: AtomicU32::new(0),
        }
    }

    // Wrap at exactly two laps so every capacity has continuous slot indices
    // and the extra lap distinguishes full from empty. MAX_OUTPUT_CAPACITY
    // keeps cursor + count well below u32::MAX.
    fn advance(&self, cursor: u32, count: u32) -> u32 {
        let period = 2 * self.buf.len() as u32;
        let next = cursor + count;
        if next >= period { next - period } else { next }
    }

    fn distance(&self, write: u32, read: u32) -> u32 {
        if write >= read {
            write - read
        } else {
            write + 2 * self.buf.len() as u32 - read
        }
    }

    /// Push one event. Called from the physics thread (producer).
    fn push(&self, event: T) {
        let cap = self.buf.len() as u32;
        let w = self.write.load(Ordering::Relaxed);
        let r = self.read.load(Ordering::Acquire);
        if self.distance(w, r) >= cap {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return;
        }
        // SAFETY: single producer — only the physics thread writes.
        unsafe {
            *self.buf[(w % cap) as usize].get() = event;
        }
        self.write.store(self.advance(w, 1), Ordering::Release);
    }

    /// Drain up to `out.len()` events. Returns the number actually drained.
    fn drain(&self, out: &mut [T]) -> u32 {
        let cap = self.buf.len() as u32;
        let r = self.read.load(Ordering::Relaxed);
        let w = self.write.load(Ordering::Acquire);
        let avail = self.distance(w, r).min(cap);
        let count = avail.min(out.len() as u32);
        // SAFETY: single consumer reads from indices that the producer has
        // finished writing to (Release/Acquire ordering guarantees visibility).
        for i in 0..count {
            out[i as usize] = unsafe { *self.buf[((r + i) % cap) as usize].get() };
        }
        self.read.store(self.advance(r, count), Ordering::Release);
        count
    }

    fn len(&self) -> u32 {
        let w = self.write.load(Ordering::Acquire);
        let r = self.read.load(Ordering::Relaxed);
        self.distance(w, r).min(self.buf.len() as u32)
    }

    fn stats(&self) -> EventRingBufferStats {
        let cap = self.buf.len() as u32;
        let w = self.write.load(Ordering::Relaxed);
        let r = self.read.load(Ordering::Relaxed);
        let avail = self.distance(w, r);
        EventRingBufferStats {
            capacity: cap,
            len: avail.min(cap),
            dropped: self.dropped.load(Ordering::Relaxed),
            wrapped: Bool::from(avail > cap),
        }
    }

    fn clear(&self) {
        let w = self.write.load(Ordering::Relaxed);
        self.read.store(w, Ordering::Release);
        self.dropped.store(0, Ordering::Relaxed);
    }
}

/// Ring buffer for `CollisionEventRecord`. See `EventRing` for the SPSC
/// thread contract.
pub(crate) type CollisionEventRing = EventRing<CollisionEventRecord>;

/// Ring buffer for `ContactForceEventRecord`. See `EventRing` for the SPSC
/// thread contract.
pub(crate) type ContactForceEventRing = EventRing<ContactForceEventRecord>;

// ---------------------------------------------------------------------------
// Callback registry — init-time registration, zero per-frame lookup
// ---------------------------------------------------------------------------

/// Typed collision-event callback function (non-null form of
/// `CollisionEventCallback`).
type CollisionEventFn = unsafe extern "C" fn(
    world: *const std::ffi::c_void,
    event: *const CollisionEventRecord,
    user_data: *mut std::ffi::c_void,
);

/// Typed contact-force-event callback function.
type ContactForceEventFn = unsafe extern "C" fn(
    world: *const std::ffi::c_void,
    event: *const ContactForceEventRecord,
    user_data: *mut std::ffi::c_void,
);

/// Convert a raw FFI `usize` into a typed collision callback.
///
/// FFI contract: `raw` must be `0` (meaning "unset") or the address of a
/// function with the exact `CollisionEventFn` signature
/// (`unsafe extern "C" fn(*const c_void, *const CollisionEventRecord, *mut c_void)`),
/// provided by the native caller and valid for the whole registration
/// lifetime. The raw-to-typed conversion happens exactly once, here, at
/// registration.
fn collision_callback_from_raw(raw: usize) -> CollisionEventCallback {
    if raw == 0 {
        None
    } else {
        // SAFETY: FFI contract (see fn docs) — the caller passed the address
        // of a function with this exact signature. A raw address cannot be
        // validated beyond the non-zero check above; a wrong signature or a
        // dangling address is caller error and invokes UB at dispatch time.
        Some(unsafe { mem::transmute::<usize, CollisionEventFn>(raw) })
    }
}

/// Convert a raw FFI `usize` into a typed contact-force callback.
///
/// Same FFI contract as `collision_callback_from_raw`: `0` means "unset",
/// otherwise `raw` must be the address of a function with the exact
/// `ContactForceEventFn` signature
/// (`unsafe extern "C" fn(*const c_void, *const ContactForceEventRecord, *mut c_void)`).
fn contact_force_callback_from_raw(raw: usize) -> ContactForceEventCallback {
    if raw == 0 {
        None
    } else {
        // SAFETY: FFI contract (see fn docs) — the caller passed the address
        // of a function with this exact signature. A raw address cannot be
        // validated beyond the non-zero check above; a wrong signature or a
        // dangling address is caller error and invokes UB at dispatch time.
        Some(unsafe { mem::transmute::<usize, ContactForceEventFn>(raw) })
    }
}

/// Registered callback + ring buffer pair for a single event type.
struct CallbackSlot<F> {
    /// Typed callback (None → unset).  Stored as the typed `Option<fn>` so the
    /// dispatch hot path never re-transmutes a raw integer.
    cb: Mutex<Option<F>>,
    user_data: std::sync::atomic::AtomicUsize, // opaque pointer, atomic
    handle: std::sync::atomic::AtomicU64,      // monotonically increasing handle
}

impl<F> Default for CallbackSlot<F> {
    fn default() -> Self {
        Self {
            cb: Mutex::new(None),
            user_data: std::sync::atomic::AtomicUsize::new(0),
            handle: std::sync::atomic::AtomicU64::new(0),
        }
    }
}

#[derive(Default)]
struct ProducerCache {
    collisions: Option<CollisionEventRing>,
    contact_forces: Option<ContactForceEventRing>,
    collision_cb: CallbackSlot<CollisionEventFn>,
    contact_force_cb: CallbackSlot<ContactForceEventFn>,
    /// Raw `*const WorldHandle` of the owning world, captured at callback
    /// registration so dispatch passes the real world pointer (not null).
    world_ptr: AtomicUsize,
    dispatch_mode: std::sync::atomic::AtomicU32, // atomic: 0=Poll, 1=Callback, 2=Both
    next_handle: std::sync::atomic::AtomicU64,
}

impl ProducerCache {
    fn dispatch_mode(&self) -> EventDispatchMode {
        match self.dispatch_mode.load(Ordering::Acquire) {
            1 => EventDispatchMode::Callback,
            2 => EventDispatchMode::Both,
            _ => EventDispatchMode::Poll,
        }
    }

    fn dispatch_collision(&self, record: CollisionEventRecord) {
        let mode = self.dispatch_mode();
        match mode {
            EventDispatchMode::Poll => {} // legacy Vec handles this
            EventDispatchMode::Callback | EventDispatchMode::Both => {
                let cb = *self.collision_cb.cb.lock();
                if let Some(f) = cb {
                    let world = self.world_ptr.load(Ordering::Acquire) as *const std::ffi::c_void;
                    // SAFETY: `f` was registered as a valid `CollisionEventFn`;
                    // `world` is the owning world's handle captured at
                    // registration; `record` outlives the call.
                    unsafe {
                        f(
                            world,
                            &record as *const _,
                            self.collision_cb.user_data.load(Ordering::Acquire)
                                as *mut std::ffi::c_void,
                        );
                    }
                }
            }
        }
        if event_dispatch_has_poll(mode)
            && let Some(ref ring) = self.collisions
        {
            ring.push(record);
        }
    }

    fn dispatch_contact_force(&self, record: ContactForceEventRecord) {
        let mode = self.dispatch_mode();
        match mode {
            EventDispatchMode::Poll => {}
            EventDispatchMode::Callback | EventDispatchMode::Both => {
                let cb = *self.contact_force_cb.cb.lock();
                if let Some(f) = cb {
                    let world = self.world_ptr.load(Ordering::Acquire) as *const std::ffi::c_void;
                    // SAFETY: `f` was registered as a valid `ContactForceEventFn`;
                    // `world` is the owning world's handle captured at
                    // registration; `record` outlives the call.
                    unsafe {
                        f(
                            world,
                            &record as *const _,
                            self.contact_force_cb.user_data.load(Ordering::Acquire)
                                as *mut std::ffi::c_void,
                        );
                    }
                }
            }
        }
        if event_dispatch_has_poll(mode)
            && let Some(ref ring) = self.contact_forces
        {
            ring.push(record);
        }
    }
}

fn event_dispatch_has_poll(mode: EventDispatchMode) -> bool {
    matches!(mode, EventDispatchMode::Poll | EventDispatchMode::Both)
}

impl EventHandler for CollectingEventHandler {
    fn handle_collision_event(
        &self,
        _bodies: &RigidBodySet,
        _colliders: &ColliderSet,
        event: CollisionEvent,
        _contact_pair: Option<&ContactPair>,
    ) {
        let record = match event {
            CollisionEvent::Started(h1, h2, flags) => CollisionEventRecord {
                started: Bool::TRUE,
                collider1: pack_collider_handle(h1),
                collider2: pack_collider_handle(h2),
                sensor: flags.contains(CollisionEventFlags::SENSOR).into(),
                removed: flags.contains(CollisionEventFlags::REMOVED).into(),
            },
            CollisionEvent::Stopped(h1, h2, flags) => CollisionEventRecord {
                started: Bool::FALSE,
                collider1: pack_collider_handle(h1),
                collider2: pack_collider_handle(h2),
                sensor: flags.contains(CollisionEventFlags::SENSOR).into(),
                removed: flags.contains(CollisionEventFlags::REMOVED).into(),
            },
        };

        // Always push to the legacy Vec for backward compatibility.
        push_event(&mut self.collision_events.lock(), record);

        // P4 fix: lock-free dispatch via UnsafeCell (single producer during step)
        let pc = unsafe { &*self.producer_cache.get() };
        pc.dispatch_collision(record);
    }

    fn handle_contact_force_event(
        &self,
        dt: Real,
        _bodies: &RigidBodySet,
        _colliders: &ColliderSet,
        contact_pair: &ContactPair,
        total_force_magnitude: Real,
    ) {
        let event = ContactForceEvent::from_contact_pair(dt, contact_pair, total_force_magnitude);
        let record = ContactForceEventRecord {
            collider1: pack_collider_handle(event.collider1),
            collider2: pack_collider_handle(event.collider2),
            total_force: vec3_from_rapier(event.total_force),
            total_force_magnitude: event.total_force_magnitude,
            max_force_direction: vec3_from_rapier(event.max_force_direction),
            max_force_magnitude: event.max_force_magnitude,
        };

        push_event(&mut self.contact_force_events.lock(), record);

        // P4 fix: lock-free dispatch
        let pc = unsafe { &*self.producer_cache.get() };
        pc.dispatch_contact_force(record);
    }

    /// Upstream v0.36 soft-body tear events. This project uses its own soft-body
    /// system (`rapier3d::dynamics::soft_body_fork`), never upstream's
    /// `SoftBodySet`, so no tear event can reach this handler.
    fn handle_soft_body_tear_event(
        &self,
        _soft_bodies: &rapier3d::prelude::SoftBodySet,
        _event: &rapier3d::prelude::SoftBodyTearEvent,
    ) {
    }
}

/// Typed external pair-filter callback. The contact-pair filter and the
/// intersection-pair filter share this shape, exactly like the rapier C
/// bindings' `RprPairFilter`.
///
/// Return convention (mirrors `RprPairFilter`):
///
/// * `v < 0` — reject the pair. A contact pair is skipped entirely (the
///   narrow phase computes nothing, so it produces no collision or
///   contact-force events either); an intersection pair is not computed.
/// * `v == 0` — a contact pair is detected with `SolverFlags::empty()`:
///   contacts are reported (events fire) but the solver ignores them. For an
///   intersection pair this rejects it (`> 0` accepts, matching
///   `filter_intersection_pair`'s own `bool`).
/// * `v > 0` — accept: a contact pair computes
///   `SolverFlags::COMPUTE_RIGID_IMPULSES`, an intersection pair is computed.
///
/// The callback sees POD values only: two packed collider handles, two packed
/// body handles (`0` when the collider has no parent body) and the two body
/// translations (a null pointer when the collider has no parent body). No
/// reference into the physics world crosses the boundary, so the callback can
/// neither inspect nor retain engine state.
type PairFilterFn = unsafe extern "C" fn(
    user_data: *mut std::ffi::c_void,
    collider1: ColliderHandleRaw,
    collider2: ColliderHandleRaw,
    rigid_body1: RigidBodyHandleRaw,
    rigid_body2: RigidBodyHandleRaw,
    position1: *const Vec3,
    position2: *const Vec3,
) -> i32;

/// Typed external contact-modification callback, mirroring the rapier C
/// bindings' `RprModifyContacts`: it receives the manifold's aggregate values
/// as POD numbers and may write replacements back through the out pointers
/// before the solver runs. A field the callback does not touch keeps the value
/// it was called with (which already includes the internal Coulomb law's
/// friction when that law is enabled).
///
/// * `normal` — world-space contact normal (normalized on read-back).
/// * `friction` / `restitution` — combined coefficients; must stay finite and
///   non-negative to be applied.
/// * `manifold_user_data` — the per-manifold persistent `u32` slot rapier keeps
///   between steps, which is how a stateful hook (a one-way platform)
///   remembers its decision.
/// * `discard_contacts` — set to `Bool::TRUE` to drop every solver contact of
///   this manifold.
type ContactModificationFn = unsafe extern "C" fn(
    user_data: *mut std::ffi::c_void,
    collider1: ColliderHandleRaw,
    collider2: ColliderHandleRaw,
    rigid_body1: RigidBodyHandleRaw,
    rigid_body2: RigidBodyHandleRaw,
    contact_count: u32,
    penetration: f64,
    normal: *mut Vec3,
    friction: *mut f64,
    restitution: *mut f64,
    manifold_user_data: *mut u32,
    discard_contacts: *mut Bool,
);

/// Convert a raw FFI `usize` into a typed pair-filter callback.
///
/// FFI contract: `raw` must be `0` (meaning "unset") or the address of a
/// function with the exact `PairFilterFn` signature, provided by the native
/// caller and valid for the whole registration lifetime. The raw-to-typed
/// conversion happens exactly once, here, at registration.
fn pair_filter_callback_from_raw(raw: usize) -> Option<PairFilterFn> {
    if raw == 0 {
        None
    } else {
        // SAFETY: FFI contract (see fn docs) — the caller passed the address
        // of a function with this exact signature. A raw address cannot be
        // validated beyond the non-zero check above; a wrong signature or a
        // dangling address is caller error and invokes UB at dispatch time.
        Some(unsafe { mem::transmute::<usize, PairFilterFn>(raw) })
    }
}

/// Convert a raw FFI `usize` into a typed contact-modification callback.
///
/// Same FFI contract as `pair_filter_callback_from_raw`: `0` means "unset",
/// otherwise `raw` must be the address of a function with the exact
/// `ContactModificationFn` signature.
fn contact_modification_callback_from_raw(raw: usize) -> Option<ContactModificationFn> {
    if raw == 0 {
        None
    } else {
        // SAFETY: FFI contract (see `pair_filter_callback_from_raw`).
        Some(unsafe { mem::transmute::<usize, ContactModificationFn>(raw) })
    }
}

/// Lock-free slot holding one registered external hook callback plus its
/// opaque `user_data`.
///
/// Registration happens under the exclusive world gate (outside `world_step`
/// and outside any drain-side call), and the physics thread only ever *loads*
/// the slot while stepping, so the Release/Acquire pair on `callback` is the
/// whole synchronization — no lock guards this slot, in line with the
/// "no new locks" rule for the step's concurrency structure.
#[derive(Default)]
struct HookSlot {
    /// Address of the registered function (null = unset). The slot stores the
    /// typed function's own address — not the caller's raw `usize` — so the
    /// untrusted raw-to-typed conversion stays in the registration entry
    /// (exactly once) and the dispatch side only moves a pointer.
    callback: AtomicPtr<std::ffi::c_void>,
    /// Opaque owner pointer, stored *before* `callback` so a dispatch that
    /// observes the new callback (Acquire) also observes the new user data.
    user_data: AtomicUsize,
}

impl HookSlot {
    /// Register `raw` (0 = unset) with its opaque user data.
    fn register<F>(
        &self,
        raw: usize,
        user_data: usize,
        from_raw: impl FnOnce(usize) -> Option<F>,
        as_address: impl FnOnce(F) -> *mut std::ffi::c_void,
    ) {
        self.user_data.store(user_data, Ordering::Release);
        let address = match from_raw(raw) {
            Some(f) => as_address(f),
            None => std::ptr::null_mut(),
        };
        self.callback.store(address, Ordering::Release);
    }

    /// Unregister: a plain null store. An unset slot is never dispatched, so
    /// `user_data` may keep its last value until the next registration.
    fn unregister(&self) {
        self.callback.store(std::ptr::null_mut(), Ordering::Release);
    }

    /// The registered address and its user data, or `None` when unset.
    fn load(&self) -> Option<(*mut std::ffi::c_void, usize)> {
        let address = self.callback.load(Ordering::Acquire);
        if address.is_null() {
            return None;
        }
        Some((address, self.user_data.load(Ordering::Acquire)))
    }

    /// Whether a callback is registered.
    fn is_set(&self) -> bool {
        !self.callback.load(Ordering::Acquire).is_null()
    }
}

/// POD snapshot of a rapier `PairFilterContext`, built once per callback and
/// valid for the duration of that call only. Every field is a plain number or
/// a pointer to one; no engine reference is exposed.
struct PairFilterView {
    collider1: ColliderHandleRaw,
    collider2: ColliderHandleRaw,
    rigid_body1: RigidBodyHandleRaw,
    rigid_body2: RigidBodyHandleRaw,
    position1: Vec3,
    position2: Vec3,
    has_position1: bool,
    has_position2: bool,
}

impl PairFilterView {
    /// Copy the POD fields out of the live filter context. Body translation
    /// reads go through `RigidBodySet::get`, which only borrows the engine for
    /// the duration of the copy.
    fn from_context(context: &rapier3d::prelude::PairFilterContext) -> Self {
        let position = |handle: Option<RigidBodyHandle>| -> (Vec3, bool) {
            handle
                .and_then(|h| context.bodies.get(h))
                .map_or((Vec3::default(), false), |body| {
                    (vec3_from_rapier(body.translation()), true)
                })
        };
        let (position1, has_position1) = position(context.rigid_body1);
        let (position2, has_position2) = position(context.rigid_body2);
        Self {
            collider1: pack_collider_handle(context.collider1),
            collider2: pack_collider_handle(context.collider2),
            rigid_body1: context.rigid_body1.map(pack_rigid_body_handle).unwrap_or(0),
            rigid_body2: context.rigid_body2.map(pack_rigid_body_handle).unwrap_or(0),
            position1,
            position2,
            has_position1,
            has_position2,
        }
    }

    fn position1_ptr(&self) -> *const Vec3 {
        if self.has_position1 {
            &self.position1 as *const Vec3
        } else {
            std::ptr::null()
        }
    }

    fn position2_ptr(&self) -> *const Vec3 {
        if self.has_position2 {
            &self.position2 as *const Vec3
        } else {
            std::ptr::null()
        }
    }
}

/// POD snapshot of the manifold handed to `modify_solver_contacts`, carrying
/// the values the external callback may edit. Valid for the duration of the
/// call; `apply_to` writes the validated edits back.
struct ContactModificationView {
    collider1: ColliderHandleRaw,
    collider2: ColliderHandleRaw,
    rigid_body1: RigidBodyHandleRaw,
    rigid_body2: RigidBodyHandleRaw,
    contact_count: u32,
    /// Deepest solver-contact separation; negative while the shapes overlap.
    penetration: f64,
    normal: Vec3,
    friction: f64,
    restitution: f64,
    user_data: u32,
    discard_contacts: Bool,
}

impl ContactModificationView {
    /// Copy the POD fields out of the live manifold. The pair's packed handles
    /// are read from the context *before* `rigid_mut` borrows it, so the
    /// caller passes them in as plain values.
    fn from_manifold(
        rigid: &rapier3d::prelude::ModifiableManifold<'_>,
        collider1: ColliderHandleRaw,
        collider2: ColliderHandleRaw,
        rigid_body1: RigidBodyHandleRaw,
        rigid_body2: RigidBodyHandleRaw,
    ) -> Self {
        let mut contact_count = 0u32;
        let mut penetration = 0.0f64;
        for contact in rigid.solver_contacts.iter() {
            contact_count += 1;
            if contact_count == 1 || contact.dist < penetration {
                penetration = contact.dist;
            }
        }
        Self {
            collider1,
            collider2,
            rigid_body1,
            rigid_body2,
            contact_count,
            penetration,
            normal: vec3_from_rapier(*rigid.normal),
            friction: *rigid.friction,
            restitution: *rigid.restitution,
            user_data: *rigid.user_data,
            discard_contacts: Bool::FALSE,
        }
    }

    /// Apply the callback's edits back into the manifold. Invalid values
    /// leave the manifold unchanged, exactly like the rapier C bindings.
    fn apply_to(self, rigid: &mut rapier3d::prelude::ModifiableManifold<'_>) {
        let length_squared = self.normal.x * self.normal.x
            + self.normal.y * self.normal.y
            + self.normal.z * self.normal.z;
        if vec3_finite(self.normal) && length_squared > 1.0e-20 {
            *rigid.normal = vec3_to_rapier(self.normal) / length_squared.sqrt();
        }
        if self.friction.is_finite() && self.friction >= 0.0 {
            *rigid.friction = self.friction;
        }
        if self.restitution.is_finite() && self.restitution >= 0.0 {
            *rigid.restitution = self.restitution;
        }
        *rigid.user_data = self.user_data;
        if self.discard_contacts.0 != 0 {
            rigid.solver_contacts.clear();
        }
    }
}

#[derive(Default)]
pub(crate) struct CallbackPhysicsHooks {
    custom_physics: std::sync::Arc<CollectingEventHandler>,
    /// External contact-pair filter (unset → default behaviour).
    contact_pair_filter: HookSlot,
    /// External intersection-pair filter (unset → default behaviour).
    intersection_pair_filter: HookSlot,
    /// External contact-modification callback (unset → internal Coulomb law
    /// only, which is the pre-s219 behaviour).
    contact_modification: HookSlot,
}

impl CallbackPhysicsHooks {
    pub(crate) fn new(custom_physics: std::sync::Arc<CollectingEventHandler>) -> Self {
        Self {
            custom_physics,
            ..Default::default()
        }
    }

    /// Register (or clear, with `callback == 0`) the external contact-pair
    /// filter. Takes `&self`: the slots are atomics, so a registration needs no
    /// `&mut` on the hooks object.
    pub(crate) fn set_contact_pair_filter(&self, callback: usize, user_data: usize) {
        self.contact_pair_filter.register(
            callback,
            user_data,
            pair_filter_callback_from_raw,
            |f| f as usize as *mut std::ffi::c_void,
        );
    }

    /// Register (or clear) the external intersection-pair filter.
    pub(crate) fn set_intersection_pair_filter(&self, callback: usize, user_data: usize) {
        self.intersection_pair_filter.register(
            callback,
            user_data,
            pair_filter_callback_from_raw,
            |f| f as usize as *mut std::ffi::c_void,
        );
    }

    /// Register (or clear) the external contact-modification callback.
    pub(crate) fn set_contact_modification(&self, callback: usize, user_data: usize) {
        self.contact_modification.register(
            callback,
            user_data,
            contact_modification_callback_from_raw,
            |f| f as usize as *mut std::ffi::c_void,
        );
    }

    /// Unregister the external contact-pair filter.
    pub(crate) fn clear_contact_pair_filter(&self) {
        self.contact_pair_filter.unregister();
    }

    /// Unregister the external intersection-pair filter.
    pub(crate) fn clear_intersection_pair_filter(&self) {
        self.intersection_pair_filter.unregister();
    }

    /// Unregister the external contact-modification callback.
    pub(crate) fn clear_contact_modification(&self) {
        self.contact_modification.unregister();
    }

    /// The `ActiveHooks` bits every collider of the owning world must carry
    /// for the registered hooks to fire: rapier consults `filter_contact_pair`,
    /// `filter_intersection_pair` and `modify_solver_contacts` only for pairs
    /// where at least one collider has the matching bit in its `active_hooks`.
    ///
    /// `coulomb_active` folds in the internal Coulomb friction law, whose
    /// `MODIFY_SOLVER_CONTACTS` bit shares this channel. The result is a plain
    /// value derived from the atomic slots: no lock, no mutation.
    pub(crate) fn required_active_hooks(&self, coulomb_active: bool) -> ActiveHooks {
        let mut bits = ActiveHooks::empty();
        if self.contact_pair_filter.is_set() {
            bits |= ActiveHooks::FILTER_CONTACT_PAIRS;
        }
        if self.intersection_pair_filter.is_set() {
            bits |= ActiveHooks::FILTER_INTERSECTION_PAIR;
        }
        if coulomb_active || self.contact_modification.is_set() {
            bits |= ActiveHooks::MODIFY_SOLVER_CONTACTS;
        }
        bits
    }

    /// Internal Coulomb friction law. The body of the pre-s219
    /// `modify_solver_contacts`, extracted unchanged so the external callback
    /// can run after it (the law keeps applying when nothing is registered).
    fn apply_coulomb_friction(&self, context: &mut rapier3d::prelude::ContactModificationContext) {
        let Some(law) = self.custom_physics.custom_physics().coulomb_friction else {
            return;
        };
        if law.enabled.0 == 0 {
            return;
        }

        let static_mu = law.static_coefficient.max(0.0);
        let dynamic_mu = law.dynamic_coefficient.max(0.0);
        let threshold = law.velocity_threshold.max(0.0);
        let relative_velocity = match (context.rigid_body1, context.rigid_body2) {
            (Some(rb1), Some(rb2)) => {
                let v1 = context
                    .bodies
                    .get(rb1)
                    .map(|body| body.linvel())
                    .unwrap_or(Vector::ZERO);
                let v2 = context
                    .bodies
                    .get(rb2)
                    .map(|body| body.linvel())
                    .unwrap_or(Vector::ZERO);
                v1 - v2
            }
            (Some(rb1), None) => context
                .bodies
                .get(rb1)
                .map(|body| body.linvel())
                .unwrap_or(Vector::ZERO),
            (None, Some(rb2)) => -context
                .bodies
                .get(rb2)
                .map(|body| body.linvel())
                .unwrap_or(Vector::ZERO),
            (None, None) => Vector::ZERO,
        };
        // rapier3d 0.36 moved the rigid-contact fields (`normal`, `friction`, …)
        // behind `ContactModificationContext::rigid_mut()`: a pair of two soft
        // surfaces has no manifold, and this project never produces those, so
        // `None` here means there is nothing to modify.
        let Some(rigid) = context.rigid_mut() else {
            return;
        };
        let normal_speed = relative_velocity.dot(*rigid.normal);
        let tangential_speed = (relative_velocity - *rigid.normal * normal_speed).length();
        let friction = if tangential_speed <= threshold {
            static_mu
        } else {
            dynamic_mu
        };
        // One value per manifold: it applies to every solver contact below.
        *rigid.friction = friction;
    }
}

impl PhysicsHooks for CallbackPhysicsHooks {
    fn filter_contact_pair(
        &self,
        context: &rapier3d::prelude::PairFilterContext,
    ) -> Option<SolverFlags> {
        let Some((address, user_data)) = self.contact_pair_filter.load() else {
            return Some(SolverFlags::COMPUTE_RIGID_IMPULSES);
        };
        // SAFETY: only `HookSlot::register` stores a `PairFilterFn` address in
        // this slot, and the registration entry documents that the callback
        // must stay valid while registered. The null check above rejects the
        // unset slot before any transmute.
        let filter: PairFilterFn =
            unsafe { mem::transmute::<*mut std::ffi::c_void, PairFilterFn>(address) };
        let view = PairFilterView::from_context(context);
        let result = unsafe {
            filter(
                user_data as *mut std::ffi::c_void,
                view.collider1,
                view.collider2,
                view.rigid_body1,
                view.rigid_body2,
                view.position1_ptr(),
                view.position2_ptr(),
            )
        };
        match result {
            v if v < 0 => None,
            0 => Some(SolverFlags::empty()),
            _ => Some(SolverFlags::COMPUTE_RIGID_IMPULSES),
        }
    }

    fn filter_intersection_pair(&self, context: &rapier3d::prelude::PairFilterContext) -> bool {
        let Some((address, user_data)) = self.intersection_pair_filter.load() else {
            return true;
        };
        // SAFETY: see `filter_contact_pair`.
        let filter: PairFilterFn =
            unsafe { mem::transmute::<*mut std::ffi::c_void, PairFilterFn>(address) };
        let view = PairFilterView::from_context(context);
        let result = unsafe {
            filter(
                user_data as *mut std::ffi::c_void,
                view.collider1,
                view.collider2,
                view.rigid_body1,
                view.rigid_body2,
                view.position1_ptr(),
                view.position2_ptr(),
            )
        };
        result > 0
    }

    fn modify_solver_contacts(&self, context: &mut rapier3d::prelude::ContactModificationContext) {
        // 1. Internal Coulomb friction law (unchanged behaviour).
        self.apply_coulomb_friction(context);

        // 2. External contact-modification callback (s219).
        let Some((address, user_data)) = self.contact_modification.load() else {
            return;
        };
        // Two soft surfaces have no rigid manifold; this project never produces
        // those pairs, so there is nothing to hand the callback. The packed
        // handles are copied out of the context before `rigid_mut` borrows it.
        let (collider1, collider2, rigid_body1, rigid_body2) = (
            pack_collider_handle(context.collider1),
            pack_collider_handle(context.collider2),
            context.rigid_body1.map(pack_rigid_body_handle).unwrap_or(0),
            context.rigid_body2.map(pack_rigid_body_handle).unwrap_or(0),
        );
        let Some(rigid) = context.rigid_mut() else {
            return;
        };
        let mut view = ContactModificationView::from_manifold(
            rigid,
            collider1,
            collider2,
            rigid_body1,
            rigid_body2,
        );
        // SAFETY: only `HookSlot::register` stores a `ContactModificationFn`
        // address in this slot, and the callback must stay valid while
        // registered. The out pointers are locals of `view`, alive for the
        // whole call; the callback receives copies, never a borrow.
        let modify: ContactModificationFn =
            unsafe { mem::transmute::<*mut std::ffi::c_void, ContactModificationFn>(address) };
        unsafe {
            modify(
                user_data as *mut std::ffi::c_void,
                view.collider1,
                view.collider2,
                view.rigid_body1,
                view.rigid_body2,
                view.contact_count,
                view.penetration,
                &mut view.normal as *mut Vec3,
                &mut view.friction as *mut f64,
                &mut view.restitution as *mut f64,
                &mut view.user_data as *mut u32,
                &mut view.discard_contacts as *mut Bool,
            );
        }
        view.apply_to(rigid);
    }
}

fn coulomb_law_valid(law: CoulombFrictionLaw) -> bool {
    law.static_coefficient.is_finite()
        && law.dynamic_coefficient.is_finite()
        && law.velocity_threshold.is_finite()
        && law.static_coefficient >= 0.0
        && law.dynamic_coefficient >= 0.0
        && law.velocity_threshold >= 0.0
}

fn air_drag_law_valid(law: AirDragLaw) -> bool {
    vec3_finite(law.fluid_velocity)
        && law.density.is_finite()
        && law.dynamic_viscosity.is_finite()
        && law.characteristic_length.is_finite()
        && law.reference_area.is_finite()
        && law.drag_coefficient.is_finite()
        && law.reynolds_stokes_limit.is_finite()
        && law.density >= 0.0
        && law.dynamic_viscosity > 0.0
        && law.characteristic_length > 0.0
        && law.reference_area >= 0.0
        && law.drag_coefficient >= 0.0
        && law.reynolds_stokes_limit >= 0.0
}

fn external_force_law_valid(law: ExternalForceLaw) -> bool {
    vec3_finite(law.buoyancy_gravity)
        && vec3_finite(law.electric_field)
        && vec3_finite(law.magnetic_field)
        && vec3_finite(law.spring_anchor)
        && vec3_finite(law.gravity_source)
        && law.fluid_density.is_finite()
        && law.displaced_volume.is_finite()
        && law.charge.is_finite()
        && law.spring_stiffness.is_finite()
        && law.spring_damping.is_finite()
        && law.gravitational_parameter.is_finite()
        && law.fluid_density >= 0.0
        && law.displaced_volume >= 0.0
        && law.spring_stiffness >= 0.0
        && law.spring_damping >= 0.0
        && law.gravitational_parameter >= 0.0
}

pub struct PendingForce {
    pub(crate) handle: rapier3d::prelude::RigidBodyHandle,
    pub(crate) force: Vector,
    pub(crate) source: crate::rapier::forces::ForceLawType,
}

/// Facade-based wrapper: applies custom external forces (buoyancy, EM, spring,
/// point gravity) through the facade so the frame-log captures them with
/// correct ForceLawType tags.
///
/// This is a temporary shim — once all force sources are registered as ForceLaw
/// impls, this function will be removed.
pub(crate) fn apply_custom_external_forces_with_facade(
    custom: &CustomPhysicsState,
    facade: &mut crate::rapier::forces::ForceFacade<'_>,
) {
    let Some(external_force) = custom
        .external_force
        .filter(|law| law.enabled.0 != 0 && external_force_law_valid(*law))
    else {
        return;
    };

    use crate::rapier::forces::ForceLawType;

    // Pre-compute constants
    let buoyancy_force_vec = external_force.buoyancy_enabled.0.ne(&0).then(|| {
        -vec3_to_rapier(external_force.buoyancy_gravity)
            * (external_force.fluid_density * external_force.displaced_volume)
    });
    let em_electric_vec = external_force
        .electromagnetic_enabled
        .0
        .ne(&0)
        .then(|| vec3_to_rapier(external_force.electric_field) * external_force.charge);
    let em_magnetic_vec = external_force
        .electromagnetic_enabled
        .0
        .ne(&0)
        .then(|| vec3_to_rapier(external_force.magnetic_field));
    let em_charge = external_force
        .electromagnetic_enabled
        .0
        .ne(&0)
        .then_some(external_force.charge);
    let spring_anchor = external_force
        .elastic_enabled
        .0
        .ne(&0)
        .then(|| vec3_to_rapier(external_force.spring_anchor));
    let spring_k = external_force
        .elastic_enabled
        .0
        .ne(&0)
        .then_some(external_force.spring_stiffness);
    let spring_d = external_force
        .elastic_enabled
        .0
        .ne(&0)
        .then_some(external_force.spring_damping);
    let gravity_source = external_force
        .gravity_enabled
        .0
        .ne(&0)
        .then(|| vec3_to_rapier(external_force.gravity_source));
    let grav_param = external_force
        .gravity_enabled
        .0
        .ne(&0)
        .then_some(external_force.gravitational_parameter);

    // Phase 1: compute forces (immutable body read) — use persistent buffer (P5).
    // Two-phase fill on the rayon pool above `PAR_MIN_ITEMS` bodies: each body's
    // pending-force list is a pure read of body state; the per-body results are
    // flattened in handle order so `pending` matches the serial fill sequence
    // exactly (see the `parallel` module docs).
    let handles: Vec<rapier3d::prelude::RigidBodyHandle> = facade
        .bodies
        .iter()
        .filter(|(_, body)| body.is_dynamic())
        .map(|(handle, _)| handle)
        .collect();
    let per_body: Vec<smallvec::SmallVec<[PendingForce; 4]>> =
        crate::rapier::parallel::par_map_bodies(
            &handles,
            &*facade.bodies,
            crate::rapier::parallel::PAR_MIN_ITEMS,
            |handle, body| {
                let mut out = smallvec::SmallVec::new();
                if let Some(bf) = buoyancy_force_vec {
                    out.push(PendingForce {
                        handle,
                        force: bf,
                        source: ForceLawType::Buoyancy,
                    });
                }
                if let (Some(ef), Some(bf), Some(q)) = (em_electric_vec, em_magnetic_vec, em_charge)
                {
                    let magnetic = body.linvel().cross(bf);
                    out.push(PendingForce {
                        handle,
                        force: ef + magnetic * q,
                        source: ForceLawType::Electromagnetic,
                    });
                }
                if let (Some(anchor), Some(k), Some(d)) = (spring_anchor, spring_k, spring_d) {
                    let displacement = body.translation() - anchor;
                    let damping = body.linvel() * d;
                    out.push(PendingForce {
                        handle,
                        force: -displacement * k - damping,
                        source: ForceLawType::ElasticSpring,
                    });
                }
                if let (Some(src), Some(gp)) = (gravity_source, grav_param) {
                    let offset = src - body.translation();
                    let distance_squared = offset.length_squared();
                    if distance_squared > 1.0e-12 {
                        let mass = body.mass();
                        if mass > 0.0 {
                            let f =
                                offset / distance_squared.sqrt() * (gp * mass / distance_squared);
                            out.push(PendingForce {
                                handle,
                                force: f,
                                source: ForceLawType::PointGravity,
                            });
                        }
                    }
                }
                out
            },
        );

    let pending = &mut facade.pending_forces;
    pending.clear();
    pending.extend(per_body.into_iter().flatten());

    // Phase 2: apply forces (mutable body write)
    // Collect pending forces into local SmallVec to release &mut on facade.pending_forces.
    let pending_work: SmallVec<[PendingForce; 128]> = (0..pending.len())
        .map(|i| PendingForce {
            handle: pending[i].handle,
            force: pending[i].force,
            source: pending[i].source,
        })
        .collect();
    pending.clear();
    for pf in pending_work {
        facade.add_force(pf.handle, pf.force, pf.source);
    }
}

/// Set (or disable) the Coulomb friction law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_coulomb_friction_law(
    world: *mut WorldHandle,
    law: CoulombFrictionLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !coulomb_law_valid(law) {
            set_error(ERR_INVALID_ARGUMENT, "invalid Coulomb friction law");
            return Bool::FALSE;
        }

        world.inner.events.custom_physics.write().coulomb_friction =
            if law.enabled.0 != 0 { Some(law) } else { None };
        // P1.8: mark the hook dirty so the end of step rescans the collider's
        // MODIFY_SOLVER_CONTACTS bit. The state change happens outside the FFI, so the count
        // check at the step entry only sees structural changes; an explicit dirty flag here
        // is needed to catch a pure Coulomb-enabled ↔ disabled flip.
        world.inner.buffers.coulomb_hook_dirty = true;
        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_coulomb_friction_law`.
///
/// # Safety
///
/// Same contract as `world_set_coulomb_friction_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_coulomb_friction_law_flag(
    world: *mut WorldHandle,
    law: CoulombFrictionLaw,
) -> u8 {
    ffi_guard(0, || world_set_coulomb_friction_law(world, law).0)
}

/// Clear the Coulomb friction law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_coulomb_friction_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        world.inner.events.custom_physics.write().coulomb_friction = None;
        // P1.8: see world_set_coulomb_friction_law. clear also forces a rescan on the next step.
        world.inner.buffers.coulomb_hook_dirty = true;
        clear_error();
    })
}

/// Read the current Coulomb friction law into `out_law`.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`;
/// `out_law` must point to writable memory for one `CoulombFrictionLaw`.
/// Null pointers fail with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_coulomb_friction_law(
    world: *const WorldHandle,
    out_law: *mut CoulombFrictionLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(out_law) = (unsafe { out_law.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "Coulomb friction output is null");
            return Bool::FALSE;
        };

        *out_law = world
            .inner
            .events
            .custom_physics()
            .coulomb_friction
            .unwrap_or_default();
        clear_error();
        Bool::TRUE
    })
}

/// Set (or disable) the air drag law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_air_drag_law(world: *mut WorldHandle, law: AirDragLaw) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !air_drag_law_valid(law) {
            set_error(ERR_INVALID_ARGUMENT, "invalid air drag law");
            return Bool::FALSE;
        }

        world.inner.events.custom_physics.write().air_drag =
            if law.enabled.0 != 0 { Some(law) } else { None };

        // Also register into the ForceRegistry for the new dispatch path.
        // P8: single traversal to remove existing AirDrag laws, then register the new one.
        {
            world
                .inner
                .force_registry
                .unregister_by_type(crate::rapier::forces::ForceLawType::AirDrag);
            if law.enabled.0 != 0 {
                let drag_law = crate::rapier::interaction::AirDragForceLaw {
                    fluid_velocity: vec3_to_rapier(law.fluid_velocity),
                    density: law.density,
                    dynamic_viscosity: law.dynamic_viscosity,
                    characteristic_length: law.characteristic_length,
                    reference_area: law.reference_area,
                    drag_coefficient: law.drag_coefficient,
                    reynolds_stokes_limit: law.reynolds_stokes_limit,
                    enabled: true,
                };
                world.inner.force_registry.register(Box::new(drag_law));
            }
        }

        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_air_drag_law`.
///
/// # Safety
///
/// Same contract as `world_set_air_drag_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_air_drag_law_flag(world: *mut WorldHandle, law: AirDragLaw) -> u8 {
    ffi_guard(0, || world_set_air_drag_law(world, law).0)
}

/// Clear the air drag law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_air_drag_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        world.inner.events.custom_physics.write().air_drag = None;
        world
            .inner
            .events
            .set_last_custom_physics_report(CustomPhysicsReport::default());
        clear_error();
    })
}

/// Read the current air drag law into `out_law`.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`;
/// `out_law` must point to writable memory for one `AirDragLaw`. Null
/// pointers fail with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_air_drag_law(
    world: *const WorldHandle,
    out_law: *mut AirDragLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(out_law) = (unsafe { out_law.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "air drag output is null");
            return Bool::FALSE;
        };

        *out_law = world
            .inner
            .events
            .custom_physics()
            .air_drag
            .unwrap_or_default();
        clear_error();
        Bool::TRUE
    })
}

/// Set (or disable) the external force law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_external_force_law(
    world: *mut WorldHandle,
    law: ExternalForceLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !external_force_law_valid(law) {
            set_error(ERR_INVALID_ARGUMENT, "invalid external force law");
            return Bool::FALSE;
        }

        world.inner.events.custom_physics.write().external_force =
            if law.enabled.0 != 0 { Some(law) } else { None };
        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_external_force_law`.
///
/// # Safety
///
/// Same contract as `world_set_external_force_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_external_force_law_flag(
    world: *mut WorldHandle,
    law: ExternalForceLaw,
) -> u8 {
    ffi_guard(0, || world_set_external_force_law(world, law).0)
}

/// Clear the external force law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_external_force_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        world.inner.events.custom_physics.write().external_force = None;
        clear_error();
    })
}

/// Read the current external force law into `out_law`.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`;
/// `out_law` must point to writable memory for one `ExternalForceLaw`. Null
/// pointers fail with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_external_force_law(
    world: *const WorldHandle,
    out_law: *mut ExternalForceLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(out_law) = (unsafe { out_law.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "external force output is null");
            return Bool::FALSE;
        };

        *out_law = world
            .inner
            .events
            .custom_physics()
            .external_force
            .unwrap_or_default();
        clear_error();
        Bool::TRUE
    })
}

// ---------------------------------------------------------------------------
// Newton gravity law FFI
// ---------------------------------------------------------------------------

/// Set (or disable) the Newton gravity law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_newton_gravity_law(
    world: *mut WorldHandle,
    law: NewtonGravityLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !law.gravitational_constant.is_finite()
            || law.gravitational_constant < 0.0
            || !law.min_distance.is_finite()
            || law.min_distance <= 0.0
            || !law.max_distance.is_finite()
            || law.max_distance < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid Newton gravity law");
            return Bool::FALSE;
        }
        world.inner.events.custom_physics.write().newton_gravity =
            if law.enabled.0 != 0 { Some(law) } else { None };

        // Also register into the ForceRegistry.
        // P8: single traversal to remove existing NewtonianGravity laws.
        {
            use crate::rapier::forces::ForceLawType;
            world
                .inner
                .force_registry
                .unregister_by_type(ForceLawType::NewtonianGravity);
            if law.enabled.0 != 0 {
                let gravity_law = crate::rapier::interaction::NewtonianGravityForceLaw {
                    gravitational_constant: law.gravitational_constant,
                    min_distance: law.min_distance,
                    max_distance: law.max_distance,
                    enabled: true,
                };
                world.inner.force_registry.register(Box::new(gravity_law));
            }
        }

        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_newton_gravity_law`.
///
/// # Safety
///
/// Same contract as `world_set_newton_gravity_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_newton_gravity_law_flag(
    world: *mut WorldHandle,
    law: NewtonGravityLaw,
) -> u8 {
    ffi_guard(0, || world_set_newton_gravity_law(world, law).0)
}

// ---------------------------------------------------------------------------
// Terrain gravity law FFI
//
// These register a `TerrainGravityLaw` into the world's `ForceRegistry`, so
// `world_step` applies terrain gravity to every dynamic body automatically.
// Registering a new source replaces any previously registered terrain-gravity
// law (same singleton semantics as `world_set_newton_gravity_law`).
// ---------------------------------------------------------------------------

/// Register a polyhedron terrain-gravity law (Werner & Scheeres 1997) on the
/// world.  `vertices_xyz` is a flat `[x,y,z]` array (3·n_vertices f64),
/// `face_indices` a flat `[a,b,c]` array (3·n_faces u32), `density` the
/// constant density (kg/m³).  Replaces any prior terrain-gravity law.
///
/// # Safety
/// `world` must be a valid world pointer; `vertices_xyz`/`face_indices` must
/// point to readable arrays of the declared sizes.
#[unsafe(no_mangle)]
pub extern "C" fn world_register_terrain_gravity_polyhedron(
    world: *mut WorldHandle,
    vertices_xyz: *const f64,
    n_vertices: u32,
    face_indices: *const u32,
    n_faces: u32,
    density: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if vertices_xyz.is_null()
            || face_indices.is_null()
            || n_vertices == 0
            || n_faces == 0
            || density <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid polyhedron terrain gravity");
            return Bool::FALSE;
        }
        let Some(vlen) = (n_vertices as usize).checked_mul(3) else {
            set_error(ERR_INVALID_ARGUMENT, "vertex count overflow");
            return Bool::FALSE;
        };
        let Some(flen) = (n_faces as usize).checked_mul(3) else {
            set_error(ERR_INVALID_ARGUMENT, "face count overflow");
            return Bool::FALSE;
        };
        let Some(verts) =
            (unsafe { crate::rapier::ffi::convert::checked_input_slice(vertices_xyz, vlen) })
        else {
            set_error(ERR_INVALID_ARGUMENT, "invalid vertices slice");
            return Bool::FALSE;
        };
        let Some(faces) =
            (unsafe { crate::rapier::ffi::convert::checked_input_slice(face_indices, flen) })
        else {
            set_error(ERR_INVALID_ARGUMENT, "invalid faces slice");
            return Bool::FALSE;
        };

        let source = crate::rapier::terrain_gravity::TerrainGravitySource::Polyhedron {
            vertices: verts.to_vec(),
            faces: faces.to_vec(),
            n_vertices,
            n_faces,
            density,
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::TerrainGravity);
        world.inner.force_registry.register(Box::new(
            crate::rapier::terrain_gravity::TerrainGravityLaw {
                source: source.clone(),
                enabled: true,
            },
        ));
        world.inner.terrain_gravity_source = Some(source);
        clear_error();
        Bool::TRUE
    })
}

/// Register a DEM surface-mass-distribution terrain-gravity law (direct
/// summation) on the world.  `dem` is a flat `[nx·ny]` height map (m above the
/// reference ellipsoid); `resolution`/`reference_radius` define the grid (m);
/// `surface_density` is kg/m².  Replaces any prior terrain-gravity law.
///
/// # Safety
/// `world` must be a valid world pointer; `dem` must point to `nx·ny` readable
/// f64s.
#[unsafe(no_mangle)]
pub extern "C" fn world_register_terrain_gravity_dem(
    world: *mut WorldHandle,
    dem: *const f64,
    nx: u32,
    ny: u32,
    resolution: f64,
    reference_radius: f64,
    surface_density: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if dem.is_null()
            || nx == 0
            || ny == 0
            || resolution <= 0.0
            || reference_radius <= 0.0
            || surface_density <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid DEM terrain gravity");
            return Bool::FALSE;
        }
        let dem_slice = unsafe { std::slice::from_raw_parts(dem, (nx * ny) as usize) };

        let source = crate::rapier::terrain_gravity::TerrainGravitySource::Dem {
            dem: dem_slice.to_vec(),
            grid: crate::rapier::terrain_gravity::TerrainGrid {
                nx,
                ny,
                resolution,
                reference_radius,
            },
            surface_density,
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::TerrainGravity);
        world.inner.force_registry.register(Box::new(
            crate::rapier::terrain_gravity::TerrainGravityLaw {
                source: source.clone(),
                enabled: true,
            },
        ));
        world.inner.terrain_gravity_source = Some(source);
        clear_error();
        Bool::TRUE
    })
}

/// Register the built-in lunar-mascon terrain-gravity law (GRAIL-derived,
/// Plummer-softened point masses).  Replaces any prior terrain-gravity law.
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn world_register_terrain_gravity_mascon(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::TerrainGravity);
        world.inner.force_registry.register(Box::new(
            crate::rapier::terrain_gravity::TerrainGravityLaw {
                source: crate::rapier::terrain_gravity::TerrainGravitySource::Mascon,
                enabled: true,
            },
        ));
        world.inner.terrain_gravity_source =
            Some(crate::rapier::terrain_gravity::TerrainGravitySource::Mascon);
        clear_error();
        Bool::TRUE
    })
}

/// Unregister the terrain-gravity law from the world (disables terrain
/// gravity; uniform `world.gravity` still applies if it is non-zero).
///
/// # Safety
/// `world` must be a valid world pointer.
#[unsafe(no_mangle)]
pub extern "C" fn world_unregister_terrain_gravity(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::TerrainGravity);
        world.inner.terrain_gravity_source = None;
        clear_error();
        Bool::TRUE
    })
}

/// Clear the Newton gravity law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_newton_gravity_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        world.inner.events.custom_physics.write().newton_gravity = None;
        clear_error();
    })
}

/// Read the current Newton gravity law into `out_law`.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`;
/// `out_law` must point to writable memory for one `NewtonGravityLaw`. Null
/// pointers fail with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_newton_gravity_law(
    world: *const WorldHandle,
    out_law: *mut NewtonGravityLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(out_law) = (unsafe { out_law.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "Newton gravity output is null");
            return Bool::FALSE;
        };
        *out_law = world
            .inner
            .events
            .custom_physics()
            .newton_gravity
            .unwrap_or_default();
        clear_error();
        Bool::TRUE
    })
}

/// Read the last custom-physics report into `out_report`.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`;
/// `out_report` must point to writable memory for one `CustomPhysicsReport`.
/// Null pointers fail with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_custom_physics_report(
    world: *const WorldHandle,
    out_report: *mut CustomPhysicsReport,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(out_report) = (unsafe { out_report.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "custom physics report output is null");
            return Bool::FALSE;
        };

        *out_report = world.inner.events.custom_physics().last_report;
        clear_error();
        Bool::TRUE
    })
}

/// Clear the legacy event queues of a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_events(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        world.inner.events.clear();
    })
}

/// Number of queued collision events (legacy Vec queue).
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer returns 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_collision_event_count(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };
        world.inner.events.collision_event_count() as u32
    })
}

/// Maximum number of collision events the legacy queue can retain, i.e. the
/// capacity a host needs to drain it in a single call.
///
/// A host that sizes its `CollisionEventRecord` buffer to this value can call
/// [`world_get_collision_events`] once and get the whole queue back, without a
/// separate [`world_collision_event_count`] round trip (an extra world-gate
/// acquisition) and without a second drain for the events that arrived while the
/// buffer was being sized. The queue never holds more than this, so the capacity
/// is a constant and needs no world pointer at all.
#[unsafe(no_mangle)]
pub extern "C" fn world_collision_event_capacity() -> u32 {
    ffi_guard(MAX_EVENT_RECORDS as u32, || MAX_EVENT_RECORDS as u32)
}

/// Read one queued collision event by index (legacy Vec queue).
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer or out-of-range index returns a zeroed record.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_collision_event(
    world: *const WorldHandle,
    index: u32,
) -> CollisionEventRecord {
    ffi_guard(CollisionEventRecord::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return CollisionEventRecord::default();
        };
        world
            .inner
            .events
            .collision_event(index as usize)
            .unwrap_or_default()
    })
}

/// Copy up to `capacity` queued collision events into `out_events`.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`;
/// `out_events` must point to writable memory for `capacity`
/// `CollisionEventRecord` elements (`0 < capacity <= MAX_OUTPUT_CAPACITY`).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_collision_events(
    world: *const WorldHandle,
    out_events: *mut CollisionEventRecord,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if out_events.is_null() {
            set_error(ERR_NULL_POINTER, "collision event output is null");
            return 0;
        }
        if capacity == 0 || capacity > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid collision event output capacity");
            return 0;
        }

        clear_error();
        let out = unsafe { std::slice::from_raw_parts_mut(out_events, capacity as usize) };
        world.inner.events.collision_events(out)
    })
}

/// Number of queued contact-force events (legacy Vec queue).
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer returns 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_contact_force_event_count(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };
        world.inner.events.contact_force_event_count() as u32
    })
}

/// Read one queued contact-force event by index (legacy Vec queue).
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer or out-of-range index returns a zeroed record.
#[unsafe(no_mangle)]
pub extern "C" fn world_get_contact_force_event(
    world: *const WorldHandle,
    index: u32,
) -> ContactForceEventRecord {
    ffi_guard(ContactForceEventRecord::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return ContactForceEventRecord::default();
        };
        world
            .inner
            .events
            .contact_force_event(index as usize)
            .unwrap_or_default()
    })
}

/// Copy up to `capacity` queued contact-force events into `out_events`.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`;
/// `out_events` must point to writable memory for `capacity`
/// `ContactForceEventRecord` elements (`0 < capacity <= MAX_OUTPUT_CAPACITY`).
#[unsafe(no_mangle)]
pub extern "C" fn world_get_contact_force_events(
    world: *const WorldHandle,
    out_events: *mut ContactForceEventRecord,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        if out_events.is_null() {
            set_error(ERR_NULL_POINTER, "contact force event output is null");
            return 0;
        }
        if capacity == 0 || capacity > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid contact force event output capacity");
            return 0;
        }

        clear_error();
        let out = unsafe { std::slice::from_raw_parts_mut(out_events, capacity as usize) };
        world.inner.events.contact_force_events(out)
    })
}

/// Register an external contact-pair filter callback (s219).
///
/// The filter runs on the physics thread inside `pipeline.step`, for every
/// broad-phase candidate pair that survives rapier's own collision-group
/// filtering. It replaces the hard-coded "always compute contacts" default
/// with the `RprPairFilter` return convention: a negative result rejects the
/// pair (no contacts, no events), `0` detects contacts without impulses and a
/// positive result computes rigid-body impulses.
///
/// `callback` must be `0` (which unregisters, exactly like
/// [`world_clear_contact_pair_filter_callback`]) or the address of a function
/// with exactly this signature:
///
/// ```text
/// unsafe extern "C" fn(
///     user_data: *mut c_void,   // the `user_data` argument passed here
///     collider1: u64,           // packed handle of the pair's first collider
///     collider2: u64,           // packed handle of the pair's second collider
///     rigid_body1: u64,         // packed handle; 0 when the collider has no parent body
///     rigid_body2: u64,
///     position1: *const Vec3,   // world translation of body 1; null when absent
///     position2: *const Vec3,
/// ) -> i32                     // < 0 reject, 0 detect only, > 0 solve
/// ```
///
/// The callback sees POD values only — no reference into the physics world —
/// and MUST NOT call back into any gate-taking FFI entry (`query_*`,
/// `world_step`, mutations): the call is refused with `ERR_UNSUPPORTED`
/// rather than producing undefined behaviour. Record the decision and apply
/// it after `world_step` returns.
///
/// Registering stamps `ActiveHooks::FILTER_CONTACT_PAIRS` on every collider
/// of this world (rapier consults the hook only for pairs where at least one
/// collider carries the bit); the next `world_step` applies the bit and the
/// collider count is watched afterwards, so colliders inserted while the
/// filter is registered are covered too. Registering a filter replaces the
/// default "two non-dynamic bodies never contact" shortcut for the pairs it
/// accepts.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`. `callback` must be `0` or the
/// address of a function with the exact signature above, and it (plus
/// `user_data`) must stay valid for the whole registration lifetime.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_contact_pair_filter_callback(
    world: *mut WorldHandle,
    callback: usize,
    user_data: usize,
) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return;
        };
        world
            .inner
            .hooks
            .set_contact_pair_filter(callback, user_data);
        // The FILTER_CONTACT_PAIRS bit must be stamped on every collider
        // before the hook can fire; the next step's hook sync applies it.
        world.inner.buffers.coulomb_hook_dirty = true;
        clear_error();
    })
}

/// Register an external intersection-pair filter callback (s219).
///
/// Same contract as [`world_set_contact_pair_filter_callback`]: the callback
/// has the exact same signature and runs inside `pipeline.step` on the
/// physics thread, but the return value is read as a predicate — any positive
/// result accepts the pair (a sensor intersection is computed), zero or a
/// negative result rejects it. Registering stamps
/// `ActiveHooks::FILTER_INTERSECTION_PAIR` on every collider of the world.
///
/// # Safety
///
/// Same contract as [`world_set_contact_pair_filter_callback`].
#[unsafe(no_mangle)]
pub extern "C" fn world_set_intersection_pair_filter_callback(
    world: *mut WorldHandle,
    callback: usize,
    user_data: usize,
) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return;
        };
        world
            .inner
            .hooks
            .set_intersection_pair_filter(callback, user_data);
        // The FILTER_INTERSECTION_PAIR bit must be stamped on every collider
        // before the hook can fire; the next step's hook sync applies it.
        world.inner.buffers.coulomb_hook_dirty = true;
        clear_error();
    })
}

/// Register an external contact-modification callback (s219).
///
/// The callback runs on the physics thread inside `pipeline.step`, once per
/// contact manifold, after the internal Coulomb friction law (so the values
/// it receives already include that law's friction). It may replace the
/// manifold's aggregate properties before the solver runs, following the
/// rapier C bindings' `RprModifyContacts` contract. Invalid values (a
/// non-finite or zero normal, a negative or non-finite coefficient) leave
/// the manifold unchanged.
///
/// `callback` must be `0` (which unregisters, exactly like
/// [`world_clear_contact_modification_callback`]) or the address of a
/// function with exactly this signature:
///
/// ```text
/// unsafe extern "C" fn(
///     user_data: *mut c_void,       // the `user_data` argument passed here
///     collider1: u64,               // packed handle of the pair's first collider
///     collider2: u64,
///     rigid_body1: u64,             // packed handle; 0 when the collider has no parent body
///     rigid_body2: u64,
///     contact_count: u32,           // solver contacts in this manifold
///     penetration: f64,             // deepest separation (negative while overlapping)
///     normal: *mut Vec3,            // in/out world-space contact normal
///     friction: *mut f64,           // in/out combined friction coefficient
///     restitution: *mut f64,        // in/out combined restitution coefficient
///     manifold_user_data: *mut u32, // in/out per-manifold persistent slot
///     discard_contacts: *mut Bool,  // in/out; TRUE drops every solver contact
/// )
/// ```
///
/// The callback sees POD values only and MUST NOT call back into any
/// gate-taking FFI entry (`query_*`, `world_step`, mutations): the call is
/// refused with `ERR_UNSUPPORTED`. Registering stamps
/// `ActiveHooks::MODIFY_SOLVER_CONTACTS` on every collider of the world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`. `callback` must be `0` or the
/// address of a function with the exact signature above, and it (plus
/// `user_data`) must stay valid for the whole registration lifetime.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_contact_modification_callback(
    world: *mut WorldHandle,
    callback: usize,
    user_data: usize,
) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return;
        };
        world
            .inner
            .hooks
            .set_contact_modification(callback, user_data);
        // The MODIFY_SOLVER_CONTACTS bit must be stamped on every collider
        // before the hook can fire; the next step's hook sync applies it.
        world.inner.buffers.coulomb_hook_dirty = true;
        clear_error();
    })
}

/// Unregister the external contact-pair filter and restore the default
/// contact-pair behaviour.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_contact_pair_filter_callback(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        world.inner.hooks.clear_contact_pair_filter();
        // The bit is dropped from the requirement at the next step's sync.
        world.inner.buffers.coulomb_hook_dirty = true;
        clear_error();
    })
}

/// Unregister the external intersection-pair filter and restore the default
/// intersection behaviour.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_intersection_pair_filter_callback(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        world.inner.hooks.clear_intersection_pair_filter();
        // The bit is dropped from the requirement at the next step's sync.
        world.inner.buffers.coulomb_hook_dirty = true;
        clear_error();
    })
}

/// Unregister the external contact-modification callback. The internal
/// Coulomb friction law (when enabled) keeps applying afterwards.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_contact_modification_callback(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        world.inner.hooks.clear_contact_modification();
        // The bit is dropped from the requirement at the next step's sync
        // unless the internal Coulomb law still needs it.
        world.inner.buffers.coulomb_hook_dirty = true;
        clear_error();
    })
}

// ---------------------------------------------------------------------------
// Event cache registry — init-time registration, zero per-frame lookup
// ---------------------------------------------------------------------------

/// Allocate a collision-event ring buffer of `capacity` records.
/// Events will be written here during `world_step` instead of (or in addition to)
/// the legacy Vec queue.  Java drains the ring buffer at its own pace.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`.
/// Init-time only: must be called before `world_step` runs on any thread and
/// with no concurrent event-ring FFI calls on the same world.  The producer
/// cache is an `UnsafeCell`; violations of this contract are caught at runtime
/// and fail with `ERR_UNSUPPORTED` (see the `events` module docs).
#[unsafe(no_mangle)]
pub extern "C" fn world_init_collision_event_ring(world: *mut WorldHandle, capacity: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if capacity == 0 || capacity > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid collision event ring capacity");
            return Bool::FALSE;
        }
        let Some(_init) = world.inner.events.init_guard() else {
            set_error(
                ERR_UNSUPPORTED,
                "collision event ring init while physics is stepping or a ring drain is in flight",
            );
            return Bool::FALSE;
        };
        // SAFETY: the init-time thread contract is enforced at runtime by `_init`.
        let pc = unsafe { &mut *world.inner.events.producer_cache.get() };
        pc.collisions = Some(CollisionEventRing::new(capacity));
        clear_error();
        Bool::TRUE
    })
}

/// Allocate a contact-force-event ring buffer.
///
/// # Safety
///
/// Same init-time-only contract as `world_init_collision_event_ring`.
#[unsafe(no_mangle)]
pub extern "C" fn world_init_contact_force_event_ring(
    world: *mut WorldHandle,
    capacity: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if capacity == 0 || capacity > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid contact force event ring capacity");
            return Bool::FALSE;
        }
        let Some(_init) = world.inner.events.init_guard() else {
            set_error(
                ERR_UNSUPPORTED,
                "contact force event ring init while physics is stepping or a ring drain is in flight",
            );
            return Bool::FALSE;
        };
        // SAFETY: the init-time thread contract is enforced at runtime by `_init`.
        let pc = unsafe { &mut *world.inner.events.producer_cache.get() };
        pc.contact_forces = Some(ContactForceEventRing::new(capacity));
        clear_error();
        Bool::TRUE
    })
}

/// Drain the collision-event ring buffer into `out_events`.
/// Returns the number of events drained.  This is the **only** FFI call needed
/// per frame after init — no more count-then-allocate-then-read cycles.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`;
/// `out_events` must point to writable memory for `capacity`
/// `CollisionEventRecord` elements (`0 < capacity <= MAX_OUTPUT_CAPACITY`).
/// May run concurrently with `world_step` (SPSC drain), but only from a
/// single consumer thread.
#[unsafe(no_mangle)]
pub extern "C" fn world_drain_collision_event_ring(
    world: *const WorldHandle,
    out_events: *mut CollisionEventRecord,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let _drain = world.inner.events.drain_begin();
        if out_events.is_null() || capacity == 0 || capacity > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid collision event drain output");
            return 0;
        }
        let out = unsafe { std::slice::from_raw_parts_mut(out_events, capacity as usize) };
        // SAFETY: reads are lock-free; ring buffer drains use atomics internally
        let pc = unsafe { &*world.inner.events.producer_cache.get() };
        let count = pc
            .collisions
            .as_ref()
            .map(|ring| ring.drain(out))
            .unwrap_or(0);
        clear_error();
        count
    })
}

/// Drain the contact-force-event ring buffer.
///
/// # Safety
///
/// Same contract as `world_drain_collision_event_ring`, with
/// `ContactForceEventRecord` output elements.
#[unsafe(no_mangle)]
pub extern "C" fn world_drain_contact_force_event_ring(
    world: *const WorldHandle,
    out_events: *mut ContactForceEventRecord,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let _drain = world.inner.events.drain_begin();
        if out_events.is_null() || capacity == 0 || capacity > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid contact force event drain output");
            return 0;
        }
        let out = unsafe { std::slice::from_raw_parts_mut(out_events, capacity as usize) };
        let pc = unsafe { &*world.inner.events.producer_cache.get() };
        let count = pc
            .contact_forces
            .as_ref()
            .map(|ring| ring.drain(out))
            .unwrap_or(0);
        clear_error();
        count
    })
}

/// Get the current number of events in the collision ring buffer (cheap, no lock).
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer returns 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_collision_event_ring_len(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };
        let _drain = world.inner.events.drain_begin();
        // SAFETY: read-only access to ring buffer length (atomically loaded internally)
        let pc = unsafe { &*world.inner.events.producer_cache.get() };
        pc.collisions.as_ref().map(|ring| ring.len()).unwrap_or(0)
    })
}

/// Get the current number of events in the contact-force ring buffer.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer returns 0.
#[unsafe(no_mangle)]
pub extern "C" fn world_contact_force_event_ring_len(world: *const WorldHandle) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            return 0;
        };
        let _drain = world.inner.events.drain_begin();
        let pc = unsafe { &*world.inner.events.producer_cache.get() };
        pc.contact_forces
            .as_ref()
            .map(|ring| ring.len())
            .unwrap_or(0)
    })
}

/// Get ring buffer statistics (capacity, occupancy, drops, wraps).
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`;
/// `out_stats` must point to writable memory for one `EventRingBufferStats`.
/// Null pointers fail with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_collision_event_ring_stats(
    world: *const WorldHandle,
    out_stats: *mut EventRingBufferStats,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let _drain = world.inner.events.drain_begin();
        let Some(out_stats) = (unsafe { out_stats.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "ring stats output is null");
            return Bool::FALSE;
        };
        let pc = unsafe { &*world.inner.events.producer_cache.get() };
        *out_stats = pc
            .collisions
            .as_ref()
            .map(|ring| ring.stats())
            .unwrap_or_default();
        clear_error();
        Bool::TRUE
    })
}

/// Get contact-force ring buffer statistics.
///
/// # Safety
///
/// Same contract as `world_collision_event_ring_stats`.
#[unsafe(no_mangle)]
pub extern "C" fn world_contact_force_event_ring_stats(
    world: *const WorldHandle,
    out_stats: *mut EventRingBufferStats,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let _drain = world.inner.events.drain_begin();
        let Some(out_stats) = (unsafe { out_stats.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "ring stats output is null");
            return Bool::FALSE;
        };
        let pc = unsafe { &*world.inner.events.producer_cache.get() };
        *out_stats = pc
            .contact_forces
            .as_ref()
            .map(|ring| ring.stats())
            .unwrap_or_default();
        clear_error();
        Bool::TRUE
    })
}

/// Clear both ring buffers and reset drop counters.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_event_rings(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        let _drain = world.inner.events.drain_begin();
        // SAFETY: clear is atomic write on the ring; safe even if Java is draining
        let pc = unsafe { &*world.inner.events.producer_cache.get() };
        if let Some(ref ring) = pc.collisions {
            ring.clear();
        }
        if let Some(ref ring) = pc.contact_forces {
            ring.clear();
        }
    })
}

/// Register a collision-event callback.
///
/// `callback` is a C function pointer (zero = unregister).
/// `user_data` is passed through unchanged to each invocation.
/// Returns an opaque handle for later unregistration.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`.
/// `callback` must be `0` ("unset") or the address of a function with the
/// exact `CollisionEventFn` signature that stays valid while registered.
/// Init-time only: must be called before `world_step` runs on any thread and
/// with no concurrent event-ring/callback FFI calls on the same world.  The
/// producer cache is an `UnsafeCell`; violations of this contract are caught
/// at runtime and fail with `ERR_UNSUPPORTED` (see the `events` module docs).
///
/// # Callback re-entrancy
///
/// The callback is invoked from inside `pipeline.step` while the physics
/// thread holds the exclusive side of the world gate. The callback MUST NOT
/// call any `query_*` / `world_step` / mutation FFI on this world: the call is
/// refused with `ERR_UNSUPPORTED` — record the event and process it after
/// `world_step` returns. See the `events` module docs ("Callback re-entrancy
/// contract") for the full list.
#[unsafe(no_mangle)]
pub extern "C" fn world_register_collision_callback(
    world: *mut WorldHandle,
    callback: usize,
    user_data: usize,
) -> EventCallbackHandle {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let Some(_init) = world.inner.events.init_guard() else {
            set_error(
                ERR_UNSUPPORTED,
                "collision callback registration while physics is stepping",
            );
            return 0;
        };
        // SAFETY: the init-time thread contract is enforced at runtime by `_init`.
        let pc = unsafe { &mut *world.inner.events.producer_cache.get() };
        let new_handle = pc.next_handle.load(Ordering::Relaxed).wrapping_add(1);
        pc.next_handle.store(new_handle, Ordering::Release);
        *pc.collision_cb.cb.lock() = collision_callback_from_raw(callback);
        pc.collision_cb
            .user_data
            .store(user_data, Ordering::Release);
        pc.collision_cb.handle.store(new_handle, Ordering::Release);
        // Capture the real world pointer so dispatch passes it to the callback.
        pc.world_ptr
            .store(world as *const WorldHandle as usize, Ordering::Release);
        clear_error();
        new_handle
    })
}

/// Register a contact-force-event callback.
///
/// # Safety
///
/// Same init-time-only contract as `world_register_collision_callback`;
/// `callback` must be `0` ("unset") or the address of a function with the
/// exact `ContactForceEventFn` signature that stays valid while registered.
#[unsafe(no_mangle)]
pub extern "C" fn world_register_contact_force_callback(
    world: *mut WorldHandle,
    callback: usize,
    user_data: usize,
) -> EventCallbackHandle {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return 0;
        };
        let Some(_init) = world.inner.events.init_guard() else {
            set_error(
                ERR_UNSUPPORTED,
                "contact force callback registration while physics is stepping",
            );
            return 0;
        };
        // SAFETY: the init-time thread contract is enforced at runtime by `_init`.
        let pc = unsafe { &mut *world.inner.events.producer_cache.get() };
        let new_handle = pc.next_handle.load(Ordering::Relaxed).wrapping_add(1);
        pc.next_handle.store(new_handle, Ordering::Release);
        *pc.contact_force_cb.cb.lock() = contact_force_callback_from_raw(callback);
        pc.contact_force_cb
            .user_data
            .store(user_data, Ordering::Release);
        pc.contact_force_cb
            .handle
            .store(new_handle, Ordering::Release);
        pc.world_ptr
            .store(world as *const WorldHandle as usize, Ordering::Release);
        clear_error();
        new_handle
    })
}

/// Unregister a previously registered callback by its handle.
/// Passing 0 or an invalid handle is a no-op.
///
/// # Safety
///
/// Same init-time-only contract as `world_register_collision_callback`.
#[unsafe(no_mangle)]
pub extern "C" fn world_unregister_callback(world: *mut WorldHandle, handle: EventCallbackHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        if handle == 0 {
            return;
        }
        let Some(_init) = world.inner.events.init_guard() else {
            set_error(
                ERR_UNSUPPORTED,
                "callback unregistration while physics is stepping",
            );
            return;
        };
        // SAFETY: the init-time thread contract is enforced at runtime by `_init`.
        let pc = unsafe { &mut *world.inner.events.producer_cache.get() };
        if pc.collision_cb.handle.load(Ordering::Relaxed) == handle {
            *pc.collision_cb.cb.lock() = None;
            pc.collision_cb.user_data.store(0, Ordering::Release);
            pc.collision_cb.handle.store(0, Ordering::Release);
        }
        if pc.contact_force_cb.handle.load(Ordering::Relaxed) == handle {
            *pc.contact_force_cb.cb.lock() = None;
            pc.contact_force_cb.user_data.store(0, Ordering::Release);
            pc.contact_force_cb.handle.store(0, Ordering::Release);
        }
        clear_error();
    })
}

/// Set the event dispatch mode.
///
/// - `Poll` (0): legacy Vec queue only (default).
/// - `Callback` (1): registered callbacks only.
/// - `Both` (2): ring buffer + callbacks.
///
/// # Safety
///
/// Same init-time-only contract as `world_init_collision_event_ring`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_event_dispatch_mode(world: *mut WorldHandle, mode: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let mode = match mode {
            0 => EventDispatchMode::Poll,
            1 => EventDispatchMode::Callback,
            2 => EventDispatchMode::Both,
            _ => {
                set_error(ERR_INVALID_ARGUMENT, "invalid event dispatch mode");
                return Bool::FALSE;
            }
        };
        let Some(_init) = world.inner.events.init_guard() else {
            set_error(
                ERR_UNSUPPORTED,
                "event dispatch mode change while physics is stepping",
            );
            return Bool::FALSE;
        };
        // SAFETY: the init-time thread contract is enforced at runtime by `_init`.
        let pc = unsafe { &mut *world.inner.events.producer_cache.get() };
        pc.dispatch_mode.store(mode as u32, Ordering::Release);
        clear_error();
        Bool::TRUE
    })
}

// ===========================================================================
// PHYSICS_EXPANSION_PLAN C1 — setters for the three new planet-physics laws.
// Each setter (a) validates inputs, (b) registers a corresponding
// `*ForceLaw` into the ForceRegistry (single traversal to remove the prior
// instance, then push the new one), mirroring `world_set_newton_gravity_law`.
// ===========================================================================

/// Set (or disable) the solar-wind dynamic-pressure force law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_solar_wind_pressure_law(
    world: *mut WorldHandle,
    law: SolarWindPressureLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        // Validate inputs.
        if !law.proton_density.is_finite()
            || law.proton_density <= 0.0
            || !law.v_sw_mps.is_finite()
            || law.v_sw_mps < 0.0
            || !law.effective_area_m2.is_finite()
            || law.effective_area_m2 <= 0.0
            || !vec3_finite(law.wind_direction)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid solar wind pressure law");
            return Bool::FALSE;
        }

        {
            use crate::rapier::forces::ForceLawType;
            world
                .inner
                .force_registry
                .unregister_by_type(ForceLawType::SolarWindPressure);
            if law.enabled.0 != 0 {
                let sw_law = crate::rapier::interaction::SolarWindPressureForceLaw {
                    proton_density: law.proton_density,
                    v_sw_mps: law.v_sw_mps,
                    wind_direction: vec3_to_rapier(law.wind_direction),
                    effective_area_m2: law.effective_area_m2,
                    enabled: true,
                };
                world.inner.force_registry.register(Box::new(sw_law));
            }
        }

        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_solar_wind_pressure_law`.
///
/// # Safety
///
/// Same contract as `world_set_solar_wind_pressure_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_solar_wind_pressure_law_flag(
    world: *mut WorldHandle,
    law: SolarWindPressureLaw,
) -> u8 {
    ffi_guard(0, || world_set_solar_wind_pressure_law(world, law).0)
}

/// Clear the solar-wind pressure law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_solar_wind_pressure_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::SolarWindPressure);
    })
}

/// Set (or disable) the Chandrasekhar dynamical-friction force law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_dynamical_friction_law(
    world: *mut WorldHandle,
    law: DynamicalFrictionLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !law.background_density_kg_m3.is_finite()
            || law.background_density_kg_m3 <= 0.0
            || !law.coulomb_log.is_finite()
            || law.coulomb_log <= 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid dynamical friction law");
            return Bool::FALSE;
        }

        {
            use crate::rapier::forces::ForceLawType;
            world
                .inner
                .force_registry
                .unregister_by_type(ForceLawType::DynamicalFriction);
            if law.enabled.0 != 0 {
                let df_law = crate::rapier::interaction::DynamicalFrictionForceLaw {
                    background_density_kg_m3: law.background_density_kg_m3,
                    coulomb_log: law.coulomb_log,
                    enabled: true,
                };
                world.inner.force_registry.register(Box::new(df_law));
            }
        }

        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_dynamical_friction_law`.
///
/// # Safety
///
/// Same contract as `world_set_dynamical_friction_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_dynamical_friction_law_flag(
    world: *mut WorldHandle,
    law: DynamicalFrictionLaw,
) -> u8 {
    ffi_guard(0, || world_set_dynamical_friction_law(world, law).0)
}

/// Clear the dynamical-friction law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_dynamical_friction_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::DynamicalFriction);
    })
}

/// Set (or disable) the MOND-corrected gravity force law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_mond_gravity_law(world: *mut WorldHandle, law: MonDGravityLaw) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !law.newtonian_a.is_finite()
            || law.newtonian_a < 0.0
            || !law.mond_a_zero.is_finite()
            || law.mond_a_zero <= 0.0
            || !vec3_finite(law.direction)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid MOND gravity law");
            return Bool::FALSE;
        }

        {
            use crate::rapier::forces::ForceLawType;
            world
                .inner
                .force_registry
                .unregister_by_type(ForceLawType::MonDGravity);
            if law.enabled.0 != 0 {
                let mond_law = crate::rapier::interaction::MonDGravityForceLaw {
                    newtonian_a: law.newtonian_a,
                    mond_a_zero: law.mond_a_zero,
                    direction: vec3_to_rapier(law.direction),
                    enabled: true,
                };
                world.inner.force_registry.register(Box::new(mond_law));
            }
        }

        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_mond_gravity_law`.
///
/// # Safety
///
/// Same contract as `world_set_mond_gravity_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_mond_gravity_law_flag(
    world: *mut WorldHandle,
    law: MonDGravityLaw,
) -> u8 {
    ffi_guard(0, || world_set_mond_gravity_law(world, law).0)
}

/// Clear the MOND gravity law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_mond_gravity_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::MonDGravity);
    })
}

/// Set (or disable) the Eddington-limited radiation-pressure force law on
/// a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_eddington_radiation_pressure_law(
    world: *mut WorldHandle,
    law: EddingtonRadiationPressureLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !law.mass_kg.is_finite()
            || law.mass_kg <= 0.0
            || !law.opacity.is_finite()
            || law.opacity <= 0.0
            || !law.effective_area_m2.is_finite()
            || law.effective_area_m2 <= 0.0
            || !vec3_finite(law.source_position)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid Eddington pressure law");
            return Bool::FALSE;
        }

        {
            use crate::rapier::forces::ForceLawType;
            world
                .inner
                .force_registry
                .unregister_by_type(ForceLawType::EddingtonRadiationPressure);
            if law.enabled.0 != 0 {
                let edd_law = crate::rapier::interaction::EddingtonRadiationPressureForceLaw {
                    mass_kg: law.mass_kg,
                    opacity: law.opacity,
                    source_position: vec3_to_rapier(law.source_position),
                    effective_area_m2: law.effective_area_m2,
                    enabled: true,
                };
                world.inner.force_registry.register(Box::new(edd_law));
            }
        }

        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_eddington_radiation_pressure_law`.
///
/// # Safety
///
/// Same contract as `world_set_eddington_radiation_pressure_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_eddington_radiation_pressure_law_flag(
    world: *mut WorldHandle,
    law: EddingtonRadiationPressureLaw,
) -> u8 {
    ffi_guard(0, || {
        world_set_eddington_radiation_pressure_law(world, law).0
    })
}

/// Clear the Eddington radiation-pressure law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_eddington_radiation_pressure_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::EddingtonRadiationPressure);
    })
}

/// Set (or disable) the X-ray disc bolometric irradiation force law on a
/// world.  See `XrayIrradiationLaw` doc for parameter semantics.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_xray_irradiation_law(
    world: *mut WorldHandle,
    law: XrayIrradiationLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !law.k_t_eff_kev.is_finite()
            || law.k_t_eff_kev <= 0.0
            || !law.r_in_km.is_finite()
            || law.r_in_km <= 0.0
            || !law.spectral_hardening.is_finite()
            || law.spectral_hardening <= 0.0
            || !law.effective_area_m2.is_finite()
            || law.effective_area_m2 <= 0.0
            || !vec3_finite(law.source_position)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid X-ray irradiation law");
            return Bool::FALSE;
        }

        {
            use crate::rapier::forces::ForceLawType;
            world
                .inner
                .force_registry
                .unregister_by_type(ForceLawType::XrayIrradiation);
            if law.enabled.0 != 0 {
                let x_law = crate::rapier::interaction::XrayIrradiationForceLaw {
                    k_t_eff_kev: law.k_t_eff_kev,
                    r_in_km: law.r_in_km,
                    spectral_hardening: law.spectral_hardening,
                    source_position: vec3_to_rapier(law.source_position),
                    effective_area_m2: law.effective_area_m2,
                    enabled: true,
                };
                world.inner.force_registry.register(Box::new(x_law));
            }
        }

        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_xray_irradiation_law`.
///
/// # Safety
///
/// Same contract as `world_set_xray_irradiation_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_xray_irradiation_law_flag(
    world: *mut WorldHandle,
    law: XrayIrradiationLaw,
) -> u8 {
    ffi_guard(0, || world_set_xray_irradiation_law(world, law).0)
}

/// Clear the X-ray irradiation law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_xray_irradiation_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::XrayIrradiation);
    })
}

/// Set (or disable) the pulsar magnetic-dipole torque law on a world.
/// See `PulsarMagneticDipoleLaw` doc for parameter semantics.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_pulsar_magnetic_dipole_law(
    world: *mut WorldHandle,
    law: PulsarMagneticDipoleLaw,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !law.moment_of_inertia.is_finite()
            || law.moment_of_inertia <= 0.0
            || !law.ns_radius_m.is_finite()
            || law.ns_radius_m <= 0.0
            || !law.period_ms.is_finite()
            || law.period_ms <= 0.0
            || !law.period_derivative.is_finite()
            || law.period_derivative <= 0.0
            || !vec3_finite(law.pulsar_position)
            || !vec3_finite(law.spin_axis)
            || !vec3_finite(law.body_dipole_moment)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid pulsar magnetic dipole law");
            return Bool::FALSE;
        }

        {
            use crate::rapier::forces::ForceLawType;
            world
                .inner
                .force_registry
                .unregister_by_type(ForceLawType::PulsarMagneticDipole);
            if law.enabled.0 != 0 {
                let p_law = crate::rapier::interaction::PulsarMagneticDipoleForceLaw {
                    moment_of_inertia: law.moment_of_inertia,
                    ns_radius_m: law.ns_radius_m,
                    period_ms: law.period_ms,
                    period_derivative: law.period_derivative,
                    pulsar_position: vec3_to_rapier(law.pulsar_position),
                    spin_axis: vec3_to_rapier(law.spin_axis),
                    body_dipole_moment: vec3_to_rapier(law.body_dipole_moment),
                    enabled: true,
                };
                world.inner.force_registry.register(Box::new(p_law));
            }
        }

        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_pulsar_magnetic_dipole_law`.
///
/// # Safety
///
/// Same contract as `world_set_pulsar_magnetic_dipole_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_pulsar_magnetic_dipole_law_flag(
    world: *mut WorldHandle,
    law: PulsarMagneticDipoleLaw,
) -> u8 {
    ffi_guard(0, || world_set_pulsar_magnetic_dipole_law(world, law).0)
}

/// Clear the pulsar magnetic-dipole torque law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_pulsar_magnetic_dipole_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::PulsarMagneticDipole);
    })
}

/// Set (or disable) the Jeans-escape drag force law on a world.
/// See `JeansEscapeLaw` doc for parameter semantics.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer fails with `ERR_NULL_POINTER`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_jeans_escape_law(world: *mut WorldHandle, law: JeansEscapeLaw) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        if !law.n_exo.is_finite()
            || law.n_exo <= 0.0
            || !law.temperature.is_finite()
            || law.temperature <= 0.0
            || !law.escape_parameter.is_finite()
            || law.escape_parameter < 0.0
            || !law.mass_kg.is_finite()
            || law.mass_kg <= 0.0
            || !law.effective_area_m2.is_finite()
            || law.effective_area_m2 <= 0.0
            || !vec3_finite(law.escape_direction)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid Jeans escape law");
            return Bool::FALSE;
        }

        {
            use crate::rapier::forces::ForceLawType;
            world
                .inner
                .force_registry
                .unregister_by_type(ForceLawType::JeansEscape);
            if law.enabled.0 != 0 {
                let j_law = crate::rapier::interaction::JeansEscapeDragForceLaw {
                    n_exo: law.n_exo,
                    temperature: law.temperature,
                    escape_parameter: law.escape_parameter,
                    mass_kg: law.mass_kg,
                    escape_direction: vec3_to_rapier(law.escape_direction),
                    effective_area_m2: law.effective_area_m2,
                    enabled: true,
                };
                world.inner.force_registry.register(Box::new(j_law));
            }
        }

        clear_error();
        Bool::TRUE
    })
}

/// `u8`-returning variant of `world_set_jeans_escape_law`.
///
/// # Safety
///
/// Same contract as `world_set_jeans_escape_law`.
#[unsafe(no_mangle)]
pub extern "C" fn world_set_jeans_escape_law_flag(
    world: *mut WorldHandle,
    law: JeansEscapeLaw,
) -> u8 {
    ffi_guard(0, || world_set_jeans_escape_law(world, law).0)
}

/// Clear the Jeans-escape drag law on a world.
///
/// # Safety
///
/// `world` must be a valid world pointer returned by `world_create`; a null
/// pointer is a no-op.
#[unsafe(no_mangle)]
pub extern "C" fn world_clear_jeans_escape_law(world: *mut WorldHandle) {
    ffi_guard((), || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            return;
        };
        use crate::rapier::forces::ForceLawType;
        world
            .inner
            .force_registry
            .unregister_by_type(ForceLawType::JeansEscape);
    })
}
