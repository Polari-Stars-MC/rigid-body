//! `rapier` entries whose purpose is `events`: the event, sensor and recording streams.
//!
//! ## Push listeners (s109)

//!
//! # Why a trampoline
//!
//! `mps-core` already owns a typed callback channel: `world_register_collision_
//! callback` / `world_register_contact_force_callback` store a C function pointer
//! plus an opaque `user_data` word in the world's event slots, and
//! `world_set_event_dispatch_mode` makes `pipeline.step` call them. Java cannot
//! supply a C function pointer, so this module supplies **one** Rust
//! `extern "C" fn` per event kind - the trampoline - as that pointer, and puts a
//! boxed [`ListenerRuntime`] behind `user_data`.
//!
//! # What one registration owns
//!
//! * a [`GlobalRef`] to the Java listener object. The global reference is the
//!   strong pin that keeps the object (and, transitively, its class, which is
//!   what keeps the cached `JMethodID` valid) reachable while the slot is
//!   registered;
//! * the `JMethodID` resolved **once** at registration, so an event costs one
//!   `CallVoidMethodA` and nothing else - no `GetObjectClass`, no `GetMethodID`,
//!   no signature parsing per event;
//! * an `active` flag. It is cleared before the box is freed, so a trampoline
//!   that is somehow still in flight sees a retired runtime and returns instead
//!   of touching a JVM reference that is being released.
//!
//! # Threading
//!
//! The trampoline runs on the **physics thread**, from inside `pipeline.step`,
//! while that thread holds the exclusive side of the world gate. It must not
//! assume the thread is attached to the JVM: the Java thread that registered the
//! listener is attached, but a physics thread driven from a native host is not.
//! The cached [`JavaVM`] therefore attaches the current thread with
//! `attach_current_thread_as_daemon` (jni-rs caches the attachment in
//! thread-local state and detaches when the thread exits, so the first event on
//! a thread pays for the attach and the rest do not).
//!
//! A Java exception thrown from the listener must never reach Rust: after every
//! upcall the trampoline runs `ExceptionCheck`, prints the pending exception
//! with `ExceptionDescribe`, and clears it with `ExceptionClear`. The event is
//! lost, the step continues, and the Java caller can inspect its own listener.
//!
//! The listener call itself must obey the event-callback contract documented in
//! `mps-core/src/rapier/events.rs`: the callback may record state, but it must
//! not call back into any gate-taking entry (a nested `world_step`, a mutation,
//! or a query) - those are refused with `ERR_UNSUPPORTED` before the gate is
//! taken, not deadlocked.
//!
//! # Registration, replacement and teardown
//!
//! `world_register_*_callback` is init-time only: it refuses with
//! `ERR_UNSUPPORTED` while a step owns the producer cache. Registering a second
//! listener for the same event kind **replaces** the first one (the C slot holds
//! one callback); the replaced runtime's global reference is released as soon as
//! the slot has been overwritten, which the C entry serialises against a running
//! step.
//!
//! Teardown is ordered: the C slot is cleared **first** and the box is freed only
//! after the slot answered success. A refused unregistration (a step in flight)
//! therefore leaves a live pointer in the slot; the box is kept, and the entry
//! returns `false` so the host can retry. `worldDestroy` is the exception: it
//! detaches the runtimes before the world is freed and frees them **after**
//! `world_destroy` returns, because destroying the world waits for the step that
//! the slot refused against, and after that no dispatch can still be running.
//!
//! All three state changes (set, clear, destroy) hold one process-wide registry
//! lock across the C call and the map update. Dispatch never takes that lock, so
//! the event path stays lock-free; the only cost of the lock is that a
//! registration waits for another registration, as it must to keep "the slot
//! points at the box the map holds" true. Like every other gate-taking entry,
//! these three must not be called from *inside* a listener callback.

pub mod debug_recording;
#[allow(clippy::module_inception)] // the purpose folder and its leaf share a name by design
pub mod events;
pub mod sensor;

use std::collections::HashMap;
use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, MutexGuard, OnceLock};

use ljni::JavaVM;
use ljni::objects::{GlobalRef, JMethodID, JObject};
use ljni::signature::{Primitive, ReturnType};
use ljni::sys::jvalue;
use mps_core::rapier::ffi::CollisionEventRecord;

use crate::prelude::*;

/// JNI signature of `MpsEventListener.onCollision(long, long, int)`.
///
/// Pinned against the Java interface declaration by
/// `mps_test::jni::jni_null_args::listener_interface_signatures_match_their_jni_descriptors`.
pub const COLLISION_SIGNATURE: &str = "(JJI)V";

/// JNI signature of `MpsEventListener.onContactForce`: two collider handles, the
/// total force vector and its magnitude, the maximum-force direction and its
/// magnitude - `(long, long, double x 8)`.
///
/// Pinned against the Java interface declaration by the same test as
/// [`COLLISION_SIGNATURE`].
pub const CONTACT_FORCE_SIGNATURE: &str = "(JJDDDDDDDD)V";

const COLLISION_METHOD: &str = "onCollision";
const CONTACT_FORCE_METHOD: &str = "onContactForce";

/// `EventDispatchMode::Both`: callbacks fire **and** the polling queues keep
/// being fed, so registering a listener never changes what an existing poll host
/// sees.
const DISPATCH_BOTH: u32 = 2;

/// `EventDispatchMode::Poll`: the default `worldClearEventListeners` restores.
const DISPATCH_POLL: u32 = 0;

/// The JVM the listeners were registered from. One JVM per process, so the
/// attach path only ever needs this single handle.
static JVM: OnceLock<JavaVM> = OnceLock::new();

/// Boxed listeners owned by the JNI layer, per world handle address.
///
/// The map is the teardown ledger only: dispatch reads the box straight out of
/// the C slot's `user_data` word and never consults this map.
static LISTENERS: OnceLock<Mutex<HashMap<usize, WorldListeners>>> = OnceLock::new();

/// One registered Java listener: the global reference, the method ID and the
/// retirement flag.
struct ListenerRuntime {
    /// Strong global reference to the Java listener. Dropping it releases the
    /// reference, and with it the pin on the listener's class (which is what
    /// keeps `method` valid).
    listener: GlobalRef,
    /// `MpsEventListener.onCollision` or `MpsEventListener.onContactForce`,
    /// resolved once at registration.
    method: JMethodID,
    /// Cleared before the box is freed. A trampoline that reads `false` returns
    /// without touching `listener` / `method`.
    active: AtomicBool,
}

impl ListenerRuntime {
    /// Retire the runtime: after this, a trampoline that still reaches the box
    /// returns immediately.
    fn retire(&self) {
        self.active.store(false, Ordering::Release);
    }

    /// Whether the C slot still owns this runtime.
    fn is_active(&self) -> bool {
        self.active.load(Ordering::Acquire)
    }
}

/// The two listener slots of one world.
#[derive(Default)]
struct WorldListeners {
    collision: Option<usize>,
    contact_force: Option<usize>,
}

impl WorldListeners {
    fn slot(&self, kind: EventKind) -> Option<usize> {
        match kind {
            EventKind::Collision => self.collision,
            EventKind::ContactForce => self.contact_force,
        }
    }

    fn slot_mut(&mut self, kind: EventKind) -> &mut Option<usize> {
        match kind {
            EventKind::Collision => &mut self.collision,
            EventKind::ContactForce => &mut self.contact_force,
        }
    }

    fn is_empty(&self) -> bool {
        self.collision.is_none() && self.contact_force.is_none()
    }
}

/// The two event kinds a listener can be registered for.
#[derive(Clone, Copy, PartialEq, Eq)]
enum EventKind {
    Collision,
    ContactForce,
}

impl EventKind {
    const ALL: [Self; 2] = [Self::Collision, Self::ContactForce];

    fn method_name(self) -> &'static str {
        match self {
            Self::Collision => COLLISION_METHOD,
            Self::ContactForce => CONTACT_FORCE_METHOD,
        }
    }

    fn method_signature(self) -> &'static str {
        match self {
            Self::Collision => COLLISION_SIGNATURE,
            Self::ContactForce => CONTACT_FORCE_SIGNATURE,
        }
    }

    /// Error text for a listener whose class does not implement the method.
    fn missing_method_message(self) -> &'static str {
        match self {
            Self::Collision => "listener does not implement void onCollision(long, long, int)",
            Self::ContactForce => {
                "listener does not implement void onContactForce(long, long, double x 8)"
            }
        }
    }

    /// Address of the Rust trampoline handed to the C callback slot.
    fn trampoline(self) -> usize {
        match self {
            Self::Collision => collision_trampoline as *const () as usize,
            Self::ContactForce => contact_force_trampoline as *const () as usize,
        }
    }

    /// Install `user_data` in the C callback slot. `false` means the slot refused
    /// it (null/dead world, or a step owns the producer cache).
    fn register(self, world: *mut WH, user_data: usize) -> bool {
        let handle = match self {
            Self::Collision => {
                ev::world_register_collision_callback(world, self.trampoline(), user_data)
            }
            Self::ContactForce => {
                ev::world_register_contact_force_callback(world, self.trampoline(), user_data)
            }
        };
        handle != 0
    }

    /// Clear the C callback slot. `false` means the slot refused it (a step is
    /// in flight); the slot still holds the pointer and may still dispatch.
    fn unregister(self, world: *mut WH) -> bool {
        let handle = match self {
            Self::Collision => ev::world_register_collision_callback(world, 0, 0),
            Self::ContactForce => ev::world_register_contact_force_callback(world, 0, 0),
        };
        handle != 0
    }
}

/// Registry guard. A poisoned lock is recovered: every write below is a plain
/// map update, so the state is always consistent even if a panic unwound while
/// the guard was held.
fn registry_lock() -> MutexGuard<'static, HashMap<usize, WorldListeners>> {
    LISTENERS
        .get_or_init(|| Mutex::new(HashMap::new()))
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Borrow the runtime a callback slot points at, or `None` for a null/unset/
/// retired slot.
fn runtime_of(user_data: *mut c_void) -> Option<&'static ListenerRuntime> {
    if user_data.is_null() {
        return None;
    }
    // SAFETY: the only addresses ever stored as `user_data` are
    // `Box::into_raw(Box::new(ListenerRuntime))` results, and the box outlives
    // the registration: it is freed only after the slot stopped pointing at it
    // (or, for `worldDestroy`, after the world that owned the slot is gone).
    let runtime = unsafe { &*(user_data as *const ListenerRuntime) };
    runtime.is_active().then_some(runtime)
}

/// Call one listener method with the cached method ID.
///
/// Attaches the calling (physics) thread as a daemon if it is not attached yet,
/// drops the result, and clears any pending Java exception. A throw is reported
/// to the JVM's own stderr through `ExceptionDescribe`; it never crosses back
/// into Rust.
fn call_listener(runtime: &ListenerRuntime, args: &[jvalue]) {
    let Some(vm) = JVM.get() else {
        // No registration ever succeeded in this process, so no listener can
        // have produced this slot. Nothing to call.
        return;
    };
    let Ok(mut env) = vm.attach_current_thread_as_daemon() else {
        // The JVM is shutting down (or the attach failed): an event that cannot
        // be delivered is dropped, exactly like a full ring buffer.
        return;
    };
    // SAFETY: `runtime.method` was resolved from the listener's own class with
    // exactly `runtime.kind`'s descriptor at registration time, `listener` is a
    // global reference to an instance of that class (or a default-method
    // implementor), and `args` is the argument list that descriptor declares.
    let result = unsafe {
        env.call_method_unchecked(
            runtime.listener.as_obj(),
            runtime.method,
            ReturnType::Primitive(Primitive::Void),
            args,
        )
    };
    drop(result);
    describe_and_clear_pending_exception(&mut env);
}

/// Print and clear a pending Java exception, if any.
///
/// The upcall entry points use this after every call that can throw: a pending
/// exception left behind would surface later, on an unrelated JNI call, at a
/// point where the host cannot associate it with the listener.
fn describe_and_clear_pending_exception(env: &mut JNIEnv) {
    if matches!(env.exception_check(), Ok(true)) {
        // Both calls only fail if the JVM itself is unusable, in which case the
        // event is already lost; the result carries no further information.
        let _ = env.exception_describe();
        let _ = env.exception_clear();
    }
}

/// Collision-event trampoline: the `CollisionEventFn` `mps-core` stores.
///
/// # Safety
///
/// Called by `mps-core` from inside `pipeline.step` with `user_data` being the
/// address returned by `Box::into_raw` in [`set_world_listener`], and `event`
/// pointing at a live `CollisionEventRecord` for the duration of the call.
unsafe extern "C" fn collision_trampoline(
    _world: *const c_void,
    event: *const CollisionEventRecord,
    user_data: *mut c_void,
) {
    crate::er::ffi_guard((), || {
        let Some(runtime) = runtime_of(user_data) else {
            return;
        };
        // SAFETY: the C dispatcher always passes the record it is currently
        // firing on; the reference only lives for this call.
        let Some(event) = (unsafe { event.as_ref() }) else {
            return;
        };
        let args = [
            jvalue {
                j: event.collider1 as jlong,
            },
            jvalue {
                j: event.collider2 as jlong,
            },
            jvalue {
                i: event.started.0 as jint,
            },
        ];
        call_listener(runtime, &args);
    })
}

/// Contact-force trampoline: the `ContactForceEventFn` `mps-core` stores.
///
/// # Safety
///
/// Same contract as [`collision_trampoline`].
unsafe extern "C" fn contact_force_trampoline(
    _world: *const c_void,
    event: *const ContactForceEventRecord,
    user_data: *mut c_void,
) {
    crate::er::ffi_guard((), || {
        let Some(runtime) = runtime_of(user_data) else {
            return;
        };
        // SAFETY: same contract as the collision trampoline.
        let Some(event) = (unsafe { event.as_ref() }) else {
            return;
        };
        let args = [
            jvalue {
                j: event.collider1 as jlong,
            },
            jvalue {
                j: event.collider2 as jlong,
            },
            jvalue {
                d: event.total_force.x,
            },
            jvalue {
                d: event.total_force.y,
            },
            jvalue {
                d: event.total_force.z,
            },
            jvalue {
                d: event.total_force_magnitude,
            },
            jvalue {
                d: event.max_force_direction.x,
            },
            jvalue {
                d: event.max_force_direction.y,
            },
            jvalue {
                d: event.max_force_direction.z,
            },
            jvalue {
                d: event.max_force_magnitude,
            },
        ];
        call_listener(runtime, &args);
    })
}

/// Resolve the JVM, the global reference and the method ID for one listener.
///
/// Nothing is registered or allocated when this returns `None`; the error slot
/// names the reason (a listener that does not implement the interface method is
/// the interesting case, and the pending `NoSuchMethodError` is described and
/// cleared here rather than escaping to the next JNI call).
fn resolve_listener(
    env: &mut JNIEnv,
    listener: &JObject<'_>,
    kind: EventKind,
) -> Option<(GlobalRef, JMethodID)> {
    let Ok(vm) = env.get_java_vm() else {
        er::set_error(er::ERR_INTERNAL, "the calling thread has no JavaVM");
        return None;
    };
    // First registration pins the JVM for the process; a later one finds it.
    let _ = JVM.get_or_init(|| vm);

    let Ok(global) = env.new_global_ref(listener) else {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "listener could not be pinned as a global reference",
        );
        return None;
    };
    let Ok(class) = env.get_object_class(listener) else {
        describe_and_clear_pending_exception(env);
        er::set_error(er::ERR_INVALID_ARGUMENT, "listener class is not reachable");
        return None;
    };
    match env.get_method_id(&class, kind.method_name(), kind.method_signature()) {
        Ok(method) => Some((global, method)),
        Err(_) => {
            // `get_method_id` leaves the JNI `NoSuchMethodError` pending: the
            // host sees the error slot, and the JVM does not see a stray throw.
            describe_and_clear_pending_exception(env);
            er::set_error(er::ERR_INVALID_ARGUMENT, kind.missing_method_message());
            None
        }
    }
}

/// Free one boxed runtime, releasing its global reference.
fn release_runtime(address: usize) {
    if address == 0 {
        return;
    }
    // SAFETY: the address came from `Box::into_raw` in [`set_world_listener`]
    // and was removed from the ledger exactly once, so this is the only owner.
    let runtime = unsafe { Box::from_raw(address as *mut ListenerRuntime) };
    runtime.retire();
    drop(runtime);
}

/// Unregister one event kind and free its runtime.
fn clear_kind(world_ptr: *mut WH, kind: EventKind) -> bool {
    let mut map = registry_lock();
    if !kind.unregister(world_ptr) {
        // A step owns the producer cache: the slot still holds the pointer, so
        // the box must stay alive (and the ledger entry must stay put) until the
        // host retries.
        return false;
    }
    let key = world_ptr as usize;
    let previous = map
        .get_mut(&key)
        .and_then(|entry| entry.slot_mut(kind).take());
    if map.get(&key).is_some_and(WorldListeners::is_empty) {
        map.remove(&key);
    }
    drop(map);
    if let Some(previous) = previous {
        release_runtime(previous);
    }
    true
}

/// Install `listener` as the listener for `kind` on `world`, replacing the
/// previous one.
fn set_world_listener(
    env: &mut JNIEnv,
    world: jlong,
    listener: &JObject<'_>,
    kind: EventKind,
) -> bool {
    if world == 0 {
        er::set_error(er::ERR_NULL_POINTER, "world is null");
        return false;
    }
    let world_ptr = wm(world);
    if world_ptr.is_null() {
        // `wm` already reported the forged/stale handle as ERR_INVALID_ARGUMENT.
        return false;
    }
    if listener.as_raw().is_null() {
        // A null listener is the Java spelling of "unregister this kind": the
        // overload is what lets a host clear one slot without touching the other.
        return clear_kind(world_ptr, kind);
    }
    let Some((listener_ref, method)) = resolve_listener(env, listener, kind) else {
        return false;
    };

    // Hold the ledger lock across the C call and the map update: the slot and
    // the map must agree on which box is current, or a concurrent replacement
    // could free the box the slot still points at.
    let mut map = registry_lock();
    if ev::world_set_event_dispatch_mode(world_ptr, DISPATCH_BOTH).0 == Bool::FALSE.0 {
        // A step is in flight, or the world died while we were resolving the
        // listener. The error slot names which.
        return false;
    }
    let address = Box::into_raw(Box::new(ListenerRuntime {
        listener: listener_ref,
        method,
        active: AtomicBool::new(true),
    })) as usize;
    if !kind.register(world_ptr, address) {
        // The slot never stored `address`, so freeing it cannot dangle; dropping
        // the box releases the global reference.
        release_runtime(address);
        return false;
    }
    let previous = map
        .entry(world_ptr as usize)
        .or_default()
        .slot_mut(kind)
        .replace(address);
    drop(map);
    if let Some(previous) = previous {
        // The slot has been overwritten, so no dispatch can still be using the
        // replaced box: releasing it here is what keeps re-registration from
        // leaking one global reference per call.
        release_runtime(previous);
    }
    true
}

/// Clear both listeners of a live world and restore the default dispatch mode.
fn clear_world_listeners(world_ptr: *mut WH) -> bool {
    let mut map = registry_lock();
    let key = world_ptr as usize;
    let mut cleared = Vec::new();
    let mut all_cleared = true;
    for kind in EventKind::ALL {
        if !kind.unregister(world_ptr) {
            all_cleared = false;
            continue;
        }
        if let Some(address) = map
            .get_mut(&key)
            .and_then(|entry| entry.slot_mut(kind).take())
        {
            cleared.push(address);
        }
    }
    if map.get(&key).is_some_and(WorldListeners::is_empty) {
        map.remove(&key);
    }
    if all_cleared {
        // Only when every slot really is empty: a refused slot may still fire,
        // and polling is the default state this entry is the inverse of.
        let _ = ev::world_set_event_dispatch_mode(world_ptr, DISPATCH_POLL);
    }
    drop(map);
    for address in cleared {
        release_runtime(address);
    }
    all_cleared
}

/// Detach every listener of `world` ahead of its destruction.
///
/// Returns the boxed runtimes that must be freed **after** `world_destroy` has
/// returned: the world may still be stepping when the slot refuses the
/// unregistration, and destroying it waits for that step, so no dispatch can be
/// running once [`release_detached`] is reached.
pub(crate) fn detach_world_listeners(world: *mut WH) -> [usize; 2] {
    let mut detached = [0usize; 2];
    let mut map = registry_lock();
    let Some(entry) = map.remove(&(world as usize)) else {
        return detached;
    };
    for (index, kind) in EventKind::ALL.iter().enumerate() {
        let Some(address) = entry.slot(*kind) else {
            continue;
        };
        // Retire first: if the slot refuses because a step owns it, a trampoline
        // that is already inside the box must see the flag and return without
        // touching the global reference this teardown is about to release.
        // SAFETY: ledger entry - the same ownership rule as `runtime_of`.
        unsafe { (*(address as *const ListenerRuntime)).retire() };
        let _ = kind.unregister(world);
        detached[index] = address;
    }
    detached
}

/// Free the runtimes [`detach_world_listeners`] returned. Must run only after
/// the owning world has been destroyed.
pub(crate) fn release_detached(detached: [usize; 2]) {
    for address in detached {
        release_runtime(address);
    }
}

// The three entries below are `jni_e_c!` invocations rather than hand-written
// `extern "system"` exports, for two reasons:
//
// * the macro derives `Java_org_polaris2023_mps_MPSNative_<name>` from the
//   method name, so a rename cannot leave the Java side pointing at nothing;
// * the generator (`crates/xtask/src/gen_java_natives.rs`) parses the same
//   invocation, so the `Object` parameter reaches the canonical Java
//   declaration list and a fixture can declare it (see `@ty Object` in
//   `macros.rs`).
//
// `jni_e_c` rather than `jni!` because these bodies need the environment
// itself: `jni!` injects its parameters macro-hygienically, which makes them
// invisible to the body, while `jni_e_c` names `env`/`class` in the invocation
// (their `@ty` arms delegate to `jni!`, so the `Object` kind still comes from
// the one shared table). The panic barrier, the export name and the
// `boolean`-as-`jbyte` wire shape are the same as every other entry.

// Register (or, with a null listener, clear) the collision-event listener.
// The entry switches the world to `Both` dispatch while a listener is
// registered, so the existing polling queues keep working unchanged.
jni_e_c!(boolean worldSetCollisionListener(env _env, class _class, long world, Object listener) {
    let mut env = _env;
    set_world_listener(&mut env, world, &listener, EventKind::Collision) as jbyte
});

// Register (or, with a null listener, clear) the contact-force-event listener.
// Same dispatch-mode rule as the collision setter above.
jni_e_c!(boolean worldSetContactForceListener(env _env, class _class, long world, Object listener) {
    let mut env = _env;
    set_world_listener(&mut env, world, &listener, EventKind::ContactForce) as jbyte
});

// Clear both listeners of a world and restore the `Poll` dispatch mode.
// Returns `false` (leaving the listeners registered) when a step is in flight:
// the C slot cannot be cleared while it may still dispatch.
jni_e_c!(boolean worldClearEventListeners(env _env, class _class, long world) {
    if world == 0 {
        er::set_error(er::ERR_NULL_POINTER, "world is null");
        return 0;
    }
    let world_ptr = wm(world);
    if world_ptr.is_null() {
        return 0;
    }
    clear_world_listeners(world_ptr) as jbyte
});
