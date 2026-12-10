pub use mps_formula::ffi::types::*;

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_UNSUPPORTED, clear_error, set_error,
};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// Magic stamped into every live [`WorldHandle`] so a stale or forged `jlong`
/// can be detected instead of dereferenced (use-after-free / wild pointer).
pub const WORLD_HANDLE_MAGIC: u64 = 0x4D50535F_57524C44; // "MPS_WRLD"

/// The allocation a host holds as its world pointer.
///
/// It is a shell around the boxed simulation state. `world_destroy` frees the
/// state (all of the world's memory) but never frees the shell, so a destroyed
/// world's address is never handed out again by the allocator. That is what
/// lets a stale pointer be rejected reliably: without it, a newer world could
/// be allocated at the same address and the stale pointer would silently refer
/// to it. The cost is one shell per destroyed world.
///
/// The gate lives *inside* the shell rather than in the registry. An earlier
/// version kept `Arc<RwLock<()>>` in a global `LIVE_WORLDS` map, so every FFI
/// call paid two registry read locks, two hash lookups and two `Arc` refcount
/// round trips (~25-35 ns of the ~40-60 ns lock layer) just to find the lock it
/// was about to take. The shell is stable memory, so the gate can be inline and
/// the fast path is one table probe plus one lock operation.
pub struct WorldHandle {
    /// Equals [`WORLD_HANDLE_MAGIC`] while the world is alive and is zeroed by
    /// `world_destroy`. Liveness is decided by the registry; this field is a
    /// consistency check that is safe to read, because the shell is never freed.
    pub magic: u64,
    /// Access gate of this world: the shared/exclusive lock plus the liveness
    /// bit that lets a waiter that lost the race to `world_destroy` back out.
    pub(crate) gate: WorldGate,
    /// Step-end published read-only pose snapshot. It lives in the shell rather
    /// than in `inner` precisely so the lock-free mirror reads can reach it
    /// without acquiring the gate, i.e. without waiting for a running step.
    pub(crate) mirror: crate::rapier::mirror::BodyMirror,
    /// Lock-free force/torque ingress. Like the mirror it lives in the shell so
    /// the hot write entries can reach it without taking the gate.
    pub(crate) ingress: crate::rapier::ingress::CommandIngress,
    /// The simulation state, boxed so the shell stays small. A plain `Box`
    /// (rather than `Option` or a `Deref` wrapper) keeps `handle.inner.a` and
    /// `handle.inner.b` borrowable at the same time, which about 200 call sites
    /// rely on. After `world_destroy` this box is dangling: it has been dropped
    /// in place and must not be touched. Only validated code reaches `inner`,
    /// and validation rejects a destroyed handle before any access.
    pub inner: Box<crate::rapier::world::PhysicsWorld>,
}

impl WorldHandle {
    /// Allocate a world shell and register it. Called once by `world_create`.
    ///
    /// Registration happens before the pointer is returned to the host, so no
    /// caller can observe a half-initialised world.
    pub(crate) fn create(world: crate::rapier::world::PhysicsWorld) -> *mut WorldHandle {
        let handle = Box::into_raw(Box::new(WorldHandle {
            magic: WORLD_HANDLE_MAGIC,
            gate: WorldGate::new(),
            mirror: crate::rapier::mirror::BodyMirror::new(),
            ingress: crate::rapier::ingress::CommandIngress::new(),
            inner: Box::new(world),
        }));
        register_world(handle);
        handle
    }

    /// Returns `true` if `ptr` is a world handle that is still alive.
    ///
    /// The answer comes from the registry, so a destroyed or forged pointer is
    /// rejected without being dereferenced.
    ///
    /// # Safety
    /// Always safe to call: `ptr` is compared by address only. Kept `unsafe`
    /// so existing callers do not change.
    pub unsafe fn is_valid(ptr: *const WorldHandle) -> bool {
        registry_contains(ptr as usize)
    }
}

// ---------------------------------------------------------------------------
// Per-world gate
//
// One `RwLock` per world, inline in the handle: queries take it shared, every
// mutation and `world_step` take it exclusively. Parking is left to
// `parking_lot` on purpose — `world_step` holds the exclusive side for a whole
// frame (tens of microseconds to milliseconds), so a hand-rolled spinlock would
// only burn the waiter's core for that entire window while hiding the fact that
// there is nothing to spin on.
//
// `alive` is written under the exclusive side and read after a guard has been
// acquired: a thread that waited for a `world_destroy` to finish finds it
// cleared and reports an error instead of touching freed state.
// ---------------------------------------------------------------------------

pub(crate) struct WorldGate {
    lock: parking_lot::RwLock<()>,
    alive: AtomicBool,
}

impl WorldGate {
    pub(crate) const fn new() -> Self {
        Self {
            lock: parking_lot::RwLock::new(()),
            alive: AtomicBool::new(true),
        }
    }

    /// Acquire shared access, or `None` if the world was destroyed while this
    /// thread waited.
    fn shared(&self) -> Option<parking_lot::RwLockReadGuard<'_, ()>> {
        let guard = self.lock.read();
        self.alive.load(Ordering::Acquire).then_some(guard)
    }

    /// Acquire exclusive access, or `None` if the world was destroyed while
    /// this thread waited.
    fn guarded_exclusive(&self) -> Option<parking_lot::RwLockWriteGuard<'_, ()>> {
        let guard = self.lock.write();
        self.alive.load(Ordering::Acquire).then_some(guard)
    }

    /// Acquire exclusive access for `world_destroy`, which must serialise with
    /// a second destroy even when the liveness bit is already clear.
    fn exclusive_for_destroy(&self) -> parking_lot::RwLockWriteGuard<'_, ()> {
        self.lock.write()
    }

    /// Clear the liveness bit. Requires the exclusive side.
    fn mark_dead(&self) {
        self.alive.store(false, Ordering::Release);
    }
}

// ---------------------------------------------------------------------------
// Live-world registry
//
// A fixed-slot, lock-free open-addressing table of handle addresses. Reads are
// a single relaxed/acquire load per probe, so validation no longer contends on
// a process-global `RwLock` cache line — that lock was the dominant per-call
// cost and the only part that degraded linearly with thread count.
//
// Addresses are never reused (`world_destroy` keeps the shell), so a slot may
// be tombstoned but never re-pointed at a different world. A destroyed world
// therefore stays unregistered for the life of the process.
//
// The table is sized for `REGISTRY_SLOTS - 1` concurrent worlds, which is far
// beyond any host that creates its worlds through this ABI. Past that, insertion
// degrades to a mutex-guarded `HashSet`; it is consulted only when a probe runs
// into an empty slot (i.e. on the not-found path) and only once overflow has
// actually happened, so the fast path never pays for it.
// ---------------------------------------------------------------------------

const SLOT_EMPTY: usize = 0;
const SLOT_TOMBSTONE: usize = 1;
const REGISTRY_SLOTS: usize = 4096;
const REGISTRY_MASK: usize = REGISTRY_SLOTS - 1;

static REGISTRY: [AtomicUsize; REGISTRY_SLOTS] =
    [const { AtomicUsize::new(SLOT_EMPTY) }; REGISTRY_SLOTS];
static OVERFLOW_ACTIVE: AtomicBool = AtomicBool::new(false);
static OVERFLOW: std::sync::LazyLock<parking_lot::Mutex<hashbrown::HashSet<usize>>> =
    std::sync::LazyLock::new(|| parking_lot::Mutex::new(hashbrown::HashSet::new()));

/// Start index for `addr`: a 64-bit multiplicative hash (Fibonacci hashing)
/// masked to the table size. Addresses from the allocator are 16-byte aligned,
/// so the low bits carry no entropy and are shifted out.
fn registry_slot(addr: usize) -> usize {
    ((addr as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 17) as usize & REGISTRY_MASK
}

fn overflow_contains(addr: usize) -> bool {
    OVERFLOW_ACTIVE.load(Ordering::Acquire) && OVERFLOW.lock().contains(&addr)
}

/// Whether `addr` is the address of a world that is still registered.
fn registry_contains(addr: usize) -> bool {
    if addr <= SLOT_TOMBSTONE {
        return false;
    }
    let mut slot = registry_slot(addr);
    for _ in 0..REGISTRY_SLOTS {
        let current = REGISTRY[slot].load(Ordering::Acquire);
        if current == SLOT_EMPTY {
            return overflow_contains(addr);
        }
        if current == addr {
            return true;
        }
        slot = (slot + 1) & REGISTRY_MASK;
    }
    overflow_contains(addr)
}

/// Register a freshly allocated world. Called once by `WorldHandle::create`.
fn register_world(ptr: *mut WorldHandle) {
    let addr = ptr as usize;
    let mut slot = registry_slot(addr);
    let mut tombstone: Option<usize> = None;
    for _ in 0..REGISTRY_SLOTS {
        let current = REGISTRY[slot].load(Ordering::Acquire);
        match current {
            SLOT_EMPTY => {
                let (target, expected) = match tombstone {
                    Some(index) => (index, SLOT_TOMBSTONE),
                    None => (slot, SLOT_EMPTY),
                };
                if REGISTRY[target]
                    .compare_exchange(expected, addr, Ordering::AcqRel, Ordering::Acquire)
                    .is_ok()
                {
                    return;
                }
            }
            SLOT_TOMBSTONE => {
                tombstone.get_or_insert(slot);
            }
            current if current == addr => return,
            _ => {}
        }
        slot = (slot + 1) & REGISTRY_MASK;
    }
    // The table is full of live entries: publish through the overflow set. The
    // flag is raised before the insert so a concurrent lookup that misses the
    // table also looks here.
    OVERFLOW_ACTIVE.store(true, Ordering::Release);
    OVERFLOW.lock().insert(addr);
}

/// Unregister a world. Called once by `destroy_world`, under its exclusive gate.
fn unregister_world(addr: usize) {
    let mut slot = registry_slot(addr);
    for _ in 0..REGISTRY_SLOTS {
        let current = REGISTRY[slot].load(Ordering::Acquire);
        if current == SLOT_EMPTY {
            break;
        }
        if current == addr {
            let _ = REGISTRY[slot].compare_exchange(
                addr,
                SLOT_TOMBSTONE,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
            return;
        }
        slot = (slot + 1) & REGISTRY_MASK;
    }
    if OVERFLOW_ACTIVE.load(Ordering::Acquire) {
        OVERFLOW.lock().remove(&addr);
    }
}

// ---------------------------------------------------------------------------
// Validated, serialised access to a `WorldHandle`
//
// Every `extern "C"` entry point that takes a world pointer goes through
// `world_ref` / `world_mut`. Both check null, alignment and registration in
// that order, take the world gate, then confirm the world is still alive.
// A handle that fails any check is reported through the thread-local error
// slot and never dereferenced.
//
// Re-entrancy is a caller error, not a supported path: a thread that already owns
// this world's gate must not take it again. `parking_lot::RwLock` is not
// re-entrant, so a nested shared acquisition blocks forever behind a queued
// writer, and a nested exclusive one aliases the outer `&mut` — undefined
// behaviour under the Rust memory model even though it is single-threaded.
//
// Every in-crate nesting was removed when the composition helpers (`voxel`,
// `fracture_mesh`, `anvilkit`, `query`, `rope_knot`) started calling the
// borrow-taking `*_impl` functions instead of re-entering the FFI. A nested call
// is therefore refused through the error slot. This is what makes the documented
// callback contract in `events` an enforced rule instead of a silently violated
// one: an event / hook / pair-filter callback that calls back into a gate-taking
// entry now gets `ERR_UNSUPPORTED` rather than a fabricated second reference.
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum HeldMode {
    Shared,
    Exclusive,
}

thread_local! {
    /// Worlds currently locked by this thread, innermost last.
    static HELD_WORLDS: std::cell::RefCell<Vec<(usize, HeldMode)>> =
        const { std::cell::RefCell::new(Vec::new()) };
}

fn held_mode(ptr: *const WorldHandle) -> Option<HeldMode> {
    let key = ptr as usize;
    HELD_WORLDS.with(|held| {
        held.borrow()
            .iter()
            .find_map(|(k, mode)| (*k == key).then_some(*mode))
    })
}

fn release_held(key: usize) {
    HELD_WORLDS.with(|held| {
        let mut held = held.borrow_mut();
        if let Some(pos) = held.iter().position(|(k, _)| *k == key) {
            held.remove(pos);
        }
    });
}

/// Read-side guard: owns the shared side of the gate for as long as it lives.
/// The lifetime only ties it to the borrowed `&WorldHandle`.
pub(crate) struct WorldRef<'a> {
    _guard: parking_lot::RwLockReadGuard<'a, ()>,
    key: usize,
    _world: std::marker::PhantomData<&'a WorldHandle>,
}

impl Drop for WorldRef<'_> {
    fn drop(&mut self) {
        release_held(self.key);
    }
}

/// Write-side guard: owns the exclusive side of the gate for as long as it lives.
pub(crate) struct WorldMut<'a> {
    _guard: parking_lot::RwLockWriteGuard<'a, ()>,
    key: usize,
    _world: std::marker::PhantomData<&'a mut WorldHandle>,
}

impl Drop for WorldMut<'_> {
    fn drop(&mut self) {
        release_held(self.key);
    }
}

/// Null, alignment and registration checks shared by `world_ref` / `world_mut`.
/// Returns the handle address without dereferencing `ptr`.
fn check_world(ptr: *const WorldHandle) -> Option<usize> {
    if ptr.is_null() {
        set_error(ERR_NULL_POINTER, "world is null");
        return None;
    }
    let addr = ptr as usize;
    if !addr.is_multiple_of(std::mem::align_of::<WorldHandle>()) {
        set_error(ERR_INVALID_ARGUMENT, "world pointer is misaligned");
        return None;
    }
    if !registry_contains(addr) {
        set_error(
            ERR_INVALID_ARGUMENT,
            "world handle is stale or was not created by world_create",
        );
        return None;
    }
    Some(addr)
}

/// Validate `ptr` and borrow the handle **without** taking the world gate.
///
/// Only the shell's lock-free fields (currently `mirror`) may be read through
/// the result: `inner` is mutated by whichever thread holds the exclusive gate,
/// so touching it here would be a data race.
///
/// # Safety
/// `ptr` may be any value; it is dereferenced only after it is confirmed to be
/// a live world, and the returned reference must not outlive the call.
pub(crate) unsafe fn world_handle_unlocked<'a>(ptr: *const WorldHandle) -> Option<&'a WorldHandle> {
    check_world(ptr)?;
    // SAFETY: registered, so the shell is live memory (shells are never freed).
    Some(unsafe { &*ptr })
}

/// Report a world that was destroyed while this thread waited for its gate.
fn report_destroyed_while_waiting() {
    set_error(
        ERR_INVALID_ARGUMENT,
        "world handle was destroyed while waiting for its lock",
    );
}

/// Report a nested call on a world this thread is already inside.
///
/// Taking the gate twice on one thread is never correct: the shared side can
/// block forever behind a queued writer, and the exclusive side would alias the
/// outer `&mut`. Callers inside the crate use the `*_impl` functions instead.
fn report_nested_call() {
    set_error(
        ERR_UNSUPPORTED,
        "world cannot be re-entered from inside one of its own calls",
    );
}

/// Validate `ptr` and acquire shared access to the world.
///
/// # Safety
/// `ptr` may be any value; it is dereferenced only after it is confirmed to be
/// a live world, and the returned reference must not outlive the guard.
pub(crate) unsafe fn world_ref<'a>(
    ptr: *const WorldHandle,
) -> Option<(WorldRef<'a>, &'a WorldHandle)> {
    let key = check_world(ptr)?;
    // Nested call of any kind: the outer guard already owns the gate. See the
    // re-entrancy note in the module comment.
    if held_mode(ptr).is_some() {
        report_nested_call();
        return None;
    }

    // SAFETY: registered, so the shell is live memory (shells are never freed).
    let gate = unsafe { &(*ptr).gate };
    let Some(guard) = gate.shared() else {
        report_destroyed_while_waiting();
        return None;
    };
    HELD_WORLDS.with(|held| held.borrow_mut().push((key, HeldMode::Shared)));
    // SAFETY: still alive while the shared gate is held, and destroy needs the
    // exclusive side to clear the liveness bit and free the state.
    let handle: &'a WorldHandle = unsafe { &*ptr };
    clear_error();
    let guard = WorldRef {
        _guard: guard,
        key,
        _world: std::marker::PhantomData,
    };
    Some((guard, handle))
}

/// Validate `ptr` and acquire exclusive access to the world.
///
/// # Safety
/// Same contract as [`world_ref`].
pub(crate) unsafe fn world_mut<'a>(
    ptr: *mut WorldHandle,
) -> Option<(WorldMut<'a>, &'a mut WorldHandle)> {
    let key = check_world(ptr)?;
    if held_mode(ptr).is_some() {
        // Nested call: taking the exclusive side again would hand out a second
        // `&mut` while the outer one is live. Refused, not tolerated.
        report_nested_call();
        return None;
    }

    // SAFETY: registered, so the shell is live memory (shells are never freed).
    let gate = unsafe { &(*ptr).gate };
    let Some(guard) = gate.guarded_exclusive() else {
        report_destroyed_while_waiting();
        return None;
    };
    HELD_WORLDS.with(|held| held.borrow_mut().push((key, HeldMode::Exclusive)));
    // SAFETY: still alive while the exclusive gate is held.
    let handle: &'a mut WorldHandle = unsafe { &mut *ptr };
    clear_error();
    let guard = WorldMut {
        _guard: guard,
        key,
        _world: std::marker::PhantomData,
    };
    Some((guard, handle))
}

// ---------------------------------------------------------------------------
// Batch request records
// ---------------------------------------------------------------------------

/// One entry of `world_batch_add_forces_at_points`: the target body, the
/// world-space point the force is applied at, and the force vector itself.
///
/// The torque contribution is `(point - body.world_com) x force`, exactly like
/// the single-body `rigid_body_add_force_at_point`; the linear part is simply
/// `force`.
///
/// `handle` is the packed opaque handle returned by the body insert entries
/// (ABI encoding, generation included), **not** an arena index: decoding it as
/// a bare slot index would address whatever body later reused that slot.
///
/// Flat `#[repr(C)]`, so a host can pass a contiguous array plus a count to
/// `world_batch_add_forces_at_points`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ForceAtPointRequest {
    pub handle: RigidBodyHandleRaw,
    pub point: Vec3,
    pub force: Vec3,
}

#[cfg(feature = "anvilkit-bridge")]
pub struct AnvilKitAppHandle {
    /// Cleared by `anvilkit_app_destroy` before the box is freed, so a second
    /// destroy of the same pointer is a reported error instead of a double free.
    /// The shell is still freed (unlike a world handle): the lock only orders
    /// the check against a concurrent entry.
    pub(crate) gate: AnvilKitAppGate,
    pub(crate) inner: crate::rapier::anvilkit::AnvilKitAppState,
}

/// Liveness of one anvilkit app. `alive` is swapped to `false` exactly once,
/// under `lock`, by `anvilkit_app_destroy`.
#[cfg(feature = "anvilkit-bridge")]
pub struct AnvilKitAppGate {
    pub(crate) lock: parking_lot::Mutex<()>,
    pub(crate) alive: std::sync::atomic::AtomicBool,
}

#[cfg(feature = "anvilkit-bridge")]
impl AnvilKitAppGate {
    pub(crate) fn new() -> Self {
        Self {
            lock: parking_lot::Mutex::new(()),
            alive: std::sync::atomic::AtomicBool::new(true),
        }
    }
}

pub struct RigidBodyBuilderHandle {
    pub(crate) inner: rapier3d::prelude::RigidBodyBuilder,
}

/// Opaque FFI wrapper for a **built** collider — the pointer returned by
/// `collider_builder_build` / `world_copy_collider` and consumed by
/// `world_insert_collider*` / `collider_destroy_raw`.
///
/// Keeps the Rapier `Collider` type name out of `rigid_body.h` so the header
/// stays self-contained C (same pattern as `RigidBodyBuilderHandle` /
/// `ColliderBuilderHandle`): cbindgen only emits
/// `typedef struct ColliderMemHandle ColliderMemHandle;`. A single-field repr(Rust)
/// struct has the same size/alignment as the wrapped collider, so boxing this
/// is layout-equivalent to boxing the `rapier3d::prelude::Collider` directly.
pub struct ColliderMemHandle {
    /// Visible to the test mirror. The wrapper stays out of the C header
    /// (cbindgen emits an opaque typedef), so this visibility does not change
    /// the published ABI or the layout.
    pub inner: rapier3d::prelude::Collider,
    /// Retained voxel source grid, handed over to the world by
    /// `world_insert_collider*`. It travels with the handle instead of a
    /// thread-local slot so building on one thread and inserting on another
    /// cannot silently drop the grid, and so two builds without an insert
    /// cannot attach the wrong grid to a collider.
    pub(crate) voxel_source: Option<crate::rapier::voxel::VoxelCache>,
}

/// Opaque FFI wrapper for a **built** rigid body — the pointer returned by
/// `rigid_body_builder_build` / `world_copy_rigid_body` and consumed by
/// `world_insert_rigid_body` / `rigid_body_destroy_raw`.
///
/// Keeps the Rapier `RigidBody` type name out of `rigid_body.h` so the header
/// stays self-contained C. Named `RigidBodyMemHandle` (not `RigidBodyHandle`,
/// which is Rapier's index handle imported all over this crate) and follows
/// the `memory_handle` parameter name used by the FFI docs. A single-field
/// repr(Rust) struct has the same size/alignment as the wrapped body, so
/// boxing this is layout-equivalent to boxing the `rapier3d::dynamics::RigidBody`
/// directly.
pub struct RigidBodyMemHandle {
    pub(crate) inner: rapier3d::dynamics::RigidBody,
}

pub struct ColliderBuilderHandle {
    pub(crate) inner: rapier3d::prelude::ColliderBuilder,
    /// Retained voxel source grid + options when this builder was created from
    /// a voxel (so the resulting collider can be edited in place later).
    pub(crate) voxel_source: Option<crate::rapier::voxel::VoxelCache>,
}

pub struct JointBuilderHandle {
    pub(crate) inner: crate::rapier::joints::JointBuilderKind,
}

pub struct CharacterControllerHandle {
    pub(crate) inner: crate::rapier::controller::CharacterControllerState,
}

pub struct RTreeHandle {
    pub(crate) inner: rapier3d::geometry::user_index::GenericAabbIndex,
}

pub struct CRbTreeHandle {
    pub(crate) inner: crate::rapier::crbtree::CRbTreeIndex,
}

/// Validate `ptr`, then unregister it and free its world exactly once.
///
/// Liveness comes from the registry, so a duplicate `world_destroy`, a
/// cross-thread race, or a pointer that never came from `world_create` reports
/// `ERR_INVALID_ARGUMENT` without reading through the pointer.
///
/// The world's state is freed; the shell is kept on purpose so its address is
/// never reused (see [`WorldHandle`]).
///
/// # Safety
/// `ptr` may be any value; its world is freed only if it is a registered world.
pub(crate) unsafe fn destroy_world(ptr: *mut WorldHandle) {
    let Some(addr) = check_world(ptr) else {
        return;
    };
    if held_mode(ptr).is_some() {
        // Destroying a world from inside one of its own entry points (for
        // example an event callback) would free it under the outer call.
        set_error(
            ERR_INVALID_ARGUMENT,
            "world cannot be destroyed from inside one of its own calls",
        );
        return;
    }

    // Wait for every in-flight entry point on this world, then unregister it.
    //
    // SAFETY: registered, so the shell is live memory (shells are never freed).
    let gate = unsafe { &(*ptr).gate };
    let guard = gate.exclusive_for_destroy();
    // A second destroy racing the first finds the entry gone and reports an
    // error instead of freeing again. Callers still blocked on the gate wake up
    // after this guard drops, see the liveness bit cleared, and back out
    // without touching the freed state.
    unregister_world(addr);
    gate.mark_dead();
    // SAFETY: `ptr` was registered by `world_create` and is now unregistered
    // while its exclusive gate is held, so no other caller can reach it.
    //
    // `drop_in_place` frees the boxed world and everything it owned (bodies,
    // colliders, caches, recordings). After it, `inner` is a dangling box that
    // must never be read or dropped again, and nothing does: every entry point
    // goes through the registry, which no longer lists this address, and the
    // shell itself is never freed (so its own drop glue never runs).
    unsafe {
        (*ptr).magic = 0;
        std::ptr::drop_in_place(std::ptr::addr_of_mut!((*ptr).inner));
    }
    drop(guard);
    clear_error();
}
