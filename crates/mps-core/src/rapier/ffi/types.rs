pub use mps_formula::ffi::types::*;

use crate::rapier::error::{ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, clear_error, set_error};

/// Magic stamped into every live [`WorldHandle`] so a stale or forged `jlong`
/// can be detected instead of dereferenced (use-after-free / wild pointer).
pub const WORLD_HANDLE_MAGIC: u64 = 0x4D50535F_57524C44; // "MPS_WRLD"

/// The allocation a host holds as its world pointer.
///
/// It is a 16-byte shell around the boxed simulation state. `world_destroy`
/// frees the state (all of the world's memory) but never frees the shell, so a
/// destroyed world's address is never handed out again by the allocator. That
/// is what lets a stale pointer be rejected reliably: without it, a newer world
/// could be allocated at the same address and the stale pointer would silently
/// refer to it. The cost is 16 bytes per destroyed world.
pub struct WorldHandle {
    /// Equals [`WORLD_HANDLE_MAGIC`] while the world is alive and is zeroed by
    /// `world_destroy`. Liveness is decided by [`LIVE_WORLDS`]; this field is a
    /// consistency check that is safe to read, because the shell is never freed.
    pub magic: u64,
    /// The simulation state, boxed so the shell stays small. A plain `Box`
    /// (rather than `Option` or a `Deref` wrapper) keeps `handle.inner.a` and
    /// `handle.inner.b` borrowable at the same time, which about 200 call sites
    /// rely on. After `world_destroy` this box is dangling: it has been dropped
    /// in place and must not be touched. Only validated code reaches `inner`,
    /// and validation rejects a destroyed handle before any access.
    pub inner: Box<crate::rapier::world::PhysicsWorld>,
}

impl WorldHandle {
    /// Returns `true` if `ptr` is a world handle that is still alive.
    ///
    /// The answer comes from [`LIVE_WORLDS`], so a destroyed or forged pointer
    /// is rejected without being dereferenced. The previous check read `magic`
    /// through the pointer, which for a destroyed handle is a read of freed
    /// memory (AddressSanitizer: heap-use-after-free).
    ///
    /// # Safety
    /// Always safe to call: `ptr` is compared by address only. Kept `unsafe`
    /// so existing callers do not change.
    pub unsafe fn is_valid(ptr: *const WorldHandle) -> bool {
        live_world_lock(ptr).is_some()
    }
}

// ---------------------------------------------------------------------------
// Live-world registry
//
// Maps the address of every live `WorldHandle` to that world's lock. A pointer
// is accepted only while its address is registered, so validation never reads
// through the pointer itself: a destroyed or forged handle is rejected before
// any dereference.
//
// The registry owns each lock through an `Arc`. A caller clones the `Arc`,
// releases the registry, then waits on the world lock. A concurrent
// `world_destroy` cannot free that lock under the waiter, and after the wait the
// caller re-checks the registry, so a world destroyed while it waited is
// rejected instead of used.
//
// Addresses are never reused: `world_destroy` frees the world's state but keeps
// the 16-byte `WorldHandle` shell, so no newer world can be allocated at a
// destroyed world's address. A stale pointer therefore stays unregistered for
// the life of the process.
// ---------------------------------------------------------------------------

type WorldLock = std::sync::Arc<parking_lot::RwLock<()>>;

static LIVE_WORLDS: std::sync::LazyLock<parking_lot::RwLock<hashbrown::HashMap<usize, WorldLock>>> =
    std::sync::LazyLock::new(|| parking_lot::RwLock::new(hashbrown::HashMap::new()));

/// The lock of the live world at `ptr`, or `None` if `ptr` is not a live world.
fn live_world_lock(ptr: *const WorldHandle) -> Option<WorldLock> {
    LIVE_WORLDS.read().get(&(ptr as usize)).cloned()
}

/// Whether `ptr` is still registered with exactly this `lock`.
fn still_registered(ptr: *const WorldHandle, lock: &WorldLock) -> bool {
    LIVE_WORLDS
        .read()
        .get(&(ptr as usize))
        .is_some_and(|current| std::sync::Arc::ptr_eq(current, lock))
}

/// Register a freshly allocated world. Called once by `world_create`.
pub(crate) fn register_world(ptr: *mut WorldHandle) {
    let lock = std::sync::Arc::new(parking_lot::RwLock::new(()));
    LIVE_WORLDS.write().insert(ptr as usize, lock);
}

// ---------------------------------------------------------------------------
// Validated, serialised access to a `WorldHandle`
//
// Every `extern "C"` entry point that takes a world pointer goes through
// `world_mut` / `world_ref`. Both check null, alignment and registration in
// that order, take the world lock, then confirm the world is still registered.
// A handle that fails any check is reported through the thread-local error
// slot and never dereferenced.
//
// The lock is re-entrant per thread: a nested entry point call on the same
// world (for example a Java event callback that sets a body pose while
// `world_step` is running, or a `*_flag` wrapper that forwards to the checked
// variant) returns a guard that owns no lock instead of dead-locking on a
// non-reentrant `RwLock`.
// ---------------------------------------------------------------------------

thread_local! {
    /// Worlds currently locked by this thread, innermost last.
    static HELD_WORLDS: std::cell::RefCell<Vec<usize>> = const { std::cell::RefCell::new(Vec::new()) };
}

fn holds_world(ptr: *const WorldHandle) -> bool {
    let key = ptr as usize;
    HELD_WORLDS.with(|held| held.borrow().contains(&key))
}

type ReadGuard = parking_lot::ArcRwLockReadGuard<parking_lot::RawRwLock, ()>;
type WriteGuard = parking_lot::ArcRwLockWriteGuard<parking_lot::RawRwLock, ()>;

/// Read-side guard: owns the shared lock unless the calling thread already
/// holds the world (re-entrant path). The guard owns its lock through an
/// `Arc`; the lifetime only ties it to the borrowed `&WorldHandle`.
pub(crate) struct WorldRef<'a> {
    _guard: Option<ReadGuard>,
    key: usize,
    _world: std::marker::PhantomData<&'a WorldHandle>,
}

impl Drop for WorldRef<'_> {
    fn drop(&mut self) {
        if self._guard.is_some() {
            HELD_WORLDS.with(|held| {
                let mut held = held.borrow_mut();
                if let Some(pos) = held.iter().position(|k| *k == self.key) {
                    held.remove(pos);
                }
            });
        }
    }
}

/// Write-side guard: owns the exclusive lock unless the calling thread already
/// holds the world (re-entrant path).
pub(crate) struct WorldMut<'a> {
    _guard: Option<WriteGuard>,
    key: usize,
    _world: std::marker::PhantomData<&'a mut WorldHandle>,
}

impl Drop for WorldMut<'_> {
    fn drop(&mut self) {
        if self._guard.is_some() {
            HELD_WORLDS.with(|held| {
                let mut held = held.borrow_mut();
                if let Some(pos) = held.iter().position(|k| *k == self.key) {
                    held.remove(pos);
                }
            });
        }
    }
}

/// Null, alignment and registration checks shared by `world_ref` / `world_mut`.
/// Returns the world's lock without dereferencing `ptr`.
fn check_world(ptr: *const WorldHandle) -> Option<WorldLock> {
    if ptr.is_null() {
        set_error(ERR_NULL_POINTER, "world is null");
        return None;
    }
    if !(ptr as usize).is_multiple_of(std::mem::align_of::<WorldHandle>()) {
        set_error(ERR_INVALID_ARGUMENT, "world pointer is misaligned");
        return None;
    }
    let lock = live_world_lock(ptr);
    if lock.is_none() {
        set_error(
            ERR_INVALID_ARGUMENT,
            "world handle is stale or was not created by world_create",
        );
    }
    lock
}

/// Report a world that was destroyed while this thread waited for its lock.
fn report_destroyed_while_waiting() {
    set_error(
        ERR_INVALID_ARGUMENT,
        "world handle was destroyed while waiting for its lock",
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
    let lock = check_world(ptr)?;
    let key = ptr as usize;
    if holds_world(ptr) {
        // Re-entrant call on the same thread: the outer guard already owns the
        // lock, and taking it again would dead-lock on a non-reentrant lock.
        // SAFETY: registered, and this thread's outer guard keeps it alive.
        let handle: &'a WorldHandle = unsafe { &*ptr };
        clear_error();
        let guard = WorldRef {
            _guard: None,
            key,
            _world: std::marker::PhantomData,
        };
        return Some((guard, handle));
    }
    let guard = lock.read_arc();
    if !still_registered(ptr, &lock) {
        report_destroyed_while_waiting();
        return None;
    }
    HELD_WORLDS.with(|held| held.borrow_mut().push(key));
    // SAFETY: still registered while the read lock is held, and destroy needs
    // the write lock to unregister and free it.
    let handle: &'a WorldHandle = unsafe { &*ptr };
    clear_error();
    let guard = WorldRef {
        _guard: Some(guard),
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
    let lock = check_world(ptr)?;
    let key = ptr as usize;
    if holds_world(ptr) {
        // SAFETY: registered, and this thread's outer guard keeps it alive.
        let handle: &'a mut WorldHandle = unsafe { &mut *ptr };
        clear_error();
        let guard = WorldMut {
            _guard: None,
            key,
            _world: std::marker::PhantomData,
        };
        return Some((guard, handle));
    }
    let guard = lock.write_arc();
    if !still_registered(ptr, &lock) {
        report_destroyed_while_waiting();
        return None;
    }
    HELD_WORLDS.with(|held| held.borrow_mut().push(key));
    // SAFETY: still registered while the write lock is held.
    let handle: &'a mut WorldHandle = unsafe { &mut *ptr };
    clear_error();
    let guard = WorldMut {
        _guard: Some(guard),
        key,
        _world: std::marker::PhantomData,
    };
    Some((guard, handle))
}

#[cfg(feature = "anvilkit-bridge")]
pub struct AnvilKitAppHandle {
    pub(crate) inner: crate::rapier::anvilkit::AnvilKitAppState,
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
    pub(crate) inner: rapier3d::prelude::Collider,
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
/// Liveness comes from [`LIVE_WORLDS`], so a duplicate `world_destroy`, a
/// cross-thread race, or a pointer that never came from `world_create` reports
/// `ERR_INVALID_ARGUMENT` without reading through the pointer.
///
/// The world's state is freed; the 16-byte `WorldHandle` shell is kept on
/// purpose so its address is never reused (see [`WorldHandle`]).
///
/// # Safety
/// `ptr` may be any value; its world is freed only if it is a registered world.
pub(crate) unsafe fn destroy_world(ptr: *mut WorldHandle) {
    let Some(lock) = check_world(ptr) else {
        return;
    };
    if holds_world(ptr) {
        // Destroying a world from inside one of its own entry points (for
        // example an event callback) would free it under the outer call.
        set_error(
            ERR_INVALID_ARGUMENT,
            "world cannot be destroyed from inside one of its own calls",
        );
        return;
    }

    // Wait for every in-flight entry point on this world, then unregister it.
    // Only one caller can remove the entry, so a concurrent second destroy
    // reports an error instead of freeing again. Callers still waiting on
    // `lock` keep it alive through their `Arc`, see the entry gone, and back
    // out without touching the freed world.
    let guard = lock.write_arc();
    let removed = {
        let mut live = LIVE_WORLDS.write();
        let current = live.get(&(ptr as usize));
        if current.is_some_and(|current| std::sync::Arc::ptr_eq(current, &lock)) {
            live.remove(&(ptr as usize));
            true
        } else {
            false
        }
    };
    if !removed {
        set_error(
            ERR_INVALID_ARGUMENT,
            "world handle is stale or was already destroyed",
        );
        return;
    }

    // SAFETY: `ptr` was registered by `world_create` and is now unregistered
    // while its write lock is held, so no other caller can reach it.
    //
    // `drop_in_place` frees the boxed world and everything it owned (bodies,
    // colliders, caches, recordings). After it, `inner` is a dangling box that
    // must never be read or dropped again, and nothing does: every entry point
    // goes through the registry, which no longer lists this address, and the
    // shell itself is never freed (so its own drop glue never runs). Only the
    // 16-byte shell stays allocated, and its address is never reused.
    unsafe {
        (*ptr).magic = 0;
        std::ptr::drop_in_place(std::ptr::addr_of_mut!((*ptr).inner));
    }
    drop(guard);
    clear_error();
}
