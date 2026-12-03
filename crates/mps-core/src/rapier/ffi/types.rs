pub use mps_formula::ffi::types::*;

use crate::rapier::error::{ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, clear_error, set_error};

/// Magic stamped into every live [`WorldHandle`] so a stale or forged `jlong`
/// can be detected instead of dereferenced (use-after-free / wild pointer).
pub const WORLD_HANDLE_MAGIC: u64 = 0x4D50535F_57524C44; // "MPS_WRLD"

pub struct WorldHandle {
    /// Must equal [`WORLD_HANDLE_MAGIC`] while the handle is alive; zeroed by
    /// `world_destroy` before the allocation is freed.
    pub magic: u64,
    /// Heap-allocated so the returned guard borrows the allocation, not the
    /// handle itself. Every entry point takes this lock, so a second thread can
    /// never observe a half-updated `inner`.
    pub(crate) lock: Box<parking_lot::RwLock<()>>,
    pub inner: crate::rapier::world::PhysicsWorld,
}

impl WorldHandle {
    /// Returns `true` if `ptr` points to a live world handle (correct magic).
    ///
    /// # Safety
    /// `ptr` must be null or a pointer previously returned by `world_create`.
    pub unsafe fn is_valid(ptr: *const WorldHandle) -> bool {
        if ptr.is_null() || !(ptr as usize).is_multiple_of(std::mem::align_of::<Self>()) {
            return false;
        }
        // SAFETY: caller guarantees ptr is null or from world_create; reading the
        // magic word of a live allocation is fine, and for a freed handle the
        // read happens before any other deref — worst case we read freed memory
        // once, which is why world_destroy zeroes the magic instead of relying
        // on the allocator.
        unsafe { (*ptr).magic == WORLD_HANDLE_MAGIC }
    }

    /// Create the heap-allocated lock of a fresh handle.
    pub(crate) fn new_lock() -> Box<parking_lot::RwLock<()>> {
        Box::new(parking_lot::RwLock::new(()))
    }
}

// ---------------------------------------------------------------------------
// Validated, serialised access to a `WorldHandle`
//
// Every `extern "C"` entry point that takes a world pointer goes through
// `world_mut` / `world_ref`. Both routines perform the same four checks in this
// order — null, alignment, magic — and only then take the lock; a handle that
// fails any check is reported through the thread-local error slot and never
// dereferenced as a world.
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

/// Read-side guard: owns the shared lock unless the calling thread already
/// holds the world (re-entrant path).
pub(crate) struct WorldRef<'a> {
    _guard: Option<parking_lot::RwLockReadGuard<'a, ()>>,
    key: usize,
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
    _guard: Option<parking_lot::RwLockWriteGuard<'a, ()>>,
    key: usize,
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

/// Validate `ptr` and acquire shared access to the world.
///
/// # Safety
/// `ptr` must be null or a live pointer returned by `world_create`.
pub(crate) unsafe fn world_ref<'a>(
    ptr: *const WorldHandle,
) -> Option<(WorldRef<'a>, &'a WorldHandle)> {
    if ptr.is_null() {
        set_error(ERR_NULL_POINTER, "world is null");
        return None;
    }
    if !(ptr as usize).is_multiple_of(std::mem::align_of::<WorldHandle>()) {
        set_error(ERR_INVALID_ARGUMENT, "world pointer is misaligned");
        return None;
    }
    // SAFETY: non-null and aligned, so reading `magic` is well-formed for any
    // pointer the caller obtained from `world_create`.
    if unsafe { (*ptr).magic } != WORLD_HANDLE_MAGIC {
        set_error(
            ERR_INVALID_ARGUMENT,
            "world handle is stale or was not created by world_create",
        );
        return None;
    }
    let key = ptr as usize;
    if holds_world(ptr) {
        // Re-entrant call on the same thread: the outer guard already owns the
        // lock, and taking it again would dead-lock on a non-reentrant lock.
        let handle: &'a WorldHandle = unsafe { &*ptr };
        clear_error();
        return Some((WorldRef { _guard: None, key }, handle));
    }
    let lock: &'a parking_lot::RwLock<()> = unsafe { &(*ptr).lock };
    let guard = lock.read();
    HELD_WORLDS.with(|held| held.borrow_mut().push(key));
    let handle: &'a WorldHandle = unsafe { &*ptr };
    clear_error();
    Some((
        WorldRef {
            _guard: Some(guard),
            key,
        },
        handle,
    ))
}

/// Validate `ptr` and acquire exclusive access to the world.
///
/// # Safety
/// `ptr` must be null or a live pointer returned by `world_create`.
pub(crate) unsafe fn world_mut<'a>(
    ptr: *mut WorldHandle,
) -> Option<(WorldMut<'a>, &'a mut WorldHandle)> {
    if ptr.is_null() {
        set_error(ERR_NULL_POINTER, "world is null");
        return None;
    }
    if !(ptr as usize).is_multiple_of(std::mem::align_of::<WorldHandle>()) {
        set_error(ERR_INVALID_ARGUMENT, "world pointer is misaligned");
        return None;
    }
    // SAFETY: non-null and aligned, so reading `magic` is well-formed for any
    // pointer the caller obtained from `world_create`.
    if unsafe { (*ptr).magic } != WORLD_HANDLE_MAGIC {
        set_error(
            ERR_INVALID_ARGUMENT,
            "world handle is stale or was not created by world_create",
        );
        return None;
    }
    let key = ptr as usize;
    if holds_world(ptr) {
        let handle: &'a mut WorldHandle = unsafe { &mut *ptr };
        clear_error();
        return Some((WorldMut { _guard: None, key }, handle));
    }
    let lock: &'a parking_lot::RwLock<()> = unsafe { &(*ptr).lock };
    let guard = lock.write();
    HELD_WORLDS.with(|held| held.borrow_mut().push(key));
    let handle: &'a mut WorldHandle = unsafe { &mut *ptr };
    clear_error();
    Some((
        WorldMut {
            _guard: Some(guard),
            key,
        },
        handle,
    ))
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

/// Validate `ptr`, then claim and free it exactly once.
///
/// The magic word is the first field of an 8-byte-aligned allocation, so it can
/// be claimed with a compare-exchange: only one caller can move it from
/// [`WORLD_HANDLE_MAGIC`] to zero, and every later call — a duplicate
/// `world_destroy`, a cross-thread race, or a pointer that never came from
/// `world_create` — reports `ERR_INVALID_ARGUMENT` instead of freeing the same
/// allocation twice.
///
/// # Safety
/// `ptr` must be null or a pointer previously returned by `world_create`.
pub(crate) unsafe fn destroy_world(ptr: *mut WorldHandle) {
    if ptr.is_null() {
        set_error(ERR_NULL_POINTER, "world is null");
        return;
    }
    if !(ptr as usize).is_multiple_of(std::mem::align_of::<WorldHandle>()) {
        set_error(ERR_INVALID_ARGUMENT, "world pointer is misaligned");
        return;
    }
    // Cheap pre-check: a handle that was already destroyed is rejected without
    // touching the lock that lives inside the (freed) allocation.
    if unsafe { (*ptr).magic } != WORLD_HANDLE_MAGIC {
        set_error(
            ERR_INVALID_ARGUMENT,
            "world handle is stale or was already destroyed",
        );
        return;
    }

    // Serialise destroy against every in-flight entry point. The second check
    // inside the lock closes the race between two concurrent destroys: the
    // loser sees magic == 0 and reports an error instead of freeing again.
    let lock = unsafe { &(*ptr).lock };
    let guard = lock.write();
    if unsafe { (*ptr).magic } != WORLD_HANDLE_MAGIC {
        set_error(
            ERR_INVALID_ARGUMENT,
            "world handle is stale or was already destroyed",
        );
        return;
    }
    unsafe { (*ptr).magic = 0 };

    // The lock lives inside the allocation that is about to be freed: releasing
    // it would touch freed memory, so the guard is leaked deliberately.
    std::mem::forget(guard);
    drop(unsafe { Box::from_raw(ptr) });
    clear_error();
}
