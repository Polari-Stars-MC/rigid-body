//! Stable-id metadata registries — the shared shape behind every per-body
//! manager in the world (`articulations`, `character_bodies`, `sensor_zones`,
//! `vehicle_controllers`, `tire_models`, `servo_bodies`,
//! `fracture_mesh_bodies`, `hair_systems`, `rope_knots`).
//!
//! Each of those was previously a `HashMap<u32, T>` + `_next_id: u32` pair
//! with a hand-rolled create/get/remove dance per module. This consolidates
//! them into one type with two guarantees:
//!
//! * ids are monotonic and are never reused while the registry lives: a stale
//!   id can never resolve to a different object (stable across a session, safe
//!   to hold on the caller side);
//! * the id space is not wrapped. After `u32::MAX - 1` inserts the registry
//!   reports `ERR_CAPACITY` and hands out `u32::MAX`, which is reserved as the
//!   "allocation failed" sentinel; recycling ids after 4 billion creations
//!   would silently retarget a caller's handle to a different object.

use crate::rapier::error::{ERR_CAPACITY, set_error};
use std::collections::{HashMap, HashSet};
use std::sync::{Mutex, OnceLock};

/// A `HashMap` keyed by internally allocated, monotonically increasing ids.
///
/// `pub` (rather than `pub(crate)`) only so `mps-test` can unit-test it per
/// the module-mirror rule; nothing outside `mps-core`
/// consumes it, and it never appears in the generated C header.
pub struct IdRegistry<T> {
    /// Backing map. Keep private use via the methods below in production
    /// code; direct access exists for tests only.
    pub map: HashMap<u32, T>,
    /// Next id handed out by [`IdRegistry::insert`]; wraps at `u32::MAX`.
    pub next_id: u32,
}

impl<T> Default for IdRegistry<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> IdRegistry<T> {
    pub fn new() -> Self {
        Self {
            map: HashMap::new(),
            next_id: 0,
        }
    }

    /// Inserts `value` under a fresh monotonic id and returns that id.
    ///
    /// Returns `u32::MAX` (and sets `ERR_CAPACITY`) when the id space is
    /// exhausted. Ids are never recycled: reusing one would make a caller's
    /// stale handle point at a different object.
    pub fn insert(&mut self, value: T) -> u32 {
        let Some(next) = self.next_id.checked_add(1) else {
            set_error(
                ERR_CAPACITY,
                "id registry exhausted: 2^32 - 1 ids already handed out",
            );
            return u32::MAX;
        };
        let id = self.next_id;
        self.next_id = next;
        self.map.insert(id, value);
        id
    }

    pub fn get(&self, id: u32) -> Option<&T> {
        self.map.get(&id)
    }

    pub fn get_mut(&mut self, id: u32) -> Option<&mut T> {
        self.map.get_mut(&id)
    }

    pub fn contains_key(&self, id: u32) -> bool {
        self.map.contains_key(&id)
    }

    /// Removes the entry, returning it. Cleanup of Rapier-side resources the
    /// entry owns is the caller's responsibility (same contract as the
    /// pre-consolidation `HashMap::remove` dance).
    pub fn remove(&mut self, id: u32) -> Option<T> {
        self.map.remove(&id)
    }
}

// ---------------------------------------------------------------------------
// Live builder-pointer registry
// ---------------------------------------------------------------------------
//
// `RigidBodyBuilderHandle`, `ColliderBuilderHandle`, `JointBuilderHandle` and
// `GenericJointBuilderHandle` are opaque `Box` allocations whose ownership is
// handed to the caller. Their `*_builder_build` / `*_builder_destroy` entry
// points used to call `Box::from_raw` on whatever pointer they were given, so
// destroying the same builder twice — or destroying it after `build` (or a
// `world_insert_*` call) had already consumed it — freed the same allocation
// twice. That is heap corruption rather than a panic, so `ffi_guard`'s
// `catch_unwind` cannot observe it.
//
// Every create entry point now registers the pointer it hands out, and every
// entry point that consumes a builder takes the registration back out. A
// pointer that is no longer registered has already been released and must
// never reach `Box::from_raw` again.

#[derive(Default)]
struct BuilderPointers {
    /// Addresses handed out by a registering create and not released since.
    live: HashSet<usize>,
}

fn builder_pointers() -> &'static Mutex<BuilderPointers> {
    static STATE: OnceLock<Mutex<BuilderPointers>> = OnceLock::new();
    STATE.get_or_init(|| Mutex::new(BuilderPointers::default()))
}

/// Run `f` with the registry locked, recovering from a poisoned mutex.
///
/// A panic cannot leave the registry half-updated (every mutation is a single
/// collection call), so the inner value is reusable; propagating the poison
/// instead would disable builder tracking for the rest of the process.
fn with_pointers<R>(f: impl FnOnce(&mut BuilderPointers) -> R) -> R {
    let mut guard = builder_pointers()
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    f(&mut guard)
}

/// Records that `ptr` is a live builder allocation owned by the caller.
///
/// Called by every `*_builder_create*` entry point right after the allocation
/// is boxed. Null is ignored, so a failed create needs no special case.
pub fn register_builder<T>(ptr: *mut T) {
    if ptr.is_null() {
        return;
    }
    let addr = ptr as usize;
    with_pointers(|state| state.live.insert(addr));
}

/// Takes `ptr` out of the live set, transferring it to the caller.
///
/// Returns `true` when `ptr` was a live builder; the caller now owns it and
/// must release it exactly once. Returns `false` when `ptr` was not registered:
/// it was already built, inserted or destroyed, so it must not be freed.
pub fn take_builder<T>(ptr: *mut T) -> bool {
    if ptr.is_null() {
        return false;
    }
    let addr = ptr as usize;
    with_pointers(|state| state.live.remove(&addr))
}

// ---------------------------------------------------------------------------
// Live built-object ("mem") pointer registry
// ---------------------------------------------------------------------------
//
// `RigidBodyMemHandle` and `ColliderMemHandle` are the second opaque `Box`
// family on the C surface: `rigid_body_builder_build` / `collider_builder_build`
// and `world_copy_rigid_body` / `world_copy_collider` hand them out, and
// `*_destroy_raw` / `world_insert_*` consume them. Those consumers used to call
// `Box::from_raw` on whatever pointer they were given, so destroying a built
// handle a second time — or destroying it after `world_insert_*` had already
// consumed it — freed the same allocation twice. As with the builders that is
// heap corruption, not a panic, so `ffi_guard` cannot observe it.
//
// The set is deliberately separate from the builder set: the two families are
// different types, and keeping them apart means a stray builder address can
// never validate as a built handle (or the reverse) even if the allocator
// recycles an address across the two families.

#[derive(Default)]
struct MemPointers {
    /// Addresses handed out by a build/copy entry point and not released since.
    live: HashSet<usize>,
}

fn mem_pointers() -> &'static Mutex<MemPointers> {
    static STATE: OnceLock<Mutex<MemPointers>> = OnceLock::new();
    STATE.get_or_init(|| Mutex::new(MemPointers::default()))
}

/// Run `f` with the mem registry locked, recovering from a poisoned mutex.
///
/// Same reasoning as [`with_pointers`]: every mutation is a single collection
/// call, so a panic cannot leave the set half-updated and poisoning must not
/// disable built-handle tracking for the rest of the process.
fn with_mem_pointers<R>(f: impl FnOnce(&mut MemPointers) -> R) -> R {
    let mut guard = mem_pointers()
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    f(&mut guard)
}

/// Records that `ptr` is a live built object owned by the caller.
///
/// Called by every entry point that returns a `RigidBodyMemHandle` /
/// `ColliderMemHandle` right after boxing it. Null is ignored, so a failed
/// create needs no special case.
pub fn register_mem<T>(ptr: *mut T) {
    if ptr.is_null() {
        return;
    }
    let addr = ptr as usize;
    with_mem_pointers(|state| state.live.insert(addr));
}

/// Takes `ptr` out of the live built-object set, transferring it to the caller.
///
/// Returns `true` when `ptr` was a live built handle; the caller now owns it and
/// must release it exactly once. Returns `false` when `ptr` was not registered:
/// it was already inserted or destroyed, so it must not be freed again.
pub fn take_mem<T>(ptr: *mut T) -> bool {
    if ptr.is_null() {
        return false;
    }
    let addr = ptr as usize;
    with_mem_pointers(|state| state.live.remove(&addr))
}

// ---------------------------------------------------------------------------
// Live standalone-handle pointer registry
// ---------------------------------------------------------------------------
//
// The third opaque `Box` family, after the builders and the built objects:
// `CharacterControllerHandle`, `AnvilKitAppHandle`, `RTreeHandle` and
// `CRbTreeHandle`. Each is handed out by a create entry point and released by a
// destroy entry point, and those destroys used to call `Box::from_raw` on
// whatever pointer they were given. Destroying the same handle twice therefore
// freed the same allocation twice — heap corruption, not a panic, so
// `ffi_guard`'s `catch_unwind` could not observe it. The anvilkit app in
// particular also *read* its liveness bit through the pointer before checking
// it, which is a use-after-free on its own.
//
// Every create entry point now registers the pointer it hands out, and every
// entry point that frees one takes the registration back out first. A pointer
// that is no longer registered has already been released and must never reach
// `Box::from_raw` again (or be read through).
//
// One set holds all four families, tagged by [`HandleFamily`]. The tag gives
// this set the property the builder and built-object sets get from being
// separate sets: an address the allocator recycles from one family can never
// validate as a different one.

/// Which standalone handle family a live pointer belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum HandleFamily {
    /// `AnvilKitAppHandle`: `anvilkit_app_create` / `anvilkit_app_destroy`.
    AnvilKitApp,
    /// `CharacterControllerHandle`: `character_controller_create` /
    /// `character_controller_destroy`.
    CharacterController,
    /// `RTreeHandle`: `rtree_create` / `rtree_destroy`.
    RTree,
    /// `CRbTreeHandle`: `crb_tree_create` / `crb_tree_destroy`.
    CRbTree,
}

#[derive(Default)]
struct HandlePointers {
    /// `(family, address)` pairs handed out by a registering create and not
    /// released since.
    live: HashSet<(HandleFamily, usize)>,
}

fn handle_pointers() -> &'static Mutex<HandlePointers> {
    static STATE: OnceLock<Mutex<HandlePointers>> = OnceLock::new();
    STATE.get_or_init(|| Mutex::new(HandlePointers::default()))
}

/// Run `f` with the standalone-handle registry locked, recovering from a
/// poisoned mutex.
///
/// Same reasoning as [`with_pointers`]: every mutation is a single collection
/// call, so a panic cannot leave the set half-updated and poisoning must not
/// disable handle tracking for the rest of the process.
fn with_handle_pointers<R>(f: impl FnOnce(&mut HandlePointers) -> R) -> R {
    let mut guard = handle_pointers()
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    f(&mut guard)
}

/// Records that `ptr` is a live standalone handle owned by the caller.
///
/// Called by every create entry point of the family right after the allocation
/// is boxed. Null is ignored, so a failed create needs no special case.
pub fn register_handle<T>(family: HandleFamily, ptr: *mut T) {
    if ptr.is_null() {
        return;
    }
    let addr = ptr as usize;
    with_handle_pointers(|state| state.live.insert((family, addr)));
}

/// Takes `ptr` out of the live set, transferring it to the caller.
///
/// Returns `true` when `ptr` was a live handle of `family`; the caller now owns
/// it and must release it exactly once. Returns `false` when `ptr` was not
/// registered — it was already destroyed, or it never came from this family's
/// create entry point — so it must not be freed or read through again.
pub fn take_handle<T>(family: HandleFamily, ptr: *mut T) -> bool {
    if ptr.is_null() {
        return false;
    }
    let addr = ptr as usize;
    with_handle_pointers(|state| state.live.remove(&(family, addr)))
}
