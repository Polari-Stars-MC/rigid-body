//! The C ABI exit of mps-cosmos (the FFI layer).
//!
//! Consumed jointly by `mps-jni` (the JNI path) and `mps-ffm` (the FFM path),
//! it is the single source of mps-cosmos's C ABI. cbindgen generates
//! `crates/mps-cosmos/include/cosmos.h` from this module's symbols - parallel to, and not coupled with,
//! `mps-core`'s `rigid_body.h` ([CLAUDE.md]: mps-cosmos does not touch mps-core's C ABI).
//!
//! Every entry point goes through `ffi_guard` (`catch_unwind`): a panic -> `set_error(ERR_INTERNAL,
//! ...)` plus the entry point's own failure sentinel (the same pattern as mps-core's `src/rapier/error.rs`).
//! The workspace profile keeps `panic = "unwind"` (spelled out in a comment under
//! `[profile.release]` in the root `Cargo.toml`: a cdylib runs inside the JVM, and `"abort"` would
//! make `catch_unwind` useless and let a panic kill the host process), so unwind is absorbed by `ffi_guard` and
//! panics cannot cross into the JVM.
//!
//! ### Handle concurrency
//!
//! `CosmosWorld` and builder handles are raw owning pointers to small handle
//! shells, not to the real objects. Each shell stores the real owning pointer
//! and is registered in a live-handle set; the shell allocation is deliberately
//! never freed, while the real object is released normally. The live-handle
//! registries reject null, misaligned, foreign and consumed shell addresses,
//! but their mutexes protect only registry membership; they do not pin the real
//! allocation while an entry point uses it. The host must externally serialize
//! every operation on a given world, including destruction, and every
//! operation/consumption of a given builder. Concurrent access to one handle,
//! especially access racing with destroy or insert, is unsupported and can
//! cause undefined behavior. Different handles may be used independently.
//!
//! ### Independent versions
//!
//! [`COSMOS_ABI_VERSION`] versions the C symbol/constants/struct surface;
//! [`crate::arena::ARENA_VERSION`] versions the shared-memory arena wire layout;
//! and [`crate::world_store::WORLD_ARCHIVE_VERSION`] / [`crate::domain_store::DOMAIN_ARCHIVE_VERSION`]
//! version their respective archive schemas. They advance independently and do
//! not imply compatibility in the other surface.
//!
//! ### Handle encoding
//!
//! `cosmos_world_*` returns a `*mut CosmosWorld` handle-shell address (owned by
//! the host, and it must be paired with `cosmos_world_destroy`). A builder
//! likewise returns a `*mut CosmosRigidBodyBuilder` handle-shell address. The
//! shell is only a registry key plus the real object pointer; it is never
//! dereferenced as the real object. The packed `u64` body handle returned after insertion
//! is exactly `((idx << 32) | generation) + 1`, in the same order as
//! `RigidBodyHandle::into_raw_parts()`. The `+1` reserves zero as the failure
//! sentinel, so cosmos uses the same nonzero packed-handle convention as mps-core.

use std::collections::HashSet;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{LazyLock, Mutex};

use mps_formula::celestial_data::{MOONS, celestial_body_id_from_u32, get_celestial_body};
use mps_formula::error::set_error;
use mps_formula::ffi::{RocheLimitReport, Vec3};
use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};

// ERR_* come from the crate-local literal declarations (see `crate::error`)
// so cbindgen can emit them as `#define`s into `cosmos.h`.
use crate::error::{
    ERR_CAPACITY, ERR_INTERNAL, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK,
    ERR_UNSUPPORTED, clear_error,
};

use crate::bodies::{CosmosRigidBodyBuilder, fixed_body_builder, satellite_builder};
use crate::frames::{Anchored, FrameError, FrameId};
use crate::gravity::CelestialSource;
use crate::offset::{Offset, Position};
use crate::orbit::hohmann_departure_velocity;
use crate::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult, StepSkipReason};

/// Get the `&'static CelestialBody` for a `CelestialBodyId` (integer 0..=9); an invalid one gives `N.
fn celestial_by_id(id: i32) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
    let id = u32::try_from(id).ok()?;
    celestial_body_id_from_u32(id).map(get_celestial_body)
}

/// Maximum body capacity a single `*_snapshot` call allows (aligned with mps-core's
/// `ffi::convert::MAX_OUTPUT_CAPACITY` - cosmos does not depend on mps-core, so
/// this constant is defined independently in this crate; keep the two sides in sync when changing it).
const MAX_OUTPUT_CAPACITY: u32 = 1_000_000;

#[inline]
fn finite(values: &[f64]) -> bool {
    values.iter().all(|value| value.is_finite())
}

// Checks metadata only. Allocation validity and aliasing remain caller obligations.
fn buffer_len<T>(ptr: *const T, count: usize, stride: usize) -> Option<usize> {
    if ptr.is_null() {
        set_error(ERR_NULL_POINTER, "buffer is null");
        return None;
    }
    if !ptr.is_aligned() {
        set_error(ERR_INVALID_ARGUMENT, "buffer is misaligned");
        return None;
    }
    let len = count.checked_mul(stride);
    let bytes = len.and_then(|len| len.checked_mul(std::mem::size_of::<T>()));
    match bytes {
        Some(bytes)
            if bytes <= isize::MAX as usize && (ptr as usize).checked_add(bytes).is_some() =>
        {
            len
        }
        _ => {
            set_error(ERR_CAPACITY, "buffer length overflow");
            None
        }
    }
}

/// Pack a `RigidBodyHandle` into a `u64`: `((idx << 32) | generation) + 1`.
///
/// **The +1 is mandatory**: the first inserted rigid-body handle is `(idx = 0, generation = 0)`, and without the offset the packed value is 0,
/// while the whole C ABI / JNI uses 0 as the "failure" sentinel - a valid handle would be discarded as a failure by the layer above
/// (symptom: the insertion plainly succeeded, yet Java reads back null). Same treatment as `mps-core`'s `pack_handle_parts`.
fn pack_handle(h: RigidBodyHandle) -> u64 {
    let (idx, generation) = h.into_raw_parts();
    (((idx as u64) << 32) | (generation as u64)).wrapping_add(1)
}

/// Invert the product of `pack_handle`. 0 (the failure sentinel) unpacks to `u64::MAX` and finds no rigid body.
fn unpack_handle(packed: u64) -> RigidBodyHandle {
    let raw = packed.checked_sub(1).unwrap_or(u64::MAX);
    let idx = ((raw >> 32) & 0xFFFF_FFFF) as u32;
    let generation = (raw & 0xFFFF_FFFF) as u32;
    RigidBodyHandle::from_raw_parts(idx, generation)
}

/// Decode a 1-based C ABI frame handle into a [`FrameId`].
///
/// The ABI encodes "no frame" as `0` and real frames as `index + 1`. A `0` used
/// to decode to frame 0 — i.e. the root frame — so a host that passed it by
/// accident silently operated on the root instead of getting an error.
///
/// `0` now decodes to the never-allocated index `u32::MAX`, which every consumer
/// already treats as "unknown frame" (`FrameGraph::frames` is a `Vec`, so
/// `get(u32::MAX)` is `None`). That is deliberate: it routes the bad handle into
/// each entry point's *own* documented failure value — `COSMOS_FRAME_UNKNOWN_FRAME`,
/// `-1`, `0`, or `false` — instead of a sentinel invented here that could collide
/// with a real result. The thread-local error slot additionally explains why.
fn frame_arg(frame: u32) -> FrameId {
    match frame.checked_sub(1) {
        Some(index) => FrameId::from_index(index),
        None => {
            set_error(
                ERR_INVALID_ARGUMENT,
                "frame handle is 1-based; 0 means \"no frame\" and is not a valid frame",
            );
            FrameId::from_index(u32::MAX)
        }
    }
}

/// Version of the `cosmos.h` symbol surface.
///
/// Consumers should compare this against the value they compiled against before
/// using any frame-level constant. History:
///
/// - `1` / `2`: initial surface and the additive-only revision.
/// - `3`: **breaking** — a `CosmosLevel::Domain` level was inserted between the
///   universe and the galaxy, so every `COSMOS_LEVEL_*` value shifted by one and
///   `MPS_COSMOS_BODY_SLOT_STRIDE` in the shared arena changed from 160 to 256. A host that
///   hard-codes level numbers or slot strides from the older headers must rebuild.
/// - `4`: additive only — `cosmos_body_set_angvel`,
///   `cosmos_body_add_torque_impulse`, `cosmos_body_angvel_out`,
///   `cosmos_abi_version` itself, plus a `caught_up` flag on the domain
///   catch-up report. No existing symbol changed.
/// - `5`: additive symbols of the flight layer and body removal, and **one
///   appended struct field**: `CosmosFlightConfig::tail_boom` (the anti-torque
///   force's lever arm) landed at the end of the struct, so every earlier field
///   offset is unchanged but a host compiled against a 4 header must rebuild
///   before it passes a `CosmosFlightConfig`. `cosmos_world_set_atmosphere_model`
///   / `cosmos_world_atmosphere_model` joined the same revision.
/// - `6`: additive only — the orbit-diagnostics exits (`cosmos_mean_motion`,
///   `cosmos_mean_motion_ratio`, `cosmos_eccentricity_vector`,
///   `cosmos_kozai_period`, the FFI exits of the pure functions in
///   `orbit_diagnostics`) plus the `cosmos_roche_limit_for` wrapper of
///   `CosmosWorld::roche_limit_for`. No existing symbol changed.
/// - `7`: additive only — the principal-inertia overrides
///   (`cosmos_flight_set_principal_inertia`,
///   `cosmos_flight_clear_principal_inertia`,
///   `cosmos_flight_principal_inertia_out`), so a trim answer can be judged
///   against the host's own inertia tensor instead of the thin-disc estimate.
///   No existing symbol changed.
/// - `8`: additive only — the satellite constructor
///   `cosmos_frame_add_satellite`, the C shape of `FrameGraph::add_satellite`.
///   Two parameters are new to this ABI: the satellite's **name** as a UTF-8
///   `name` / `name_len` byte pair (the same shape `cosmos_frame_set_name`
///   already publishes) and the `uint64_t *out` that receives the new frame id,
///   plus a 64-bit `parent` handle. The entry is a new symbol; every existing
///   symbol, struct field and constant is unchanged, so a host compiled against
///   a `7` header keeps loading without a rebuild.
pub const COSMOS_ABI_VERSION: u32 = 8;

/// Return the `cosmos.h` ABI version (see [`COSMOS_ABI_VERSION`] for history).
///
/// This is the only way a host that links just this library can tell which
/// constant semantics it is talking to; the `mps-ffm` probe's `ABI_VERSION`
/// belongs to a different crate and cannot be observed from here.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_abi_version() -> u32 {
    ffi_guard(COSMOS_ABI_VERSION, || COSMOS_ABI_VERSION)
}

/// A panic -> `ERR_INTERNAL`, returning `default` (the uniform FFI-boundary fallback).
fn ffi_guard<R>(default: R, f: impl FnOnce() -> R) -> R {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(value) => value,
        Err(_) => {
            set_error(ERR_INTERNAL, "internal panic");
            default
        }
    }
}

// ---------------------------------------------------------------------------
// Live-handle registry
//
// `cosmos_world_create`, the builder constructors and `cosmos_register_*` do not
// hand the host the real `Box<CosmosWorld>` / `Box<CosmosRigidBodyBuilder>`
// allocation. They allocate a separate, tiny handle shell that stores the real
// pointer and use the shell address as the handle. The shell is aligned for the
// real object type (the zero-length `_align` field) so existing alignment
// checks keep working, but it is never dereferenced as the real object.
//
// The live sets hold shell addresses only. Destroy and builder consumption
// remove the shell from the live set before releasing or moving the real
// object. Shell allocations are deliberately never freed, so a shell address
// can never be reused by a newer handle; an old handle stays rejected while a
// replacement world's real allocation may freely reuse the freed address. The
// tradeoff is one small leaked shell allocation plus one `usize` registry entry
// per handle ever created; the real world/builder allocations and their nested
// resources are released normally.
//
// A lock poison means another thread panicked while holding the registry. The
// set itself is still consistent (insert/remove of a `usize` cannot leave it
// half-updated), so the guard is recovered with `into_inner` — the same recovery
// `mps-gpu`'s loader uses for a poisoned `Mutex`. Panicking here would turn a
// stale-pointer call into `ERR_INTERNAL` and hide the real rejection.
//
// A handle's shell field is read only after its address is found in the owning
// live set. Null, misaligned, never-registered and already-destroyed handles
// are refused without treating the handle as a real object when calls are
// externally serialized. The registry mutex is released before the real object
// is dereferenced or dropped: it prevents sequential double-destroy, but does
// not protect against concurrent use/destroy. Hosts must externally serialize
// access and destruction. Only an owning live registration can be destroyed or
// consumed. `CosmosWorldGuard` gives Rust callers the same owning lifecycle
// without a borrowed registration that could be destroyed through the C ABI.
// ---------------------------------------------------------------------------

/// Handle shell for a world. The shell address is the pointer exposed to C/JNI;
/// it is never freed and never dereferenced as a `CosmosWorld`.
#[repr(C)]
struct WorldShell {
    world: *mut CosmosWorld,
    _align: [CosmosWorld; 0],
}

/// Handle shell for a builder. The shell address is the pointer exposed to
/// C/JNI; it is never freed and never dereferenced as a
/// `CosmosRigidBodyBuilder`.
#[repr(C)]
struct BuilderShell {
    builder: *mut CosmosRigidBodyBuilder,
    _align: [CosmosRigidBodyBuilder; 0],
}

/// Byte sizes of the world and builder handle shells.
///
/// This is a Rust-only inspection helper; it is not an `extern "C"` symbol and
/// therefore does not appear in `cosmos.h`.
pub fn cosmos_handle_shell_bytes() -> (usize, usize) {
    (
        std::mem::size_of::<WorldShell>(),
        std::mem::size_of::<BuilderShell>(),
    )
}

/// Alignments of the world and builder handle shells.
///
/// This is a Rust-only inspection helper; it is not an `extern "C"` symbol and
/// therefore does not appear in `cosmos.h`.
pub fn cosmos_handle_shell_alignment() -> (usize, usize) {
    (
        std::mem::align_of::<WorldShell>(),
        std::mem::align_of::<BuilderShell>(),
    )
}

fn registry_lock<T>(registry: &LazyLock<Mutex<T>>) -> std::sync::MutexGuard<'_, T> {
    registry
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[derive(Default)]
struct HandleRegistry {
    live: HashSet<usize>,
}

static WORLD_HANDLES: LazyLock<Mutex<HandleRegistry>> =
    LazyLock::new(|| Mutex::new(HandleRegistry::default()));
static BUILDER_HANDLES: LazyLock<Mutex<HandleRegistry>> =
    LazyLock::new(|| Mutex::new(HandleRegistry::default()));

/// Wrap a real world allocation in a fresh shell and register the shell address.
///
/// On `Some`, ownership of `real` has transferred to the handle and the caller
/// must release it through destroy/guard drop. On `None`, no shell became live
/// and ownership of `real` remains with the caller. The shell itself is leaked
/// on every successful registration (and on the practically unreachable
/// insert-collision failure) by design.
fn register_world_shell(real: *mut CosmosWorld) -> Option<*mut CosmosWorld> {
    if real.is_null() {
        return None;
    }
    let shell = Box::into_raw(Box::new(WorldShell {
        world: real,
        _align: [],
    }));
    let handle = shell as *mut CosmosWorld;
    let inserted = registry_lock(&WORLD_HANDLES).live.insert(handle as usize);
    inserted.then_some(handle)
}

/// Wrap a real builder allocation in a fresh shell and register the shell
/// address. Ownership semantics match [`register_world_shell`].
fn register_builder_shell(
    real: *mut CosmosRigidBodyBuilder,
) -> Option<*mut CosmosRigidBodyBuilder> {
    if real.is_null() {
        return None;
    }
    let shell = Box::into_raw(Box::new(BuilderShell {
        builder: real,
        _align: [],
    }));
    let handle = shell as *mut CosmosRigidBodyBuilder;
    let inserted = registry_lock(&BUILDER_HANDLES).live.insert(handle as usize);
    inserted.then_some(handle)
}

fn world_registered(addr: usize) -> bool {
    registry_lock(&WORLD_HANDLES).live.contains(&addr)
}

fn builder_registered(addr: usize) -> bool {
    registry_lock(&BUILDER_HANDLES).live.contains(&addr)
}

/// Address-only registration check for JNI preflight validation.
pub fn cosmos_world_is_registered(ptr: *const CosmosWorld) -> bool {
    !ptr.is_null() && ptr.is_aligned() && world_registered(ptr as usize)
}

/// Address-only registration check for JNI preflight validation.
pub fn cosmos_builder_is_registered(ptr: *const CosmosRigidBodyBuilder) -> bool {
    !ptr.is_null() && ptr.is_aligned() && builder_registered(ptr as usize)
}

/// Why a raw world/builder pointer was not treated as a live allocation.
enum HandleFault {
    /// The pointer is null. Callers that used to report `ERR_NULL_POINTER` keep
    /// that code; callers that used to return a sentinel without touching the
    /// error slot do the same.
    Null,
    /// The address is not aligned for `T`, or it was registered and then
    /// destroyed (or never created by this crate's `*_create`).
    Stale,
}

/// Resolve a world handle shell to its real world allocation.
///
/// The shell is read only after the handle address is found in the live set;
/// the registry lock is released before this function returns the real pointer.
/// The shell allocation itself is never freed, so reading its `world` field is
/// valid even if another serialized call later destroys the real object.
fn resolve_world(handle: *const CosmosWorld) -> Result<*mut CosmosWorld, HandleFault> {
    if handle.is_null() {
        return Err(HandleFault::Null);
    }
    if !handle.is_aligned() {
        return Err(HandleFault::Stale);
    }
    let live = {
        let registry = registry_lock(&WORLD_HANDLES);
        registry.live.contains(&(handle as usize))
    };
    if !live {
        return Err(HandleFault::Stale);
    }
    // SAFETY: the registered address is a live `WorldShell` allocation that is
    // deliberately never freed. It is read through the shell type, never as a
    // `CosmosWorld`.
    let real = unsafe { (*(handle as *const WorldShell)).world };
    if real.is_null() {
        Err(HandleFault::Stale)
    } else {
        Ok(real)
    }
}

/// Resolve a builder handle shell to its real builder allocation. The same
/// locking and shell-only-read rules as [`resolve_world`] apply.
fn resolve_builder(
    handle: *const CosmosRigidBodyBuilder,
) -> Result<*mut CosmosRigidBodyBuilder, HandleFault> {
    if handle.is_null() {
        return Err(HandleFault::Null);
    }
    if !handle.is_aligned() {
        return Err(HandleFault::Stale);
    }
    let live = {
        let registry = registry_lock(&BUILDER_HANDLES);
        registry.live.contains(&(handle as usize))
    };
    if !live {
        return Err(HandleFault::Stale);
    }
    // SAFETY: the registered address is a live `BuilderShell` allocation that
    // is deliberately never freed. It is read through the shell type, never as
    // a `CosmosRigidBodyBuilder`.
    let real = unsafe { (*(handle as *const BuilderShell)).builder };
    if real.is_null() {
        Err(HandleFault::Stale)
    } else {
        Ok(real)
    }
}

/// Record `ERR_NULL_POINTER` or `ERR_INVALID_ARGUMENT` for a rejected handle.
///
/// An empty `null_message` means the entry point used to return its sentinel on
/// a null pointer without touching the error slot. That silence is preserved.
/// A stale or misaligned pointer always reports `ERR_INVALID_ARGUMENT`.
fn report_handle(fault: HandleFault, null_message: &str, stale_message: &str) {
    match fault {
        HandleFault::Null if null_message.is_empty() => {}
        HandleFault::Null => set_error(ERR_NULL_POINTER, null_message),
        HandleFault::Stale => set_error(ERR_INVALID_ARGUMENT, stale_message),
    }
}

/// Borrow the real `CosmosWorld` behind a handle after the null / alignment /
/// registry checks.
///
/// A null handle reports `ERR_NULL_POINTER` with `null_message`. A misaligned
/// handle, or one whose shell is not currently in the live set (destroyed, or
/// never created here), reports `ERR_INVALID_ARGUMENT` and neither the shell
/// nor the real world is dereferenced.
///
/// # Safety
/// On `Some`, `ptr` was a registered world handle when checked. The caller must
/// externally serialize this borrow against every other access and destruction
/// of that handle. The registry check does not pin the real allocation.
unsafe fn cosmos_world_mut<'a>(
    ptr: *mut CosmosWorld,
    null_message: &str,
) -> Option<&'a mut CosmosWorld> {
    match resolve_world(ptr) {
        Ok(real) => Some(unsafe { &mut *real }),
        Err(fault) => {
            report_handle(
                fault,
                null_message,
                "world handle is stale or is not registered",
            );
            None
        }
    }
}

/// Shared borrow of a `CosmosWorld`. Same contract as [`cosmos_world_mut`].
///
/// # Safety
/// Same as [`cosmos_world_mut`], for a shared borrow, including the external
/// synchronization requirement.
unsafe fn cosmos_world_ref<'a>(
    ptr: *const CosmosWorld,
    null_message: &str,
) -> Option<&'a CosmosWorld> {
    match resolve_world(ptr) {
        Ok(real) => Some(unsafe { &*real }),
        Err(fault) => {
            report_handle(
                fault,
                null_message,
                "world handle is stale or is not registered",
            );
            None
        }
    }
}

/// Borrow the real builder behind a handle after the null / alignment /
/// registry checks.
///
/// # Safety
/// On `Some`, `ptr` was a live builder handle for the borrow. The caller must
/// externally serialize this borrow against every other access, insertion and
/// destruction of that handle.
unsafe fn cosmos_builder_mut<'a>(
    ptr: *mut CosmosRigidBodyBuilder,
    null_message: &str,
) -> Option<&'a mut CosmosRigidBodyBuilder> {
    match resolve_builder(ptr) {
        Ok(real) => Some(unsafe { &mut *real }),
        Err(fault) => {
            report_handle(
                fault,
                null_message,
                "builder handle is stale or was not created here",
            );
            None
        }
    }
}

/// JNI-facing check: `Some` only for a world this crate currently has registered.
///
/// Unlike [`cosmos_world_mut`] this refuses an address that was never registered,
/// because the JNI entries that call it received the pointer from Java and have
/// no stack-world path. A null pointer reports `ERR_NULL_POINTER`; anything else
/// that is not a live registration reports `ERR_INVALID_ARGUMENT`.
///
/// # Safety
/// On `Some`, `ptr` was registered at check time. The caller must externally
/// serialize the borrow against all other access and destruction; the registry
/// check does not pin the allocation.
pub unsafe fn cosmos_world_mut_registered<'a>(
    ptr: *mut CosmosWorld,
) -> Option<&'a mut CosmosWorld> {
    match resolve_world(ptr) {
        Ok(real) => Some(unsafe { &mut *real }),
        Err(fault) => {
            report_handle(
                fault,
                "cosmos world is null",
                "world handle is stale or was not created by cosmos_world_create",
            );
            None
        }
    }
}

/// Shared form of [`cosmos_world_mut_registered`].
///
/// # Safety
/// Same as [`cosmos_world_mut_registered`], for a shared borrow, including the
/// external synchronization requirement.
pub unsafe fn cosmos_world_ref_registered<'a>(ptr: *const CosmosWorld) -> Option<&'a CosmosWorld> {
    match resolve_world(ptr) {
        Ok(real) => Some(unsafe { &*real }),
        Err(fault) => {
            report_handle(
                fault,
                "cosmos world is null",
                "world handle is stale or was not created by cosmos_world_create",
            );
            None
        }
    }
}

/// JNI-facing check for a builder this crate currently has registered.
///
/// # Safety
/// On `Some`, `ptr` was registered at check time. The caller must externally
/// serialize the borrow against all other access, insertion and destruction of
/// that builder; the registry check does not pin the allocation.
pub unsafe fn cosmos_builder_mut_registered<'a>(
    ptr: *mut CosmosRigidBodyBuilder,
) -> Option<&'a mut CosmosRigidBodyBuilder> {
    match resolve_builder(ptr) {
        Ok(real) => Some(unsafe { &mut *real }),
        Err(fault) => {
            report_handle(
                fault,
                "builder is null",
                "builder handle is stale or was not created here",
            );
            None
        }
    }
}

/// Register a world whose unique ownership is transferred to the FFI registry.
///
/// Returns the new handle-shell pointer, or null on failure. Null input
/// returns null without touching the error slot; a misaligned input records
/// `ERR_INVALID_ARGUMENT`; an internal shell-registration failure records
/// `ERR_INTERNAL`. On every failure path ownership of `ptr` remains with the
/// caller, who must release it.
///
/// # Safety
/// Every non-null `ptr` must come from `Box::into_raw(Box<CosmosWorld>)`, be
/// aligned, and have no other owner or outstanding access. On success this
/// call transfers the value and its allocation to the FFI registry. The caller
/// must keep that allocation alive and must not read, write, move, drop or
/// deallocate it; [`cosmos_world_destroy`] is the sole owner-consuming exit.
/// Destruction releases the real allocation normally; only the small handle
/// shell remains allocated forever.
pub unsafe fn cosmos_register_world(ptr: *mut CosmosWorld) -> *mut CosmosWorld {
    if ptr.is_null() {
        return std::ptr::null_mut();
    }
    if !ptr.is_aligned() {
        set_error(ERR_INVALID_ARGUMENT, "world allocation is misaligned");
        return std::ptr::null_mut();
    }
    match register_world_shell(ptr) {
        Some(handle) => handle,
        None => {
            set_error(ERR_INTERNAL, "world handle shell registration failed");
            std::ptr::null_mut()
        }
    }
}

/// Register a builder whose unique ownership is transferred to the FFI
/// registry. Returns the new handle-shell pointer, or null on failure.
/// Ownership remains with the caller on every failure path; see
/// [`cosmos_register_world`] for the detailed error-slot contract.
///
/// # Safety
/// Every non-null `ptr` must come from
/// `Box::into_raw(Box<CosmosRigidBodyBuilder>)`, be aligned, and have no other
/// owner or outstanding access. On success this call transfers the value and
/// allocation to the FFI registry. The caller must keep that allocation alive
/// and must not access, move, drop or deallocate it. [`cosmos_builder_destroy`]
/// and the two world-insert entries are the sole owner-consuming exits; they
/// release or move the real builder and leave only its small shell allocated
/// forever.
pub unsafe fn cosmos_register_builder(
    ptr: *mut CosmosRigidBodyBuilder,
) -> *mut CosmosRigidBodyBuilder {
    if ptr.is_null() {
        return std::ptr::null_mut();
    }
    if !ptr.is_aligned() {
        set_error(ERR_INVALID_ARGUMENT, "builder allocation is misaligned");
        return std::ptr::null_mut();
    }
    match register_builder_shell(ptr) {
        Some(handle) => handle,
        None => {
            set_error(ERR_INTERNAL, "builder handle shell registration failed");
            std::ptr::null_mut()
        }
    }
}

/// A uniquely owned world registered for FFI calls.
///
/// The guard stores only the handle-shell pointer; the real world allocation
/// stays behind that shell. `Deref` and `DerefMut` resolve the shell through
/// the live registry and panic if the world was explicitly destroyed. Raw FFI
/// handles are obtained with [`CosmosWorldGuard::as_ptr`] and
/// [`CosmosWorldGuard::as_mut_ptr`]. Dropping the guard takes the same path as
/// [`cosmos_world_destroy`] and releases the real world only if its shell was
/// still live, so an explicit destroy followed by guard drop does nothing.
pub struct CosmosWorldGuard {
    ptr: *mut CosmosWorld,
}

impl CosmosWorldGuard {
    /// Move a world into a fresh box, wrap it in a handle shell, and register
    /// that shell.
    pub fn new(world: CosmosWorld) -> Self {
        let real = Box::into_raw(Box::new(world));
        match register_world_shell(real) {
            Some(handle) => Self { ptr: handle },
            None => {
                // SAFETY: registration failed and left ownership of the fresh
                // real allocation with this call.
                unsafe { drop(Box::from_raw(real)) };
                panic!("world handle shell registration failed");
            }
        }
    }

    pub fn as_ptr(&self) -> *const CosmosWorld {
        self.ptr
    }

    pub fn as_mut_ptr(&mut self) -> *mut CosmosWorld {
        self.ptr
    }
}

impl std::ops::Deref for CosmosWorldGuard {
    type Target = CosmosWorld;

    fn deref(&self) -> &Self::Target {
        match resolve_world(self.ptr) {
            // SAFETY: the live shell maps to a real world owned by this guard,
            // and this borrow cannot outlive the guard.
            Ok(real) => unsafe { &*real },
            Err(_) => panic!("world guard used after destroy"),
        }
    }
}

impl std::ops::DerefMut for CosmosWorldGuard {
    fn deref_mut(&mut self) -> &mut Self::Target {
        match resolve_world(self.ptr) {
            // SAFETY: the live shell maps to a real world owned by this guard,
            // and `&mut self` gives this borrow exclusive access.
            Ok(real) => unsafe { &mut *real },
            Err(_) => panic!("world guard used after destroy"),
        }
    }
}

impl Drop for CosmosWorldGuard {
    fn drop(&mut self) {
        // If the host explicitly destroyed the handle, that call already
        // removed the shell from the live set and released the real world.
        // Otherwise this guard is the owner-consuming exit. Only the real
        // allocation is freed; the shell is never freed.
        if let Some(real) = take_world(self.ptr) {
            // SAFETY: `take_world` removed the live shell, so this guard is the
            // sole owner of the real allocation created in `new`.
            unsafe { drop(Box::from_raw(real)) };
        }
    }
}

/// Remove a live world shell and return its real allocation. `None` for null,
/// misaligned, foreign or already-consumed handles.
fn take_world(handle: *mut CosmosWorld) -> Option<*mut CosmosWorld> {
    if handle.is_null() || !handle.is_aligned() {
        return None;
    }
    let removed = {
        let mut registry = registry_lock(&WORLD_HANDLES);
        registry.live.remove(&(handle as usize))
    };
    if !removed {
        return None;
    }
    // SAFETY: the shell was live and is deliberately never freed. Removing it
    // makes this the single owner-consuming exit for the real allocation.
    let real = unsafe { (*(handle as *const WorldShell)).world };
    if real.is_null() { None } else { Some(real) }
}

/// Remove a live builder shell and return its real allocation. `None` for
/// null, misaligned, foreign or already-consumed handles.
fn take_builder_handle(handle: *mut CosmosRigidBodyBuilder) -> Option<*mut CosmosRigidBodyBuilder> {
    if handle.is_null() || !handle.is_aligned() {
        return None;
    }
    let removed = {
        let mut registry = registry_lock(&BUILDER_HANDLES);
        registry.live.remove(&(handle as usize))
    };
    if !removed {
        return None;
    }
    // SAFETY: the shell was live and is deliberately never freed. Removing it
    // makes this the single owner-consuming exit for the real allocation.
    let real = unsafe { (*(handle as *const BuilderShell)).builder };
    if real.is_null() { None } else { Some(real) }
}

/// Take ownership of a builder this crate registered and return its wrapper by
/// value. Null, misaligned, consumed and foreign handle shells yield `None`.
/// The shell is removed from the live set before the real builder is moved, so
/// a second insert or destroy cannot affect the moved value.
fn take_builder(builder: *mut CosmosRigidBodyBuilder) -> Option<CosmosRigidBodyBuilder> {
    let real = take_builder_handle(builder)?;
    // SAFETY: the live shell uniquely owned the real allocation from
    // `Box::into_raw`. Moving the wrapper out of its box releases that box's
    // storage without dropping the moved value.
    Some(unsafe { *Box::from_raw(real) })
}

// ---------------------------------------------------------------------------
// Builder
// ---------------------------------------------------------------------------

/// Build a dynamic rigid-body builder (mass in kg, initial position / velocity).
/// The returned `*mut` is a handle-shell pointer; the caller later passes it to
/// `cosmos_world_insert_body`. A failure (panic or failed shell registration)
/// returns null; on shell-registration failure the freshly created real builder
/// is released before returning.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_satellite_builder(
    mass: f64,
    px: f64,
    py: f64,
    pz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    radius: f64,
) -> *mut CosmosRigidBodyBuilder {
    ffi_guard(std::ptr::null_mut(), || {
        if !finite(&[mass, px, py, pz, vx, vy, vz, radius]) || mass <= 0.0 || radius <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "satellite parameters must be finite and positive where required",
            );
            return std::ptr::null_mut();
        }
        let real = Box::into_raw(Box::new(CosmosRigidBodyBuilder::new(satellite_builder(
            mass,
            Vector::new(px, py, pz),
            Vector::new(vx, vy, vz),
            radius,
        ))));
        match register_builder_shell(real) {
            Some(handle) => handle,
            None => {
                // Registration failed and left ownership of the real builder
                // with this call; release it before reporting failure.
                // SAFETY: `real` came from `Box::into_raw` above and no handle
                // became live.
                unsafe { drop(Box::from_raw(real)) };
                set_error(ERR_INTERNAL, "builder handle shell registration failed");
                std::ptr::null_mut()
            }
        }
    })
}

/// Build a fixed (static) rigid-body builder - suitable as the central body of an n-body gravity source.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_fixed_body_builder(
    px: f64,
    py: f64,
    pz: f64,
) -> *mut CosmosRigidBodyBuilder {
    ffi_guard(std::ptr::null_mut(), || {
        if !finite(&[px, py, pz]) {
            set_error(ERR_INVALID_ARGUMENT, "position must be finite");
            return std::ptr::null_mut();
        }
        let real = Box::into_raw(Box::new(CosmosRigidBodyBuilder::new(fixed_body_builder(
            Vector::new(px, py, pz),
        ))));
        match register_builder_shell(real) {
            Some(handle) => handle,
            None => {
                // SAFETY: `real` came from `Box::into_raw` above and no handle
                // became live.
                unsafe { drop(Box::from_raw(real)) };
                set_error(ERR_INTERNAL, "builder handle shell registration failed");
                std::ptr::null_mut()
            }
        }
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_set_linear_damping(
    builder: *mut CosmosRigidBodyBuilder,
    value: f64,
) {
    ffi_guard((), || {
        if let Some(b) = unsafe { cosmos_builder_mut(builder, "") } {
            b.as_inner_mut().linear_damping = value;
        }
    });
}

#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_set_angular_damping(
    builder: *mut CosmosRigidBodyBuilder,
    value: f64,
) {
    ffi_guard((), || {
        if let Some(b) = unsafe { cosmos_builder_mut(builder, "") } {
            b.as_inner_mut().angular_damping = value;
        }
    });
}

#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_set_gravity_scale(
    builder: *mut CosmosRigidBodyBuilder,
    value: f64,
) {
    ffi_guard((), || {
        if let Some(b) = unsafe { cosmos_builder_mut(builder, "") } {
            b.as_inner_mut().gravity_scale = value;
        }
    });
}

/// **Enable** the translation lock (the dynamic body stops translating and can only rotate). `RigidBodyBuilder::lock_translations`
/// is a self-consuming chain API, so it is rewritten **in place** here: `ptr::read` takes the value out, consumes it,
/// and `ptr::write` puts it back into the same memory.
///
/// It used to be `Box::from_raw` -> transform -> `Box::into_raw(Box::new(..))` with the new address thrown away:
/// the old memory was freed and the `builder` handle became a dangling pointer, so the caller's next set/insert was a
/// use-after-free (which even "looks fine" when the allocator happens to reuse the same address).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_lock_translations(builder: *mut CosmosRigidBodyBuilder) {
    ffi_guard((), || {
        let Some(b) = (unsafe { cosmos_builder_mut(builder, "builder is null") }) else {
            if builder.is_null() {
                set_error(ERR_NULL_POINTER, "builder is null");
            }
            return;
        };
        // SAFETY: `b` is a valid, aligned, uniquely-borrowed builder; `read`
        // moves the value out and `write` puts the transformed value back into
        // the same allocation, so no pointer handed out earlier is invalidated.
        unsafe {
            let owned = std::ptr::read(b).into_inner();
            std::ptr::write(b, CosmosRigidBodyBuilder::new(owned.lock_translations()));
        }
    });
}

/// Explicitly free a builder that has **not been inserted**. After
/// `cosmos_world_insert_body` ownership has already moved, and this function
/// must **not** be called again. null is a no-op. A handle that was never
/// registered, already destroyed/consumed, or misaligned is not freed; the
/// error slot reports `ERR_INVALID_ARGUMENT` ("stale or not created here").
///
/// The real builder allocation is released normally; its small handle shell
/// stays allocated but is removed from the live set, so the old handle remains
/// rejected forever.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_destroy(builder: *mut CosmosRigidBodyBuilder) {
    ffi_guard((), || {
        if builder.is_null() {
            return;
        }
        let Some(real) = take_builder_handle(builder) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "builder handle is stale or was not created here",
            );
            return;
        };
        // SAFETY: `take_builder_handle` removed the live shell and transferred
        // the unique real allocation to this call.
        unsafe { drop(Box::from_raw(real)) };
    });
}

// ---------------------------------------------------------------------------
// World lifecycle and configuration
// ---------------------------------------------------------------------------

/// Create a `CosmosWorld`.
///
/// Parameters:
/// - `dt`: integration step (seconds), legal range `0 < dt ≤ 10`;
/// - `solver_iterations`, `ccd_substeps`: rapier solver parameters;
/// - `orbit_integration`: 0 = `RapierForce` (the default), 1 = `Verlet`,
///   2 = `Yoshida4`,3 = `Yoshida4Kahan`,4 = `ForestRuth8`,5 = `ForestRuth8Kahan`;
///   `6..=u32::MAX` is illegal and returns null (`ERR_INVALID_ARGUMENT`) - previously an unrecognised value
///   silently fell back to first-order `RapierForce`, so the caller believed a higher-order integrator was selected while semi-implicit Euler ran;
/// - `verlet_substeps`: internal substep count of the Verlet path (≥1, effective only in `Verlet` mode);
/// - `n`: the n-body mutual-attraction softening square term (m²); 0 means no softening.
///
/// Returns a handle-shell pointer on success. A failure (panic or failed shell
/// registration) returns null; on shell-registration failure the freshly
/// created real world is released before returning.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_create(
    dt: f64,
    solver_iterations: u32,
    ccd_substeps: u32,
    orbit_integration: u32,
    verlet_substeps: u32,
    n_body_softening_sq: f64,
) -> *mut CosmosWorld {
    ffi_guard(std::ptr::null_mut(), || {
        if !dt.is_finite()
            || dt <= 0.0
            || dt > 10.0
            || !n_body_softening_sq.is_finite()
            || n_body_softening_sq < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid world integration parameters");
            return std::ptr::null_mut();
        }
        let orbit_integration = match orbit_integration {
            0 => OrbitIntegration::RapierForce,
            1 => OrbitIntegration::Verlet,
            2 => OrbitIntegration::Yoshida4,
            3 => OrbitIntegration::Yoshida4Kahan,
            4 => OrbitIntegration::ForestRuth8,
            5 => OrbitIntegration::ForestRuth8Kahan,
            // 6..=u32::MAX is rejected explicitly instead of silently falling back to RapierForce (see the docs above).
            _ => {
                set_error(ERR_INVALID_ARGUMENT, "orbit_integration must be 0..=5");
                return std::ptr::null_mut();
            }
        };
        let cfg = CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt,
            solver_iterations,
            ccd_substeps,
            n_body_softening_sq,
            central_body: None,
            orbit_integration,
            verlet_substeps: verlet_substeps.max(1),
            ..CosmosWorldConfig::default()
        };
        let real = Box::into_raw(Box::new(CosmosWorld::new(cfg)));
        match register_world_shell(real) {
            Some(handle) => handle,
            None => {
                // Registration failed and left ownership of the real world
                // with this call; release it before reporting failure.
                // SAFETY: `real` came from `Box::into_raw` above and no handle
                // became live.
                unsafe { drop(Box::from_raw(real)) };
                set_error(ERR_INTERNAL, "world handle shell registration failed");
                std::ptr::null_mut()
            }
        }
    })
}

/// Destroy an owning world registration. null is a no-op.
///
/// A handle that was never registered, already destroyed, or misaligned is not
/// freed. The error slot reports `ERR_INVALID_ARGUMENT` ("stale or not created
/// here"), and a second call on the same handle takes that path. The real world
/// allocation is released normally; its small handle shell stays allocated but
/// is removed from the live set, so the old handle remains rejected forever.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_destroy(world: *mut CosmosWorld) {
    ffi_guard((), || {
        if world.is_null() {
            return;
        }
        let Some(real) = take_world(world) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "world handle is stale or is not an owning registration",
            );
            return;
        };
        // SAFETY: `take_world` removed the live shell and transferred the unique
        // real allocation to this call.
        unsafe { drop(Box::from_raw(real)) };
    });
}

/// Set the Sun's position (the direction reference for radiation pressure).
///
/// A non-finite position is rejected with `ERR_INVALID_ARGUMENT` and nothing is written: the
/// neighbouring perturbation setters refuse NaN/Inf the same way, and a NaN Sun would poison the
/// light-pressure direction of every body that enables it.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_sun_position(world: *mut CosmosWorld, pos: Vec3) {
    ffi_guard((), || {
        if !finite(&[pos.x, pos.y, pos.z]) {
            set_error(ERR_INVALID_ARGUMENT, "sun position must be finite");
            return;
        }
        if let Some(w) = unsafe { cosmos_world_mut(world, "") } {
            w.set_sun_position(Vector::new(pos.x, pos.y, pos.z));
        }
    });
}

/// Set or change the n-body central body (by integer id: 0=Sun..9=Neptune). A **negative** id clears it.
/// Returns 1 on success / 0 on failure (a null world, or an id that names no body).
///
/// The negative id is the only "clear" sentinel. An id outside `0..=9` (e.g. 42) is rejected with
/// `ERR_INVALID_ARGUMENT` rather than folded into "clear": the two are different intentions, and the
/// old code made an unusable id indistinguishable from a deliberate clear while still returning success.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_central_body(world: *mut CosmosWorld, id: i32) -> u8 {
    ffi_guard(0, || {
        let w = match unsafe { cosmos_world_mut(world, "cosmos world is null") } {
            Some(t) => t,
            None => {
                if world.is_null() {
                    set_error(ERR_NULL_POINTER, "cosmos world is null");
                }
                return 0;
            }
        };
        let body = if id < 0 {
            None
        } else {
            match celestial_by_id(id) {
                Some(body) => Some(body),
                None => {
                    set_error(
                        ERR_INVALID_ARGUMENT,
                        "central body id names no celestial body (a negative id clears it)",
                    );
                    return 0;
                }
            }
        };
        w.set_central_body(body);
        1
    })
}

/// Register a celestial gravity source. For `celestial_id` see `cosmos_world_set_central_body`;
/// `max_sh_degree` limits the highest degree of the spherical-harmonic expansion (bounded by `body.max_degree`).
/// Returns the index of the source registered in the world (≥0 on success; -1 for a bad argument or a null world).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_add_celestial(
    world: *mut CosmosWorld,
    celestial_id: i32,
    max_sh_degree: u32,
) -> i32 {
    ffi_guard(-1, || {
        let w = match unsafe { cosmos_world_mut(world, "") } {
            Some(t) => t,
            None => return -1,
        };
        let body = match celestial_by_id(celestial_id) {
            Some(t) => t,
            None => return -1,
        };
        let src = CelestialSource::new(body, max_sh_degree);
        w.add_celestial(src) as i32
    })
}

/// Register a natural-satellite (moon) gravity source, looked up by index in
/// `mps_formula::celestial_data::MOONS`. Out of range or an empty world returns -1; success returns the internal index (same meaning as `add_celestial`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_add_moon(world: *mut CosmosWorld, moon_index: i32) -> i32 {
    ffi_guard(-1, || {
        let w = match unsafe { cosmos_world_mut(world, "") } {
            Some(t) => t,
            None => return -1,
        };
        let moon = match MOONS.get(moon_index as usize) {
            Some(m) => m,
            None => return -1,
        };
        w.add_moon(moon) as i32
    })
}

/// Register an already-inserted rigid body as an n-body mutual-attraction point source (with a mass in kg).
/// `body` is the packed handle returned by `cosmos_world_insert_body`. Returns 1 / 0.
///
/// `mass` must be finite and positive - if it is not, 0 is returned (`ERR_INVALID_ARGUMENT`) and no source is registered
/// (the same rejection semantics as `world::add_n_body`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_add_n_body(world: *mut CosmosWorld, body: u64, mass: f64) -> u8 {
    ffi_guard(0, || {
        let w = match unsafe { cosmos_world_mut(world, "") } {
            Some(t) => t,
            None => return 0,
        };
        if !mass.is_finite() || mass <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "n-body mass must be finite and positive",
            );
            return 0;
        }
        w.add_n_body(unpack_handle(body), mass);
        1
    })
}

/// Insert a builder and return the packed body handle (`0` = failure). Builder
/// ownership transfers. The mass is also registered as an n-body source. An
/// invalid `mass` (non-finite / non-positive) skips the source registration, but
/// the builder is still inserted (its handle is returned).
///
/// Failure is `0`, matching every other `*_out` style entry point: `pack_handle`
/// adds 1, so `0` can never be a real handle. When `world` is null the real
/// builder is **dropped** here (ownership transferred, so a host that obeys the
/// contract does not leak it on a failed insert). Its handle shell stays
/// allocated but is removed from the live set, so the old builder handle can
/// never be reused.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_insert_body_as_gravity_source(
    world: *mut CosmosWorld,
    builder: *mut CosmosRigidBodyBuilder,
    mass: f64,
) -> u64 {
    ffi_guard(0, || {
        // Take ownership first: every exit path below must release the value.
        let owned = take_builder(builder);
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let Some(builder) = owned else {
            if !builder.is_null() {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "builder handle is stale or was not created here",
                );
            } else {
                set_error(ERR_NULL_POINTER, "builder is null");
            }
            return 0;
        };
        pack_handle(w.insert_body_as_gravity_source(builder.into_inner(), mass))
    })
}

/// Insert a builder and return the packed body handle (`0` = failure). Builder
/// ownership transfers.
///
/// Failure is `0` (see [`cosmos_world_insert_body_as_gravity_source`]); a null
/// `world` still drops the real builder instead of leaking it, while the handle
/// shell stays allocated and unregistered.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_insert_body(
    world: *mut CosmosWorld,
    builder: *mut CosmosRigidBodyBuilder,
) -> u64 {
    ffi_guard(0, || {
        let owned = take_builder(builder);
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let Some(builder) = owned else {
            if !builder.is_null() {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "builder handle is stale or was not created here",
                );
            } else {
                set_error(ERR_NULL_POINTER, "builder is null");
            }
            return 0;
        };
        pack_handle(w.insert_body(builder.into_inner()))
    })
}

/// Set a rigid body's environmental perturbation configuration (atmospheric drag + solar radiation pressure + solar-wind dynamic pressure +
/// Chandrasekhar dynamical friction). Returns 1 / 0.
///
/// Every numeric parameter must be finite (0 is a legal "not configured" value): `NaN`/`±Inf` would be injected
/// straight into the total force by atmospheric_drag / solar_pressure / solar_wind / dynamical_friction
/// and pollute the integration state. Invalid -> returns 0 (`ERR_INVALID_ARGUMENT`) without
/// touching the perturbation table. The `enable_*` int switches take no part in validation.
///
/// `sun_position` is set separately through `cosmos_world_set_sun_position`; the solar-wind direction
/// reuses the world direction `sun_position -> rigid-body position`.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_perturbation(
    world: *mut CosmosWorld,
    body: u64,
    drag_coefficient: f64,
    area: f64,
    enable_drag: i32,
    reflectivity: f64,
    optical_area: f64,
    enable_solar: i32,
    solar_wind_proton_density: f64,
    solar_wind_speed: f64,
    solar_wind_area: f64,
    enable_solar_wind: i32,
    friction_background_density: f64,
    friction_coulomb_log: f64,
    enable_dynamical_friction: i32,
) -> u8 {
    ffi_guard(0, || {
        let w = match unsafe { cosmos_world_mut(world, "") } {
            Some(t) => t,
            None => return 0,
        };
        if !finite(&[
            drag_coefficient,
            area,
            reflectivity,
            optical_area,
            solar_wind_proton_density,
            solar_wind_speed,
            solar_wind_area,
            friction_background_density,
            friction_coulomb_log,
        ]) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "perturbation parameters must be finite",
            );
            return 0;
        }
        w.set_perturbation(
            unpack_handle(body),
            crate::world::PerturbationConfig {
                drag_coefficient,
                area,
                enable_drag: enable_drag != 0,
                reflectivity,
                optical_area,
                enable_solar: enable_solar != 0,
                solar_wind_proton_density,
                solar_wind_speed,
                solar_wind_area,
                enable_solar_wind: enable_solar_wind != 0,
                friction_background_density,
                friction_coulomb_log,
                enable_dynamical_friction: enable_dynamical_friction != 0,
                enable_eclipse: false,
                enable_tidal: false,
                love_number_k2: 0.299,
                tidal_q: 12.0,
                tidal_radius: 0.0,
            },
        );
        1
    })
}

/// Enable the optional solar-activity (F10.7) modulation of the atmospheric density the drag path
/// uses. Returns 1 / 0.
///
/// - `f107` - today's F10.7 solar flux (sfu);
/// - `f107_ref` - the reference flux the mean density model is tabulated at (sfu, typically the
///   quiet-Sun 70 sfu);
/// - `alpha` - the density sensitivity in `1/sfu`
///   (`mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_ALPHA_PER_SFU` is the documented
///   default). `alpha == 0.0` is legal and means "no modulation" (the factor is exactly 1.0).
///
/// The density is corrected as `rho * exp(alpha * (f107 - f107_ref))` by **both** drag paths (the
/// explicit integrators and the `RapierForce` force injection), because they read the same world
/// slot. **Off by default**: a world that never calls this entry produces exactly the density,
/// the drag force and the trajectory it produced before this entry existed.
///
/// Every argument must be finite and the resulting factor must stay finite and positive;
/// otherwise the call returns 0 with `ERR_INVALID_ARGUMENT` and leaves the setting untouched. A
/// null `world` returns 0 with `ERR_NULL_POINTER` in the error slot.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_space_weather(
    world: *mut CosmosWorld,
    f107: f64,
    f107_ref: f64,
    alpha: f64,
) -> u8 {
    ffi_guard(0, || {
        let w = match unsafe { cosmos_world_mut(world, "cosmos world is null") } {
            Some(t) => t,
            None => {
                if world.is_null() {
                    set_error(ERR_NULL_POINTER, "cosmos world is null");
                }
                return 0;
            }
        };
        if !finite(&[f107, f107_ref, alpha]) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "space-weather parameters must be finite",
            );
            return 0;
        }
        if !w.set_space_weather(f107, f107_ref, alpha) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "the solar-activity density factor must stay finite and positive",
            );
            return 0;
        }
        clear_error();
        1
    })
}

/// Report whether a solar-activity (F10.7) density modulation is active, and its parameters.
/// Returns 1 when a setting is active, 0 when it is not.
///
/// Out-pointer contract (the same shape as `cosmos_body_translation_out`): each of `out_f107`,
/// `out_f107_ref` and `out_alpha` points at a writable `f64` and is only written on a `1` return -
/// `f107`, `f107_ref` and `alpha` respectively. Any of them may be null, and a null one is simply
/// not written (the others still are), so a caller that only wants "is it on?" can pass three
/// nulls. On a `0` return **nothing is written**: the outputs keep whatever the caller had, so a
/// stale value can never be mistaken for the current setting.
///
/// A `0` return with `ERR_OK` in the error slot means "no setting is active" (a freshly created
/// world, one that was cleared, or one restored from an archive); a `0` return with
/// `ERR_NULL_POINTER` means `world` was null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_space_weather_out(
    world: *const CosmosWorld,
    out_f107: *mut f64,
    out_f107_ref: *mut f64,
    out_alpha: *mut f64,
) -> u8 {
    ffi_guard(0, || {
        let w = match unsafe { cosmos_world_ref(world, "cosmos world is null") } {
            Some(t) => t,
            None => {
                if world.is_null() {
                    set_error(ERR_NULL_POINTER, "cosmos world is null");
                }
                return 0;
            }
        };
        let Some(weather) = w.space_weather() else {
            clear_error();
            return 0;
        };
        if let Some(out) = unsafe { out_f107.as_mut() } {
            *out = weather.f107;
        }
        if let Some(out) = unsafe { out_f107_ref.as_mut() } {
            *out = weather.f107_ref;
        }
        if let Some(out) = unsafe { out_alpha.as_mut() } {
            *out = weather.alpha;
        }
        clear_error();
        1
    })
}

/// The world-level planet override's "infer it from the central body" code, the
/// value [`cosmos_world_atmosphere_model`] reports for a world that never set one.
pub const COSMOS_ATMOSPHERE_INFER: i32 = -1;
/// [`cosmos_world_set_atmosphere_model`] code: the US Standard Atmosphere 1976.
pub const COSMOS_ATMOSPHERE_EARTH: i32 = 0;
/// [`cosmos_world_set_atmosphere_model`] code: the Mars engineering profile.
pub const COSMOS_ATMOSPHERE_MARS: i32 = 1;
/// [`cosmos_world_set_atmosphere_model`] code: the Titan engineering profile.
pub const COSMOS_ATMOSPHERE_TITAN: i32 = 2;
/// [`cosmos_world_set_atmosphere_model`] code: the Jupiter engineering profile.
pub const COSMOS_ATMOSPHERE_JUPITER: i32 = 3;

/// Decode a C atmosphere-model code. `None` (outer) is an unknown code; `None`
/// inner is [`COSMOS_ATMOSPHERE_INFER`], i.e. "infer from the central body".
fn atmosphere_model_from_code(
    code: i32,
) -> Option<Option<mps_formula::spaceflight::AtmosphereModel>> {
    use mps_formula::spaceflight::AtmosphereModel;
    match code {
        COSMOS_ATMOSPHERE_INFER => Some(None),
        COSMOS_ATMOSPHERE_EARTH => Some(Some(AtmosphereModel::Earth)),
        COSMOS_ATMOSPHERE_MARS => Some(Some(AtmosphereModel::Mars)),
        COSMOS_ATMOSPHERE_TITAN => Some(Some(AtmosphereModel::Titan)),
        COSMOS_ATMOSPHERE_JUPITER => Some(Some(AtmosphereModel::Jupiter)),
        _ => None,
    }
}

/// Force one planet's atmosphere profile in the drag path, or go back to inferring
/// it. Returns 1 / 0.
///
/// `model` is one of [`COSMOS_ATMOSPHERE_EARTH`], [`COSMOS_ATMOSPHERE_MARS`],
/// [`COSMOS_ATMOSPHERE_TITAN`], [`COSMOS_ATMOSPHERE_JUPITER`], or
/// [`COSMOS_ATMOSPHERE_INFER`] to clear the override. The selected profile is what
/// **both** drag paths read - the `RapierForce` force injection and the explicit
/// integrators - because they read the same world slot, so a world can never fly
/// two different atmospheres. Without an override the planet is inferred from the
/// central body's name, which is how every scene worked before this entry.
///
/// The override selects the *profile*, not the *anchor*: a central body that
/// declares a density still scales it (`surface_density / model datum`), exactly
/// as it does for the inferred planet, and a body that declares none is flown
/// unscaled.
///
/// A null `world` returns 0 with `ERR_NULL_POINTER`; an unknown `model` code
/// returns 0 with `ERR_INVALID_ARGUMENT` and leaves the setting untouched.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_atmosphere_model(world: *mut CosmosWorld, model: i32) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let Some(model) = atmosphere_model_from_code(model) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "atmosphere model code is not one of COSMOS_ATMOSPHERE_* (INFER, EARTH, \
                 MARS, TITAN, JUPITER)",
            );
            return 0;
        };
        w.set_atmosphere_model(model);
        clear_error();
        1
    })
}

/// Report the forced planet of the drag path: one of the [`COSMOS_ATMOSPHERE_*`]
/// codes, or [`COSMOS_ATMOSPHERE_INFER`] when the profile is inferred from the
/// central body (the default).
///
/// A null `world` also answers [`COSMOS_ATMOSPHERE_INFER`], with `ERR_NULL_POINTER`
/// in the error slot; the answer alone therefore means "no override is in effect"
/// in both cases and the error slot distinguishes them.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_atmosphere_model(world: *const CosmosWorld) -> i32 {
    ffi_guard(COSMOS_ATMOSPHERE_INFER, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_ATMOSPHERE_INFER;
        };
        clear_error();
        match w.atmosphere_model() {
            None => COSMOS_ATMOSPHERE_INFER,
            Some(mps_formula::spaceflight::AtmosphereModel::Earth) => COSMOS_ATMOSPHERE_EARTH,
            Some(mps_formula::spaceflight::AtmosphereModel::Mars) => COSMOS_ATMOSPHERE_MARS,
            Some(mps_formula::spaceflight::AtmosphereModel::Titan) => COSMOS_ATMOSPHERE_TITAN,
            Some(mps_formula::spaceflight::AtmosphereModel::Jupiter) => COSMOS_ATMOSPHERE_JUPITER,
        }
    })
}

/// The panic fallback sentinel of `ffi_guard`: `i32::MIN` cannot be produced by any legal `StepResult`
/// mapping (the legal return set is `>0`, `-1`, `-2`, `-3`, `-4`, see
/// the docs of [`cosmos_world_step`]). The old implementation reused `-2` (`Skipped(NonFinite)`), so a
/// panic was decoded by the ABI as "dt not finite" and silently swallowed by the host.
const STEP_PANIC_SENTINEL: i32 = i32::MIN;

/// Advance one step and return an `int`-encoded `StepResult`:
/// - `>0`: `Stepped(n)` - the seconds actually advanced ×1000;
/// - `-1`: `Substepped` (the substeps finished);
/// - `-2`: `Skipped(NonFinite)` (dt is NaN/Inf);
/// - `-3`:`Skipped(NonPositive)`(dt ≤ 0);
/// - `-4`: `Skipped(TooLarge)` (dt exceeds the hard 10 s cap);
/// - [`i32::MIN`]: the **panic fallback sentinel** ([`STEP_PANIC_SENTINEL`]) - impossible to confuse with
///   any legal return; in that case `set_error(ERR_INTERNAL, "internal panic")` has already run and the
///   host can tell it apart with `abiLastErrorCode`.
///
/// A null `world` returns `-2` (the only "nothing was advanced" code this entry has) **and** writes
/// `ERR_NULL_POINTER` into the error slot, exactly like [`cosmos_world_step_n`]: without the error slot a
/// null pointer and a non-finite `dt` were bit-for-bit the same answer to the host.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32 {
    ffi_guard(STEP_PANIC_SENTINEL, || {
        let w = match unsafe { cosmos_world_mut(world, "cosmos world is null") } {
            Some(t) => t,
            None => {
                if world.is_null() {
                    set_error(ERR_NULL_POINTER, "cosmos world is null");
                }
                return -2;
            }
        };
        match w.step(dt) {
            StepResult::Stepped(n) => ((n * 1000.0).round() as i64).max(1) as i32,
            StepResult::Substepped { .. } => -1,
            StepResult::Skipped(StepSkipReason::NonFinite) => -2,
            StepResult::Skipped(StepSkipReason::NonPositive) => -3,
            StepResult::Skipped(StepSkipReason::TooLarge) => -4,
        }
    })
}

/// Loop ` times advancing `dt`; any illegal step rejects the whole batch.
/// Returns 0 = success; 1 = NonFinite; 2 = NonPositive; 3 = TooLarge. A null `world` returns 1 with
/// `ERR_NULL_POINTER` in the error slot, so "no world" is distinguishable from "dt is not finite".
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_step_n(world: *mut CosmosWorld, dt: f64, n: u32) -> i32 {
    ffi_guard(1, || {
        let w = match unsafe { cosmos_world_mut(world, "cosmos world is null") } {
            Some(t) => t,
            None => {
                if world.is_null() {
                    set_error(ERR_NULL_POINTER, "cosmos world is null");
                }
                return 1;
            }
        };
        match w.step_n(dt, n) {
            Ok(()) => 0,
            Err(StepSkipReason::NonFinite) => 1,
            Err(StepSkipReason::NonPositive) => 2,
            Err(StepSkipReason::TooLarge) => 3,
        }
    })
}

/// Create the shared-memory arena (the Java zero-copy command channel + state read-back).
///
/// Writes `out_address` / `out_size` (passing ` skips the corresponding output); the returned `*mut CosmosWorld`
/// is unchanged. A world has at most one arena; if one already exists it is kept as it is and `false` is returned. The capacity must be >0 and
/// no more than the limit, and the total allocation must fit the segmented budget: one segment is at most
/// 1 GiB and an arena may span at most 1024 of them (1 TiB in total, `arena::MPS_COSMOS_ARENA_MAX_SEGMENTS`).
/// A larger arena raises the `MPS_COSMOS_ARENA_FLAG_SEGMENTED` header bit, so the host has to map every segment
/// through `cosmos_world_get_shared_arena_segment_*` instead of one buffer. Java uses `out_address`/`out_size` to map this memory
/// as a native-order `ByteBuffer`; command-ring writes and zero-copy body-slot reads both go through it.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null; `out_address` /
/// `out_size`, if non-null, must point at 8 bytes of writable memory.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_create_shared_arena(
    world: *mut CosmosWorld,
    max_bodies: u32,
    max_commands: u32,
    out_address: *mut u64,
    out_size: *mut u64,
) -> i32 {
    ffi_guard(0, || {
        let w = match unsafe { cosmos_world_mut(world, "") } {
            Some(t) => t,
            None => {
                if world.is_null() {
                    set_error(ERR_NULL_POINTER, "cosmos world is null");
                }
                return 0;
            }
        };
        if !out_address.is_null() {
            unsafe {
                *out_address = 0;
            }
        }
        if !out_size.is_null() {
            unsafe {
                *out_size = 0;
            }
        }
        if !w.create_shared_arena(max_bodies, max_commands) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "arena create failed (exists or bad capacity)",
            );
            return 0;
        }
        if !out_address.is_null() {
            unsafe {
                *out_address = w.shared_arena_address();
            }
        }
        if !out_size.is_null() {
            unsafe {
                *out_size = w.shared_arena_size();
            }
        }
        1
    })
}

/// Destroy the shared arena (if any). A null world is a no-op. Java must have released the `ByteBuffer` mapping
/// of that arena before destroying it, otherwise it is a use-after-free.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_destroy_shared_arena(world: *mut CosmosWorld) {
    ffi_guard((), || {
        if let Some(w) = unsafe { cosmos_world_mut(world, "") } {
            w.destroy_shared_arena();
        }
    })
}

/// Get the arena base address (0 when there is no arena). The address source for Java's `ByteBuffer` mapping.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_address(world: *const CosmosWorld) -> u64 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0, |w| w.shared_arena_address())
    })
}

/// Get the total arena size in bytes (0 when there is no arena). The capacity source for Java's `ByteBuffer` mapping.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_size(world: *const CosmosWorld) -> u64 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0, |w| w.shared_arena_size())
    })
}

/// Number of shared-arena commands the drain rejected since the arena was
/// created (0 when there is no arena).
///
/// A command is rejected when the host declared the wrong command-protocol
/// version, named a `cmd_type` this build does not know, targeted a body index
/// that is not live, passed a non-finite argument, sent a quaternion that is not
/// unit-length, or asked for a negative damping.  The first rejection of a step
/// is also what `abiLastError*` reports; this counter covers the rest and is not
/// cleared by a later successful step.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_rejected_commands(
    world: *const CosmosWorld,
) -> u32 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0, |w| w.shared_arena_rejected_commands())
    })
}

/// Number of physical segments the shared arena is split into (0 when there is
/// no arena).
///
/// `1` for every arena small enough to fit in one host mapping, which is every
/// configuration that was legal before segmentation existed: such a host keeps
/// mapping `cosmos_world_get_shared_arena_address` + `..._size` as one buffer. A
/// larger arena raises header `flags` bit `MPS_COSMOS_ARENA_FLAG_SEGMENTED` and
/// the host maps segment `0..count` through the `..._segment_*` accessors.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_segment_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0, |w| w.shared_arena_segment_count())
    })
}

/// Address of arena segment `index` (0 without an arena, or out of range).
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_segment_address(
    world: *const CosmosWorld,
    index: u32,
) -> u64 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0, |w| w.shared_arena_segment_address(index))
    })
}

/// Size in bytes of arena segment `index` (0 without an arena, or out of range).
/// Never exceeds `MPS_COSMOS_ARENA_SEGMENT_BYTES`.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_segment_size(
    world: *const CosmosWorld,
    index: u32,
) -> u64 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0, |w| w.shared_arena_segment_size(index))
    })
}

/// Logical arena offset segment `index` starts at (0 when out of range).
///
/// With the per-segment size this resolves any logical offset to its segment;
/// the region offsets and strides in the header stay authoritative.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_segment_logical_start(
    world: *const CosmosWorld,
    index: u32,
) -> u64 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }
            .map_or(0, |w| w.shared_arena_segment_logical_start(index))
    })
}

/// First body slot (arena index) held by segment `index`, or `u32::MAX`.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_segment_body_base(
    world: *const CosmosWorld,
    index: u32,
) -> u32 {
    ffi_guard(u32::MAX, || {
        unsafe { cosmos_world_ref(world, "") }
            .map_or(u32::MAX, |w| w.shared_arena_segment_body_base(index))
    })
}

/// Number of body slots segment `index` holds (0 when it holds none). A host
/// that maps segments reads body `i` from the segment whose
/// `[body_base, body_base + body_capacity)` range contains `i`.
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_segment_body_capacity(
    world: *const CosmosWorld,
    index: u32,
) -> u32 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }
            .map_or(0, |w| w.shared_arena_segment_body_capacity(index))
    })
}

/// First body whose handle-map entry segment `index` holds (`u32::MAX` when it
/// holds none).
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_segment_handle_base(
    world: *const CosmosWorld,
    index: u32,
) -> u32 {
    ffi_guard(u32::MAX, || {
        unsafe { cosmos_world_ref(world, "") }
            .map_or(u32::MAX, |w| w.shared_arena_segment_handle_base(index))
    })
}

/// Number of handle-map entries segment `index` holds (0 when none).
///
/// # Safety
/// `world` must be a valid pointer produced by `cosmos_world_create`, or null.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_segment_handle_capacity(
    world: *const CosmosWorld,
    index: u32,
) -> u32 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }
            .map_or(0, |w| w.shared_arena_segment_handle_capacity(index))
    })
}

/// Get a rigid body's current position (3×f64). `out` points at a 24-byte native buffer (`Vec3`).
/// Returns 1 on success / -1 for an invalid handle or a null world.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_translation_out(
    world: *const CosmosWorld,
    body: u64,
    out: *mut Vec3,
) -> i32 {
    ffi_guard(-1, || {
        let w = match unsafe { cosmos_world_ref(world, "") } {
            Some(t) => t,
            None => return -1,
        };
        let Some(p) = w.body_translation(unpack_handle(body)) else {
            return -1;
        };
        if let Some(o) = unsafe { out.as_mut() } {
            o.x = p.x;
            o.y = p.y;
            o.z = p.z;
        }
        1
    })
}

/// Get a rigid body's current linear velocity (3×f64). Returns 1 on success / -1 on failure.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_linvel_out(
    world: *const CosmosWorld,
    body: u64,
    out: *mut Vec3,
) -> i32 {
    ffi_guard(-1, || {
        let w = match unsafe { cosmos_world_ref(world, "") } {
            Some(t) => t,
            None => return -1,
        };
        let Some(v) = w.body_linvel(unpack_handle(body)) else {
            return -1;
        };
        if let Some(o) = unsafe { out.as_mut() } {
            o.x = v.x;
            o.y = v.y;
            o.z = v.z;
        }
        1
    })
}

/// Get a rigid body's mass (kg). `-1.0` means an invalid handle or a null world.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_mass(world: *const CosmosWorld, body: u64) -> f64 {
    ffi_guard(-1.0, || {
        let w = match unsafe { cosmos_world_ref(world, "") } {
            Some(t) => t,
            None => return -1.0,
        };
        w.body_mass(unpack_handle(body)).unwrap_or(-1.0)
    })
}

/// Set a body's angular velocity (rad/s, world axes).
///
/// Added because the C ABI had no way to give a body spin: the only channel was
/// the arena command ring's `AddTorque`, which the explicit integration path
/// previously did not consume at all.
///
/// Returns `0` (`ERR_OK`) on success, `ERR_NULL_POINTER` for a null world,
/// `ERR_INVALID_ARGUMENT` for non-finite input, `ERR_NOT_FOUND` for an unknown
/// body handle. New symbol; no published signature changed.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_set_angvel(
    world: *mut CosmosWorld,
    body: u64,
    x: f64,
    y: f64,
    z: f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        if !finite(&[x, y, z]) {
            set_error(ERR_INVALID_ARGUMENT, "angular velocity must be finite");
            return ERR_INVALID_ARGUMENT;
        }
        if !w.set_body_angvel(unpack_handle(body), Vector::new(x, y, z)) {
            set_error(ERR_NOT_FOUND, "unknown body handle");
            return ERR_NOT_FOUND;
        }
        clear_error();
        ERR_OK
    })
}

/// Apply an instantaneous angular impulse (N·m·s) at the body's center of mass.
///
/// Uses `w += I^-1 * impulse` with the body's world-space inverse inertia, i.e.
/// the same relation rapier applies for `apply_torque_impulse`. Unlike
/// [`cosmos_body_set_angvel`] this composes with whatever spin the body already
/// has.
///
/// Returns `0` (`ERR_OK`) on success, `ERR_NULL_POINTER`, `ERR_INVALID_ARGUMENT`
/// (non-finite components) or `ERR_NOT_FOUND` (unknown handle). New symbol.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_add_torque_impulse(
    world: *mut CosmosWorld,
    body: u64,
    x: f64,
    y: f64,
    z: f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        if !finite(&[x, y, z]) {
            set_error(ERR_INVALID_ARGUMENT, "torque impulse must be finite");
            return ERR_INVALID_ARGUMENT;
        }
        if !w.apply_torque_impulse(unpack_handle(body), Vector::new(x, y, z)) {
            set_error(ERR_NOT_FOUND, "unknown body handle");
            return ERR_NOT_FOUND;
        }
        clear_error();
        ERR_OK
    })
}

/// Read a body's angular velocity (rad/s, world axes). `1` = ok / `-1` = failure.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_angvel_out(
    world: *const CosmosWorld,
    body: u64,
    out: *mut Vec3,
) -> i32 {
    ffi_guard(-1, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "cosmos world is null") }) else {
            return -1;
        };
        let Some(v) = w.body_angvel(unpack_handle(body)) else {
            return -1;
        };
        if let Some(o) = unsafe { out.as_mut() } {
            o.x = v.x;
            o.y = v.y;
            o.z = v.z;
        }
        1
    })
}

/// Hill sphere radius (m): the range a rigid body dominates by its own gravity when it acts as a satellite, complementary to the Roche limit.
///
/// The primary's mass is recovered from the GM/G of the body registered by `cosmos_world_set_central_body`; the satellite's mass
/// comes from the rigid body itself; `semi_major_axis` (m) and `eccentricity` (0..=1) are supplied by the
/// caller. `N` means no `central_body` / an invalid handle / an illegal parameter.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_hill_radius_for(
    world: *const CosmosWorld,
    body: u64,
    semi_major_axis: f64,
    eccentricity: f64,
) -> f64 {
    ffi_guard(f64::NAN, || {
        let w = match unsafe { cosmos_world_ref(world, "") } {
            Some(t) => t,
            None => return f64::NAN,
        };
        w.hill_radius_for(unpack_handle(body), semi_major_axis, eccentricity)
            .unwrap_or(f64::NAN)
    })
}

/// The current number of dynamic rigid bodies.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_dynamic_body_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let w = match unsafe { cosmos_world_ref(world, "") } {
            Some(t) => t,
            None => return 0,
        };
        w.dynamic_body_count() as u32
    })
}

/// Dynamic rigid-body count (for sizing a `cosmos_world_dynamic_body_snapshot` call).
///
/// In the current implementation this returns the same number as [`cosmos_world_dynamic_body_count`];
/// it is exported separately with its own count so that the ABI shape lines up with mps-core's
/// `world_dynamic_body_snapshot_count` - Java can use the exact same Java code pattern: first call
/// `cosmosWorldDynamicBodySnapshotCount` to get N, allocate `long[N]` and
/// `double[N * 7]`, then call `cosmosWorldDynamicBodySnapshot` once to pull all the data.
///
/// # Safety
/// `world` may be null (returns 0); in every other case it must be a valid pointer produced by `cosmos_world_create`.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_dynamic_body_snapshot_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let w = match unsafe { cosmos_world_ref(world, "") } {
            Some(t) => t,
            None => return 0,
        };
        w.dynamic_body_count() as u32
    })
}

/// Batch-snapshot the handles + poses of the dynamic rigid bodies (7 f64 per body: pos3 + quat4).
///
/// Exactly parallel to mps-core's `world_dynamic_body_snapshot`, for the same purpose: merge the per-tick
/// path, in which Java used to make N round trips through `cosmos_body_translation_out` to read every pos, into
/// **one JNI call + one contiguous f64[]** - the position-read latency for N=1000 satellites drops
/// from ~600 µs/tick to ~50 µs/tick (see the performance analysis notes §11.1 / §12.1,
/// the M1 + L1 same-root change).
///
/// # Layout
/// - `out_handles[i]`: `pack_handle = ((idx << 32) | generation) + 1` - identical to
///   every other cosmos body-handle ABI such as `cosmos_insert_body` / `cosmos_body_translation_out`
///   (`0` is reserved for failure).
/// - `out_values[i * 7 .. i * 7 + 3]`: position `pos.x, pos.y, pos.z`
/// - `out_values[i * 7 + 3 .. i * 7 + 7]`: rotation `quat.i, quat.j, quat.k, quat.w`
///   (in the same order as rapier3d's `Rotation::xyzw`, so Java can map it directly onto
///   `Quatd(i, j, k, w)` or JOML's `Quaterniond`).
///
/// Only dynamic rigid bodies (`is_dynamic() == true`) are written; fixed / kinematic ones are skipped - consistent with
/// `dynamic_body_count` / `cosmosWorldDynamicBodySnapshotCount`. If the capacity
/// is not enough it fills up to `capacity` and returns the actual count; the caller should allocate by count first.
///
/// # Return value
/// The number of bodies actually written; any illegal precondition returns 0 (and calls `set_error`):
/// - a null `world` -> `ERR_NULL_POINTER`, returns 0
/// - `out_handles` / `out_values` null, or `capacity == 0`,
///   or `capacity > MAX_OUTPUT_CAPACITY` -> `ERR_CAPACITY`, returns 0
///
/// # Safety
/// `out_handles` points at room for at least `capacity` `u64`s; `out_values` points at room for at least
/// `capacity * 7` `f64`s. `world` must be a pointer produced by `cosmos_world_create`
/// or null. The caller should not let another thread touch these two buffers until the write finishes.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_dynamic_body_snapshot(
    world: *const CosmosWorld,
    out_handles: *mut u64,
    out_values: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let w = match unsafe { cosmos_world_ref(world, "") } {
            Some(t) => t,
            None => {
                if world.is_null() {
                    set_error(ERR_NULL_POINTER, "cosmos world is null");
                }
                return 0;
            }
        };
        if out_handles.is_null() || out_values.is_null() {
            set_error(ERR_NULL_POINTER, "snapshot output buffer is null");
            return 0;
        }
        if capacity == 0 || capacity > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid snapshot capacity");
            return 0;
        }

        let capacity = capacity as usize;
        let Some(value_capacity) = buffer_len(out_values, capacity, 7) else {
            return 0;
        };
        if buffer_len(out_handles, capacity, 1).is_none() {
            return 0;
        }
        let handles_out = unsafe { std::slice::from_raw_parts_mut(out_handles, capacity) };
        let values = unsafe { std::slice::from_raw_parts_mut(out_values, value_capacity) };

        // Two-phase snapshot (the same parallel pattern as the explicit integrator path's collect/advance): first collect the
        // dynamic body handles in insertion order, then, with ≥ SNAPSHOT_PARALLEL_MIN of them, compute each body's 7-f64 pose on the rayon pool
        // preserving order (read-only over the bodies), and finally write back into the caller's buffers serially
        // - the output is bit-identical to the serial loop (each body's computation is unchanged and the slots are disjoint).
        const SNAPSHOT_PARALLEL_MIN: usize = 128;
        // The closure captures only `&RigidBodySet` (which is Sync) - `&CosmosWorld` contains the non-Sync
        // `AlignedPosGm` (an aligned NonNull buffer), so it cannot be shared across threads as a whole.
        let bodies_set = w.bodies();
        let handles: Vec<RigidBodyHandle> = bodies_set
            .iter()
            .filter(|(_, body)| body.is_dynamic())
            .take(capacity)
            .map(|(h, _)| h)
            .collect();
        let poses: Vec<[f64; 7]> = if handles.len() >= SNAPSHOT_PARALLEL_MIN {
            {
                use rayon::prelude::*;
                handles
                    .par_iter()
                    .map(|&h| {
                        let body = &bodies_set[h];
                        let pos = body.translation();
                        let rot = body.rotation();
                        [pos.x, pos.y, pos.z, rot.x, rot.y, rot.z, rot.w]
                    })
                    .collect()
            }
        } else {
            handles
                .iter()
                .map(|&h| {
                    let body = &bodies_set[h];
                    let pos = body.translation();
                    let rot = body.rotation();
                    [pos.x, pos.y, pos.z, rot.x, rot.y, rot.z, rot.w]
                })
                .collect()
        };

        let written = poses.len();
        for (i, pose) in poses.iter().enumerate() {
            handles_out[i] = pack_handle(handles[i]);
            values[i * 7..i * 7 + 7].copy_from_slice(pose);
        }

        written as u32
    })
}

// ---------------------------------------------------------------------------
// Radio - interstellar radio propagation (Kelvin space coordinate system)
// ---------------------------------------------------------------------------

/// Enable the radio sub-world. Afterwards bodies can be registered as reflectors and transceivers can be registered and transmit.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_enable_radio(world: *mut CosmosWorld) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        w.enable_radio();
        1
    })
}

/// Query whether the radio sub-world is enabled.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_enabled(world: *const CosmosWorld) -> u8 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0, |w| w.radio_enabled() as u8)
    })
}

/// Set the radio wave speed (m/s). Java calls this once after building the cosmos world; an invalid value falls back to the default.
/// Returns 1 on success / 0 for an invalid world or radio not enabled.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_set_wave_speed(world: *mut CosmosWorld, speed: f64) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if !w.radio_enabled() {
            return 0;
        }
        w.radio_set_wave_speed(speed);
        1
    })
}

/// Read back the current radio wave speed (m/s); an invalid world or disabled radio returns 0.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_wave_speed(world: *const CosmosWorld) -> f64 {
    ffi_guard(0.0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0.0, |w| w.radio_wave_speed())
    })
}

/// Register a reflecting body: `body` is a packed rigid-body handle (`pack_handle`) and `radius` is in metres.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_add_reflector(
    world: *mut CosmosWorld,
    body: u64,
    radius: f64,
) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if !radius.is_finite() || radius <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "reflector radius must be finite and positive",
            );
            return 0;
        }
        w.radio_add_reflector(unpack_handle(body), radius) as u8
    })
}

/// Remove a reflecting body.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_remove_reflector(world: *mut CosmosWorld, body: u64) {
    ffi_guard((), || {
        if let Some(w) = unsafe { cosmos_world_mut(world, "") } {
            w.radio_remove_reflector(unpack_handle(body));
        }
    });
}

/// Register or overwrite a transceiver node.
///
/// Parameter layout (all f64, in order):
/// `id, px, py, pz, vx, vy, vz, dx, dy, dz, frequency, power, sensitivity,
///  rx_gain, tx_gain, beam_angle, owner_body, rx_beam_angle`.
/// `owner_body`: the handle of the rigid body the node belongs to (a ship); 0 means none (used to skip reflection off the source itself).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_register_node(
    world: *mut CosmosWorld,
    values: *const f64,
) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if values.is_null() {
            set_error(ERR_NULL_POINTER, "node values is null");
            return 0;
        }
        let Some(len) = buffer_len(values, 18, 1) else {
            return 0;
        };
        let v = unsafe { std::slice::from_raw_parts(values, len) };
        // The transmit power must be finite: a NaN/Inf power must not reach the propagation formulae (this field does not take part in the link
        // budget directly, but an illegal value means the caller's state is already broken, so it is rejected uniformly).
        if !finite(&v[1..16]) || !v[17].is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "node physical values must be finite");
            return 0;
        }
        w.radio_register_node(crate::radio::RadioNode {
            id: v[0].to_bits(),
            pos: Vector::new(v[1], v[2], v[3]),
            vel: Vector::new(v[4], v[5], v[6]),
            dir: Vector::new(v[7], v[8], v[9])
                .try_normalize()
                .unwrap_or(Vector::Z),
            frequency: v[10],
            power: v[11],
            sensitivity: v[12],
            rx_gain: v[13],
            tx_gain: v[14],
            beam_angle: v[15],
            rx_beam_angle: crate::radio::sanitize_beam_angle(v[17]),
            owner_body: (v[16].to_bits() != 0).then_some(v[16].to_bits()),
        });
        1
    })
}

/// Unregister a transceiver node (`id` is passed as its u64 bit pattern in an f64 slot, i.e. `f64::from_bits(id)`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_unregister_node(world: *mut CosmosWorld, id: f64) {
    ffi_guard((), || {
        if let Some(w) = unsafe { cosmos_world_mut(world, "") } {
            w.radio_unregister_node(id.to_bits());
        }
    });
}

/// Submit an active signal (a transmission).
///
/// Parameter layout (f64, in order):
/// `id, birth_ms, ox, oy, oz, ovx, ovy, ovz, odx, ody, odz,
///  frequency, energy, tx_gain, beam_angle, owner_body`
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_submit_signal(
    world: *mut CosmosWorld,
    values: *const f64,
) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if values.is_null() {
            set_error(ERR_NULL_POINTER, "signal values is null");
            return 0;
        }
        let Some(len) = buffer_len(values, 16, 1) else {
            return 0;
        };
        let v = unsafe { std::slice::from_raw_parts(values, len) };
        // The signal energy must be finite: a NaN/Inf energy would pollute the received power along `energy · dist_att · att ·
        // rx_gain` (a NaN result, or noise misjudged as a receivable packet).
        if !v[1].is_finite() || !finite(&v[2..15]) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "signal physical values must be finite",
            );
            return 0;
        }
        w.radio_submit_signal(crate::radio::ActiveSignal {
            id: v[0].to_bits(),
            birth_ms: v[1] as u64,
            origin: Vector::new(v[2], v[3], v[4]),
            origin_vel: Vector::new(v[5], v[6], v[7]),
            origin_dir: Vector::new(v[8], v[9], v[10])
                .try_normalize()
                .unwrap_or(Vector::Z),
            frequency: v[11],
            energy: v[12],
            tx_gain: v[13],
            beam_angle: v[14],
            owner_body: (v[15].to_bits() != 0).then_some(v[15].to_bits()),
            schedule: Vec::new(),
            cursor: 0,
        });
        1
    })
}

/// Take this round's propagation results: `out` points at a buffer of `capacity * 4` f64s,
/// each entry = `signal_id, rx_node_id, received_power, received_frequency` (ids stored as f64 bit patterns).
/// Returns the actual number of entries.
///
/// - `capacity == 0` -> returns 0 (`ERR_INVALID_ARGUMENT`), checked before the out pointer;
/// - a null `out` with `capacity > 0` -> returns 0 (`ERR_NULL_POINTER`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_take_results(
    world: *mut CosmosWorld,
    out: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        // capacity == 0 is checked before the out pointer: zero capacity needs no buffer at all, so
        // `ERR_INVALID_ARGUMENT` is reported instead of mistaking a deliberate "null + 0" from the caller for
        // `ERR_NULL_POINTER`. A null out with a **non-zero** capacity is still `ERR_NULL_POINTER`.
        if capacity == 0 {
            set_error(ERR_INVALID_ARGUMENT, "capacity is zero");
            return 0;
        }
        if buffer_len(out, capacity as usize, 4).is_none() {
            return 0;
        }
        let results = w.radio_take_results_limited(capacity as usize);
        let n = results.len();
        let out = unsafe { std::slice::from_raw_parts_mut(out, n * 4) };
        for (i, r) in results.iter().take(n).enumerate() {
            out[i * 4] = f64::from_bits(r.signal_id);
            out[i * 4 + 1] = f64::from_bits(r.rx_node_id);
            out[i * 4 + 2] = r.received_power;
            out[i * 4 + 3] = r.received_frequency;
        }
        n as u32
    })
}

/// Advance radio propagation by one round explicitly (called after nodes / signals are submitted; reads the latest body positions).
/// Returns 1 on success / 0 for an invalid world or radio not enabled.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_step(world: *mut CosmosWorld) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if !w.radio_enabled() {
            return 0;
        }
        w.radio_step();
        1
    })
}

/// Automatic recentring: only when the `pivot` rigid body is more than `threshold` metres from the world origin is the
/// floating-origin recentring performed with the pivot position as reference (see `CosmosWorld::recenter`).
///
/// Returns 1 = a recentre was performed, with `out_offset` (3×f64, 24 bytes) receiving the actual translation;
/// returns 0 = not triggered (the distance is under the threshold / an invalid pivot / an illegal threshold) or the world
/// is null - not triggering is not an error, so no error slot is written. `threshold <= 0` counts as an illegal configuration
/// and writes `ERR_INVALID_ARGUMENT`.
///
/// # Safety
/// `world` must be a pointer returned by `cosmos_world_create` (or null); `out_offset`
/// may be null (the caller only wants the boolean), and if non-null it must point at 3 writable f64s.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cosmos_world_auto_recenter(
    world: *mut CosmosWorld,
    pivot: u64,
    threshold: f64,
    out_offset: *mut f64,
) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if !threshold.is_finite() || threshold <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "threshold must be finite and positive",
            );
            return 0;
        }
        let (executed, offset) = w.auto_recenter(unpack_handle(pivot), threshold);
        if executed {
            if let Some(out) = unsafe { out_offset.as_mut() }
                .map(|s| unsafe { std::slice::from_raw_parts_mut(s, 3) })
            {
                out[0] = offset.x;
                out[1] = offset.y;
                out[2] = offset.z;
            }
            1
        } else {
            0
        }
    })
}

// ---------------------------------------------------------------------------
// Frame graph ( / )
// ---------------------------------------------------------------------------

/// Result codes for frame-scope registration.
///
/// Numbered separately from `ERR_*` (`0..6`, the generic ABI errors): this group answers "**can in-frame dynamics
/// be used at all**", and the host needs to tell an illegal argument apart from "this mode / frame does not support it".
///
/// They all enter `cosmos.h` with the `COSMOS_FRAME_` prefix - generic names like `OK` / `UNKNOWN_FRAME` would pollute the
/// host preprocessor's namespace (unlike `ERR_*`, which is an existing C-ecosystem convention,
/// this group was added by this repository).
pub const COSMOS_FRAME_OK: u32 = 0;
/// The frame does not exist (a handle from another graph / an out-of-range index).
pub const COSMOS_FRAME_UNKNOWN_FRAME: u32 = 1001;
/// The frame carries an orientation but this crate cannot carry its dynamics (today this only happens when the frame graph is inconsistent).
///
///  onwards a rotating frame **can** carry
/// dynamics (the Coriolis / centrifugal terms are implemented); `1008` is the new "cannot do it".
pub const COSMOS_FRAME_ROTATING: u32 = 1002;
/// The current integration mode does not support frame scopes (`RapierForce` / `*Kahan`).
/// Frame-scope assignment returns this stable code and leaves the body unassigned.
pub const COSMOS_FRAME_UNSUPPORTED_MODE: u32 = 1003;
/// The coordinate contains `NaN`/`Inf` (including a non-finite frame angular velocity).
pub const COSMOS_FRAME_NON_FINITE: u32 = 1004;
/// The rigid-body handle does not exist, or that body is not in a frame scope.
pub const COSMOS_FRAME_UNKNOWN_BODY: u32 = 1005;
/// The two frames have different roots (no common coordinates).
pub const COSMOS_FRAME_DIFFERENT_ROOT: u32 = 1006;
/// The frame chain depth exceeds `MAX_FRAME_DEPTH`.
pub const COSMOS_FRAME_DEPTH_EXCEEDED: u32 = 1007;
/// An ancestor frame is also rotating: the fictitious forces of two nested rotations need hop-by-hop coordinate transforms, not implemented yet.
///
/// The approximation (simply adding the angular velocities) is exactly right when coaxial and silently wrong otherwise, so it is rejected.
/// Frame-scope assignment returns this stable code and leaves the body's prior frame assignment unchanged.
pub const COSMOS_FRAME_NESTED_ROTATION: u32 = 1008;
/// Levels in the wrong order: the child's `FrameLevel` is not strictly deeper than the parent's.
///
/// Such a graph is numerically convertible, but it bypasses the common ancestor it should go through and pushes cross-scale conversion back to "subtracting
/// two `1e26` values". Rejected at graph-build time instead of being discovered after a trajectory has quietly drifted.
pub const COSMOS_FRAME_LEVEL_OUT_OF_ORDER: u32 = 1009;
/// The sector lattice index exceeds 2^52: the origin is no longer exact.
///
/// Space outside a sector should be carried directly by the galaxy frame instead of being forced into a sector.
pub const COSMOS_FRAME_SECTOR_OUT_OF_RANGE: u32 = 1010;
/// The domain index exceeds the 256-bit encoding range.
///
/// `BigInt` is unbounded, but arena slots / JNI `byte[]` / C buffers are a fixed 96 bytes. An over-wide index is
/// **rejected** rather than truncated - truncation would silently stack two very distant domains into one.
pub const COSMOS_FRAME_DOMAIN_OUT_OF_RANGE: u32 = 1011;
/// IO error of the domain **file archive** (an illegal path, an unwritable directory, a missing or corrupt archive).
///
/// Kept apart from the frame-graph errors: the file system is not the frame graph's business, and mixing it into the group above would make the host think
/// the "coordinate system is inconsistent" when the disk is simply full or the path misspelled.
pub const COSMOS_FRAME_ARCHIVE_IO: u32 = 1012;
/// The archive path was rejected: it is not an **absolute** path, or not valid UTF-8.
///
/// It gets its own code because it is **caller error** (unlike environmental problems such as a full disk or a missing file),
/// and the host should handle its own bugs separately from incidental environmental failures.
pub const COSMOS_FRAME_ARCHIVE_PATH: u32 = 1013;
/// Failure codes of the **world-level snapshot**: an unrecognised integrator ordinal / celestial id / body type in the archive, or frame ids and handles
/// that do not match.
///
/// One code of its own: these are not "the disk broke" but "the archive and this program's world model are not from the same source".
/// The host should tell the user to upgrade instead of retrying.
///
pub const COSMOS_FRAME_WORLD_INCOMPATIBLE: u32 = 1014;
/// `cosmos_world_save` refused to write: the world contains a source the archive
/// format cannot express (a host-constructed `CelestialBody` that is in neither
/// the solar-system table nor the stellar/exoplanet tables).
///
/// A separate code because the save did **not** fail for an environmental reason:
/// nothing was written, and retrying will not help. The old behaviour encoded such
/// a source with an illegal kind byte `0xFF`, so the save returned success while
/// the file could never be read back — a failure that only surfaced on load, long
/// after the data it held was gone.
pub const COSMOS_FRAME_WORLD_UNREPRESENTABLE: u32 = 1015;
/// The requested separation cannot be resolved at the scale the two frames share.
///
/// `position_in_ancestor` stops at the nearest common ancestor, so a nearby pair under a
/// far ancestor loses every significant bit of its difference: at `1e21 m` one ulp is
/// `2.2e5 m`, so asking for a one-kilometre separation there has no representable answer.
/// The engine returns this instead of a plausible-looking number, because a wrong force is
/// worse than a refused query. Callers should move the points into a deeper common frame —
/// the sector lattice already does that internally for same-galaxy pairs.
pub const COSMOS_FRAME_PRECISION_EXHAUSTED: u32 = 1016;

/// Standard level ordinals ( / ): universe 0 -> **domain 1** -> galaxy 2 ->
/// sector 3 -> barycenter 4 -> star 5 -> planet 6 -> satellite 7.
///
/// `add_child` only validates that the child is strictly deeper.
///
/// # The breaking change in v3
///
/// Inserting the "domain" level shifted the old 1..6 all by +1 (galaxy 1 -> 2 ... satellite 6 -> 7). That is why
/// `mps-ffm::ABI_VERSION` went from 2 to 3 at the same time: a host that hard-coded the old level numbers must recompile.
pub const COSMOS_LEVEL_UNIVERSE: u32 = 0;
/// Domain (BigInt lattice, ). See [`COSMOS_LEVEL_UNIVERSE`].
pub const COSMOS_LEVEL_DOMAIN: u32 = 1;
/// See [`COSMOS_LEVEL_UNIVERSE`].
pub const COSMOS_LEVEL_GALAXY: u32 = 2;
/// See [`COSMOS_LEVEL_UNIVERSE`].
pub const COSMOS_LEVEL_SECTOR: u32 = 3;
/// Multi-star barycentre: the common centre of mass of several stars.
pub const COSMOS_LEVEL_BARYCENTER: u32 = 4;
/// The **stellar system** anchor (level 5). Same ordinal as
/// [`COSMOS_LEVEL_STAR`], which is the historical name for this level.
///
/// Level 5 models the system a star's coordinates hang from, not one star: an
/// individual star is an anchor point plus orbital elements *inside* the system, so
/// an S-type planet hangs here with its origin on that star and a P-type planet hangs
/// here with `origin_local ≈ 0`. Splitting "star" and "system" would need a ninth
/// level, and the chain is fixed at eight.
///
/// The old constant is kept because it is a published `#define`; both are 5.
pub const COSMOS_LEVEL_STELLAR_SYSTEM: u32 = 5;
/// See [`COSMOS_LEVEL_STELLAR_SYSTEM`] — the historical name of level 5.
pub const COSMOS_LEVEL_STAR: u32 = 5;
/// See [`COSMOS_LEVEL_UNIVERSE`].
pub const COSMOS_LEVEL_PLANET: u32 = 6;
/// See [`COSMOS_LEVEL_UNIVERSE`].
pub const COSMOS_LEVEL_SATELLITE: u32 = 7;

/// `FrameError` -> the group of codes above.
fn frame_error_code(e: FrameError) -> u32 {
    match e {
        FrameError::UnknownFrame | FrameError::UnknownParent => COSMOS_FRAME_UNKNOWN_FRAME,
        FrameError::UnknownBody => COSMOS_FRAME_UNKNOWN_BODY,
        FrameError::RotatingFrameNotSupported => COSMOS_FRAME_ROTATING,
        FrameError::UnsupportedIntegrationMode => COSMOS_FRAME_UNSUPPORTED_MODE,
        FrameError::NonFiniteOrigin => COSMOS_FRAME_NON_FINITE,
        FrameError::DifferentRoot => COSMOS_FRAME_DIFFERENT_ROOT,
        FrameError::DepthExceeded => COSMOS_FRAME_DEPTH_EXCEEDED,
        FrameError::NestedRotationNotSupported => COSMOS_FRAME_NESTED_ROTATION,
        FrameError::LevelOutOfOrder { .. } => COSMOS_FRAME_LEVEL_OUT_OF_ORDER,
        FrameError::SectorIndexOutOfRange => COSMOS_FRAME_SECTOR_OUT_OF_RANGE,
        FrameError::DomainIndexOutOfRange => COSMOS_FRAME_DOMAIN_OUT_OF_RANGE,
        FrameError::PrecisionExhausted { .. } => COSMOS_FRAME_PRECISION_EXHAUSTED,
    }
}

/// Create a new root frame and return its frame id (`>= 1`; `0` = failure).
///
/// A frame id is a monotonic handle **within this world**; it is never reused and must not cross worlds (passing one from another world yields
/// [`COSMOS_FRAME_UNKNOWN_FRAME`]).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_root(world: *mut CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        w.frames_mut().graph_mut().add_root().index() + 1
    })
}

/// Create a child frame under `parent` with its origin offset from the parent by `(dx, dy, dz)` metres; returns the child's id.
///
/// A static frame (identity orientation, no rotation). For a **rotating frame** such as a planet-fixed one, use
/// [`cosmos_frame_add_child_spinning`].
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_child(
    world: *mut CosmosWorld,
    parent: u32,
    dx: f64,
    dy: f64,
    dz: f64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if !finite(&[dx, dy, dz]) {
            set_error(ERR_INVALID_ARGUMENT, "frame origin must be finite");
            return 0;
        }
        let parent = frame_arg(parent);
        match w
            .frames_mut()
            .graph_mut()
            .add_child(parent, Offset::new(dx, dy, dz), None)
        {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_child rejected");
                frame_error_code(e)
            }
        }
    })
}

/// Create a child frame with a **standard level** under `parent` (, static frame).
///
/// `level` is a `COSMOS_LEVEL_*` (0..=7). When the parent declares a level and the child's is not strictly deeper,
/// `COSMOS_FRAME_LEVEL_OUT_OF_ORDER` is returned - the check exists because "a satellite hanging under the universe
/// root" is numerically computable but bypasses the common ancestor it should go through, taking cross-scale conversion back to "subtracting two `1e26`
/// values".
///
/// Returns the frame id (`>= 1`; `0` = failure).
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_child_leveled(
    world: *mut CosmosWorld,
    parent: u32,
    dx: f64,
    dy: f64,
    dz: f64,
    level: u32,
) -> u32 {
    ffi_guard(0, || {
        use crate::frames::FrameLevel;
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if !finite(&[dx, dy, dz]) {
            set_error(ERR_INVALID_ARGUMENT, "frame origin must be finite");
            return 0;
        }
        let Some(level) = u8::try_from(level).ok().and_then(FrameLevel::from_rank) else {
            set_error(ERR_INVALID_ARGUMENT, "level must be 0..=7");
            return COSMOS_FRAME_LEVEL_OUT_OF_ORDER;
        };
        let parent = frame_arg(parent);
        match w.frames_mut().graph_mut().add_child_leveled(
            parent,
            Offset::new(dx, dy, dz),
            None,
            Vector::ZERO,
            level,
        ) {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_child_leveled rejected");
                frame_error_code(e)
            }
        }
    })
}

/// Create a **satellite** frame under the planet frame `parent` (the finest level of the standard chain, ).
///
/// This is the C shape of `FrameGraph::add_satellite`. [`cosmos_frame_add_child_leveled`]
/// with `level = COSMOS_LEVEL_SATELLITE` would accept any strictly shallower parent, so
/// `Universe -> Satellite` (or a satellite hung under a barycentre) could be built without
/// a word and reported only later by `validate_structure`. A satellite is defined as a body
/// orbiting a **planet**, so this entry applies that rule at the first moment a caller can
/// be told: a parent whose declared level is anything other than `COSMOS_LEVEL_PLANET`
/// yields `COSMOS_FRAME_LEVEL_OUT_OF_ORDER` and **allocates no frame**. An unannotated
/// parent (no declared level, e.g. a plain [`cosmos_frame_add_root`] tree) is accepted for
/// the same compatibility reason as [`cosmos_frame_add_sector`]: old graphs carry no level
/// information, and such a graph is still reported by the validator as
/// `SatelliteOutsidePlanet`.
///
/// `name` / `name_len` is the satellite's **human-readable name** as UTF-8 bytes
/// (`"Moon"`, `"ISS"`) - the same shape as [`cosmos_frame_set_name`], for the same reason:
/// it enters no computation, only diagnostics / recording / archives. A null `name` or
/// `name_len == 0` means "unnamed". Names are **not** unique keys: two satellites of one
/// planet may share a name, and nothing looks a satellite up by name.
///
/// `(ox, oy, oz)` is the displacement from the planet frame's origin in metres - identical
/// to [`cosmos_frame_add_child`]'s offset shape. A non-finite component is refused before
/// anything is allocated.
///
/// On success the **new frame id** (the same `>= 1` 1-based handle every frame entry uses,
/// widened to 64 bits here so the out-parameter does not need a second width convention)
/// is written to `out` and `1` is returned. On any failure it returns `0`, **`out` is not
/// written** (a rejected call can never be mistaken for a frame id the caller forgot to
/// initialise; the same rule as [`cosmos_flight_principal_inertia_out`]), and the thread's
/// error slot carries the reason:
///
/// - `ERR_NULL_POINTER`: null `world`, or null `out`.
/// - `ERR_INVALID_ARGUMENT`: a non-finite offset, or a `name` that is not valid UTF-8.
/// - `ERR_CAPACITY`: `name_len` above the output cap.
/// - `COSMOS_FRAME_UNKNOWN_FRAME`: `parent` does not exist in this world. This covers the
///   1-based encoding's `0` ("no frame") and any handle wider than the frame table as well,
///   because both decode to a frame that cannot exist.
/// - `COSMOS_FRAME_LEVEL_OUT_OF_ORDER`: `parent` exists but is not a planet frame; also
///   the same-level case "a satellite under a satellite".
/// - `COSMOS_FRAME_DEPTH_EXCEEDED`: the parent already sits at `MAX_FRAME_DEPTH`.
///
/// A satellite frame is the **leaf** of the chain, so its orientation / velocities start at
/// the defaults (identity, not spinning, origin at rest); [`cosmos_frame_set_rotation`],
/// [`cosmos_frame_set_angular_velocity`] and friends change them afterwards.
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_satellite(
    world: *mut CosmosWorld,
    parent: u64,
    name: *const u8,
    name_len: u32,
    ox: f64,
    oy: f64,
    oz: f64,
    out: *mut u64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        // The id has no other carrier (the return value is the 0/1 verdict), so a null
        // `out` is a caller bug rather than "I do not want the id".
        if out.is_null() {
            set_error(ERR_NULL_POINTER, "out is null");
            return 0;
        }
        if !finite(&[ox, oy, oz]) {
            set_error(ERR_INVALID_ARGUMENT, "satellite origin must be finite");
            return 0;
        }
        // An empty name and null mean the same ("no name"), exactly as in
        // `cosmos_frame_set_name`: an archive has one representation of "no name", and
        // `FrameGraph::set_name` normalises the empty string to `None` for that reason.
        let text = if name.is_null() || name_len == 0 {
            None
        } else {
            if name_len > MAX_OUTPUT_CAPACITY {
                set_error(ERR_CAPACITY, "name is too long");
                return 0;
            }
            // SAFETY: the caller guarantees `name` has `name_len` readable bytes.
            let bytes = unsafe { std::slice::from_raw_parts(name, name_len as usize) };
            match std::str::from_utf8(bytes) {
                Ok(s) => Some(s),
                Err(_) => {
                    set_error(ERR_INVALID_ARGUMENT, "name must be valid UTF-8");
                    return 0;
                }
            }
        };
        // A 64-bit handle wider than the frame table is not a frame either: it decodes to
        // "no frame" (`0`) and takes the same `COSMOS_FRAME_UNKNOWN_FRAME` path, so an
        // out-of-range value is refused instead of being truncated into a real handle.
        let parent = frame_arg(u32::try_from(parent).unwrap_or(0));
        match w.frames_mut().graph_mut().add_satellite(
            parent,
            text.unwrap_or(""),
            Offset::new(ox, oy, oz),
        ) {
            Ok(id) => {
                // SAFETY: `out` was checked non-null above and the caller guarantees it
                // points at one writable `u64`.
                unsafe { *out = u64::from(id.index()) + 1 };
                1
            }
            Err(e) => {
                // The return value is the verdict, so the specific `COSMOS_FRAME_*` code
                // goes into the error slot - the frame-graph entries that return the code
                // inline cannot be copied here without losing the 0/1 contract.
                set_error(frame_error_code(e), "frame add_satellite rejected");
                0
            }
        }
    })
}

/// Set a frame's origin to the **mass-weighted barycentre** of several mass points (multi-star anchoring, ).
///
/// `members` is a flat `[x, y, z, mass, x, y, z, mass, ...]` (4 f64 per group),
/// with coordinates expressed in `frame`'s **parent frame**. The origin is `Σmᵢrᵢ / Σmᵢ`, so "who orbits whom" never has
/// to be answered: every star is anchored to the same point.
///
/// Parent coordinates rather than root coordinates are mandatory: computing the barycentre at `1e26` wipes out a `1e16` separation completely.
///
/// Returns `0` = success; anything else is a `COSMOS_FRAME_*` code.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_set_barycenter(
    world: *mut CosmosWorld,
    frame: u32,
    members: *const f64,
    member_count: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        if member_count == 0 {
            set_error(ERR_INVALID_ARGUMENT, "member_count must be positive");
            return COSMOS_FRAME_NON_FINITE;
        }
        if members.is_null() {
            set_error(ERR_NULL_POINTER, "members is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        }
        let flats = unsafe { std::slice::from_raw_parts(members, member_count as usize * 4) };
        if !flats.iter().all(|v| v.is_finite()) {
            set_error(ERR_INVALID_ARGUMENT, "barycenter members must be finite");
            return COSMOS_FRAME_NON_FINITE;
        }
        // One group of 4 f64s is `[x, y, z, mass]`; `as_chunks` makes "4 per group" a
        // type-level guarantee (a ragged length was already excluded by `member_count * 4` above).
        let (grouped, _) = flats.as_chunks::<4>();
        let points: Vec<(Vector, f64)> = grouped
            .iter()
            .map(|c| (Vector::new(c[0], c[1], c[2]), c[3]))
            .collect();
        let id = frame_arg(frame);
        if w.frames_mut().graph_mut().set_barycenter(id, &points) {
            COSMOS_FRAME_OK
        } else {
            set_error(ERR_INVALID_ARGUMENT, "barycenter rejected");
            COSMOS_FRAME_UNKNOWN_FRAME
        }
    })
}

/// **Re-parent an in-frame body across frames** (comet capture / escape, ).
///
/// Coordinates convert through the **nearest common ancestor**, the velocity is rebased, and then the root-frame cached view is rebuilt. An escape is the reverse call
/// (planet frame -> star frame), through the same entrance.
///
/// Returns `0` = success; anything else is a `COSMOS_FRAME_*` code (`DIFFERENT_ROOT` means the two frames are not in
/// the same tree; on failure **no state changes**).
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_reparent_frame(
    world: *mut CosmosWorld,
    body: u64,
    new_frame: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let handle = unpack_handle(body);
        if w.frames().state(handle).is_none() {
            set_error(ERR_NOT_FOUND, "body is not frame-scoped");
            return COSMOS_FRAME_UNKNOWN_BODY;
        }
        let frame = frame_arg(new_frame);
        // Goes through the world-side entrance (which rebuilds the collision groups and the root-frame cached view itself) and keeps the specific error code:
        // the host needs to tell "different roots" from "nested rotation".
        match w.reparent_frame(handle, frame) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "reparent rejected");
                frame_error_code(e)
            }
        }
    })
}

/// Create a **sector** frame under `galaxy` with its origin computed from a uniform i64 lattice.
///
/// A sector is a **uniform i64 lattice**: exact index, exact origin, and the spacing between adjacent sectors is always exactly `2^edge_exp`.
/// The origin **must not** come freely from the caller - allowing a free offset means throwing those three exactness properties away, so only the
/// index and the edge-length exponent are accepted here.
///
/// Returns the frame id (`>= 1`; `0` = failure).
///
/// `index_bytes` points at **48 bytes**: each of the three components is 16 bytes of **big-endian two's complement**
/// ([`crate::sector::SECTOR_INDEX_BYTES`]). That shape is for Java's
/// `new BigInteger(byte[])` - the two sides need no byte-order or sign-bit convention.
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_sector(
    world: *mut CosmosWorld,
    galaxy: u32,
    edge_exp: u32,
    index_bytes: *const u8,
) -> u32 {
    ffi_guard(0, || {
        use crate::sector::{SECTOR_INDEX_BYTES, SectorIndex, SectorLattice};
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let Some(lattice) = SectorLattice::new(edge_exp) else {
            set_error(ERR_INVALID_ARGUMENT, "edge_exp must be <= 1023");
            return COSMOS_FRAME_SECTOR_OUT_OF_RANGE;
        };
        let Some(raw) = (unsafe { index_bytes.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "index_bytes is null");
            return 0;
        };
        let mut buf = [0u8; SECTOR_INDEX_BYTES];
        // SAFETY: the caller guarantees `index_bytes` points at 48 bytes.
        buf.copy_from_slice(unsafe { std::slice::from_raw_parts(raw, SECTOR_INDEX_BYTES) });
        let index = SectorIndex::from_bytes(&buf);
        let galaxy = frame_arg(galaxy);
        match w
            .frames_mut()
            .graph_mut()
            .add_sector(galaxy, lattice, index)
        {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_sector rejected");
                frame_error_code(e)
            }
        }
    })
}

/// Read a frame's sector index (writing 48 bytes of big-endian two's complement) and its edge-length exponent. Returns `1` = it is a sector frame, `0` = it is not.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_sector_out(
    world: *const CosmosWorld,
    frame: u32,
    out_index_bytes: *mut u8,
    out_edge_exp: *mut u32,
) -> u32 {
    ffi_guard(0, || {
        use crate::sector::SECTOR_INDEX_BYTES;
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let id = frame_arg(frame);
        let Some(f) = w.frames().graph().frame(id) else {
            return 0;
        };
        let Some((index, edge_exp)) = f.sector() else {
            return 0;
        };
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        let bytes = index.to_bytes();
        // SAFETY: the caller guarantees `out_index_bytes` has room for 48 bytes.
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, SECTOR_INDEX_BYTES);
        }
        if let Some(out) = unsafe { out_edge_exp.as_mut() } {
            *out = edge_exp;
        }
        1
    })
}

/// Look up the sector index of a **galaxy-coordinate** point (writing 48 bytes of big-endian two's complement).
///
/// Returns `1` = found, `0` = the graph has no sector subdivision yet, the coordinate is not finite, or the index exceeds `2^52`.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_sector_of(
    world: *const CosmosWorld,
    x: f64,
    y: f64,
    z: f64,
    out_index_bytes: *mut u8,
) -> u32 {
    ffi_guard(0, || {
        use crate::sector::SECTOR_INDEX_BYTES;
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let Some(index) = w.frames().graph().sector_of(Position::new(x, y, z)) else {
            return 0;
        };
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        let bytes = index.to_bytes();
        // SAFETY: the caller guarantees `out_index_bytes` has room for 48 bytes.
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, SECTOR_INDEX_BYTES);
        }
        1
    })
}

/// The **exactness radius** of a sector index (`2^52`), written as 16 bytes of big-endian two's complement.
///
/// The ABI form of `MAX_SECTOR_INDEX`. **It has to be a function**: a `#define` would give the C side
/// `1 << 52` - in C that is shifting an `int` left by 52 bits (undefined behaviour). And it is an `i128`,
/// so it can only be passed as 16 bytes.
///
/// See .
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_sector_max_index_out(out_index_bytes: *mut u8) -> u32 {
    ffi_guard(0, || {
        use crate::sector::{SECTOR_COMPONENT_BYTES, SectorIndex};
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        let bytes = SectorIndex::new(crate::sector::MAX_SECTOR_INDEX, 0, 0).to_bytes();
        // Only the first component (16 bytes) is written - the bound is one number, not a triple.
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, SECTOR_COMPONENT_BYTES);
        }
        1
    })
}

/// Bytes each index component occupies in FFI / JNI / the arena (16).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_sector_component_bytes() -> u32 {
    ffi_guard(0, || crate::sector::SECTOR_COMPONENT_BYTES as u32)
}

/// Bytes in a complete sector index (48 = 3 × 16).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_sector_index_bytes() -> u32 {
    ffi_guard(0, || crate::sector::SECTOR_INDEX_BYTES as u32)
}

/// Default sector edge-length exponent (`edge = 2^53 m ≈ 0.95 ly`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_sector_default_edge_exp() -> u32 {
    ffi_guard(0, || crate::sector::DEFAULT_SECTOR_EDGE_EXP)
}

// ── Domain: BigInt lattice ─────────────────────────────
// The index is a `num_bigint::BigInt` (unbounded); across languages it travels as **96 bytes** (3 components × 32 bytes
// of big-endian two's complement). Java's `new BigInteger(byte[32])` reads it directly. An index beyond 256 bits is rejected
// (`COSMOS_FRAME_DOMAIN_OUT_OF_RANGE`), never truncated.

// (`COSMOS_FRAME_DOMAIN_OUT_OF_RANGE`), never truncated.

/// Create a **domain** frame under `universe` with its origin computed from the lattice.
///
/// `index_bytes` points at **96 bytes** ([`crate::domain::DOMAIN_INDEX_BYTES`]).
/// Returns the frame id (`>= 1`; `0` = failure).
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_domain(
    world: *mut CosmosWorld,
    universe: u32,
    edge_exp: u32,
    index_bytes: *const u8,
) -> u32 {
    ffi_guard(0, || {
        use crate::domain::{DOMAIN_INDEX_BYTES, DomainIndex, DomainLattice};
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let Some(lattice) = DomainLattice::new(edge_exp) else {
            set_error(ERR_INVALID_ARGUMENT, "edge_exp must be <= 1023");
            return COSMOS_FRAME_DOMAIN_OUT_OF_RANGE;
        };
        if index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "index_bytes is null");
            return 0;
        }
        let mut buf = [0u8; DOMAIN_INDEX_BYTES];
        // SAFETY: the caller guarantees `index_bytes` points at 96 bytes.
        buf.copy_from_slice(unsafe { std::slice::from_raw_parts(index_bytes, DOMAIN_INDEX_BYTES) });
        let index = DomainIndex::from_bytes(&buf);
        let universe = frame_arg(universe);
        match w
            .frames_mut()
            .graph_mut()
            .add_domain(universe, lattice, index)
        {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_domain rejected");
                frame_error_code(e)
            }
        }
    })
}

/// Read a frame's domain index (writing 96 bytes) and its edge-length exponent. Returns `1` = it is a domain frame, `0` = it is not.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_domain_out(
    world: *const CosmosWorld,
    frame: u32,
    out_index_bytes: *mut u8,
    out_edge_exp: *mut u32,
) -> u32 {
    ffi_guard(0, || {
        use crate::domain::DOMAIN_INDEX_BYTES;
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let id = frame_arg(frame);
        let Some(f) = w.frames().graph().frame(id) else {
            return 0;
        };
        let Some((index, edge_exp)) = f.domain() else {
            return 0;
        };
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        // The index stored in the frame already passed the 256-bit check at build time, so it can always be encoded here.
        let Some(bytes) = index.to_bytes() else {
            set_error(ERR_INTERNAL, "stored domain index does not fit 256 bits");
            return 0;
        };
        // SAFETY: the caller guarantees `out_index_bytes` has room for 96 bytes.
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, DOMAIN_INDEX_BYTES);
        }
        if let Some(out) = unsafe { out_edge_exp.as_mut() } {
            *out = edge_exp;
        }
        1
    })
}

/// Look up the domain index of a **world-coordinate** point (writing 96 bytes).
///
/// Returns `1` = found, `0` = the graph has no domain subdivision yet, the coordinate is not finite, or the index found exceeds 256 bits.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_domain_of(
    world: *const CosmosWorld,
    x: f64,
    y: f64,
    z: f64,
    out_index_bytes: *mut u8,
) -> u32 {
    ffi_guard(0, || {
        use crate::domain::DOMAIN_INDEX_BYTES;
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let Some(index) = w.frames().graph().domain_of(Position::new(x, y, z)) else {
            return 0;
        };
        let Some(bytes) = index.to_bytes() else {
            // The domain number found is over-wide: the coordinate is so far out that even 256 bits cannot hold it, so it cannot be encoded.
            set_error(ERR_INVALID_ARGUMENT, "domain index does not fit 256 bits");
            return COSMOS_FRAME_DOMAIN_OUT_OF_RANGE;
        };
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        // SAFETY: the caller guarantees `out_index_bytes` has room for 96 bytes.
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, DOMAIN_INDEX_BYTES);
        }
        1
    })
}

/// Bytes per domain-index component (32) and per complete index (96).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_component_bytes() -> u32 {
    ffi_guard(0, || crate::domain::DOMAIN_COMPONENT_BYTES as u32)
}

/// Bytes in a complete domain index (96 = 3 × 32).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_index_bytes() -> u32 {
    ffi_guard(0, || crate::domain::DOMAIN_INDEX_BYTES as u32)
}

/// Default domain edge-length exponent (`2^80 m ≈ 1.21e24 m`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_default_edge_exp() -> u32 {
    ffi_guard(0, || crate::domain::DEFAULT_DOMAIN_EDGE_EXP)
}

// ── Domain lifecycle: register / unload / load ( §5) ──────────
// A domain is **frame-level static** data, so these entry points are all "one operation per frame" and are not on the per-body per-step hot
// path. The return values all use `COSMOS_FRAME_*` codes.

/// Bring a domain frame under load/unload management. Returns `0` = success.
///
/// Call after building the domain frame (`cosmos_frame_add_domain`) before unloading it.
/// Repeated registration is idempotent. An unknown or unregistered frame cannot be unloaded and
/// yields `COSMOS_FRAME_UNKNOWN_FRAME`.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_register(world: *mut CosmosWorld, frame: u32) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let id = frame_arg(frame);
        match w.domain_register(id) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => frame_error_code(e),
        }
    })
}

/// **Unload** a domain: snapshot the authoritative state into the cache and freeze the dynamic bodies inside it.
///
/// After unloading, the bodies inside that domain are frozen from integration and appear in the
/// arena as **empty slots** (`gen = 0`), so the host no longer reserves mirror memory for them.
/// Unload does not destroy the bodies or their cached state. If it is already unloaded it returns
/// `COSMOS_FRAME_OK` (idempotent); an unknown or unregistered frame returns
/// `COSMOS_FRAME_UNKNOWN_FRAME`.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_unload(world: *mut CosmosWorld, frame: u32) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let id = frame_arg(frame);
        match w.domain_unload(id) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => frame_error_code(e),
        }
    })
}

/// **Load** a domain: restore the frame state and the bodies' authoritative state from the cache, and restore the body types.
///
/// If it is already loaded it returns `0` (idempotent).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_load(world: *mut CosmosWorld, frame: u32) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let id = frame_arg(frame);
        match w.domain_load(id) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => frame_error_code(e),
        }
    })
}

/// Whether that domain is loaded. Returns `1` = loaded, `0` = unloaded, `-1` = that frame is not a registered domain.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_is_loaded(world: *const CosmosWorld, frame: u32) -> i32 {
    ffi_guard(-1, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return -1;
        };
        let id = frame_arg(frame);
        match w.domain_is_loaded(id) {
            Some(true) => 1,
            Some(false) => 0,
            None => -1,
        }
    })
}

/// Number of loaded domains.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_loaded_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        w.domain_loaded_count() as u32
    })
}

/// The cosmos **timestamp** (seconds): the simulation timeline shared by the whole world.
///
/// A domain archive records it, and reloading uses it to compute the gap.
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_time(world: *const CosmosWorld) -> i64 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        w.timestamp()
    })
}

/// Set the timeline to a given instant (aligning the epoch for an offline continuation). Returns `0` = success.
///
/// It only changes the time label and touches no body or frame state; to "evolve the world to a given instant" use
/// [`cosmos_domain_restore_catch_up`].
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_time(world: *mut CosmosWorld, micros: i64) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        // Any i64 microseconds value is a legal instant (negatives included), so there is no "illegal input" branch.
        w.set_timestamp(micros);
        COSMOS_FRAME_OK
    })
}

/// **Load the archive + catch up to the world's now**.
///
/// The domain was unloaded for Δt, and reloading catches that Δt up: only the domain's bodies take part in the integration, the rest stay temporarily frozen, and
/// the world's `dt` steps the advance. The catch-up **does not advance the world clock** (it consumes the backlog).
///
/// `out_steps` (may be null) receives the number of steps actually caught up; `out_gap` (may be null) receives the gap in seconds.
///
/// Returns `0` = success; `1013` = the path is not absolute; `1012` = a missing or corrupt file / other IO.
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_restore_catch_up(
    world: *mut CosmosWorld,
    frame: u32,
    path: *const u8,
    path_len: u32,
    out_steps: *mut u32,
    out_gap: *mut i64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let id = frame_arg(frame);
        match w.domain_restore_and_catch_up_from(id, &path) {
            Ok(report) => {
                if let Some(out) = unsafe { out_steps.as_mut() } {
                    *out = report.catch_up_steps;
                }
                if let Some(out) = unsafe { out_gap.as_mut() } {
                    *out = report.gap_micros;
                }
                COSMOS_FRAME_OK
            }
            Err(e) => store_error_code(e),
        }
    })
}

/// Number of unloaded domains.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_unloaded_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        w.domain_unloaded_count() as u32
    })
}

/// Decode `(ptr, len)` into a UTF-8 path. A non-UTF-8 value or null returns `N.
fn path_from_raw(path: *const u8, len: u32) -> Option<std::path::PathBuf> {
    if path.is_null() || len == 0 {
        return None;
    }
    let bytes = unsafe { std::slice::from_raw_parts(path, len as usize) };
    std::str::from_utf8(bytes)
        .ok()
        .map(std::path::PathBuf::from)
}

/// Map a `StoreError` onto a status code and write the io details into `last_error`.
fn store_error_code(e: crate::domain_store::StoreError) -> u32 {
    use crate::domain_store::StoreError;
    match e {
        StoreError::Frame(fe) => frame_error_code(fe),
        StoreError::Io(io) => {
            // A non-absolute path (`InvalidInput`) gets a code of its own: that is **caller error**,
            // and it has to be distinguishable from environmental problems like a full disk or a missing file.
            if io.kind() == std::io::ErrorKind::InvalidInput {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "storage path rejected (must be absolute)",
                );
                COSMOS_FRAME_ARCHIVE_PATH
            } else {
                set_error(ERR_INTERNAL, "domain archive io failure");
                COSMOS_FRAME_ARCHIVE_IO
            }
        }
    }
}

/// **Unload and archive** a domain to the **absolute file path** `path` ( §7).
///
/// The path must be **absolute** (`C:\saves\dom1.mpsdom`, `/saves/dom1.mpsdom`): a relative path
/// drifts with the host's working directory, so two unloads of the same domain could land in different files. A relative path returns
/// `COSMOS_FRAME_ARCHIVE_PATH`(1013) and **changes no state**.
///
/// A missing target directory is created automatically; the write is atomic (`.tmp` + `rename`).
///
/// Returns `0` = success; `1013` = the path is not absolute / not valid UTF-8; `1012` = another IO failure;
/// anything else is a `COSMOS_FRAME_*` frame-graph code.
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_archive(
    world: *mut CosmosWorld,
    frame: u32,
    path: *const u8,
    path_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let id = frame_arg(frame);
        match w.domain_archive_to(id, &path) {
            Ok(_stats) => COSMOS_FRAME_OK,
            Err(e) => store_error_code(e),
        }
    })
}

/// Read an archive back **from an absolute file path** and restore a domain ( §7).
///
/// The three checks are in [`CosmosWorld::domain_restore`]: the frame id must match, the frames the archive references must still be in
/// the frame graph, and the checksum must be right. Failing any one of them changes **no** world state.
///
/// Returns `0` = success; `1013` = the path is not absolute; `1012` = a missing or corrupt file / other IO.
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_restore(
    world: *mut CosmosWorld,
    frame: u32,
    path: *const u8,
    path_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let id = frame_arg(frame);
        match w.domain_restore_from(id, &path) {
            Ok(_report) => COSMOS_FRAME_OK,
            Err(e) => store_error_code(e),
        }
    })
}

/// C ABI mirror of [`crate::domain_store::DomainRestoreReport`].
///
/// Written by [`cosmos_domain_restore_out`] and
/// [`cosmos_domain_restore_catch_up_out`]; the older entry points keep their own
/// signatures (adding parameters would break every existing caller).
///
/// `angular_velocity_lost` is the field those older entry points cannot express:
/// `1` means the archive was v4 or older, so every body in the domain was restored
/// with zero angular velocity. A host that ignores it sees a rotating system come
/// back frozen, with no numeric error anywhere.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CosmosDomainRestoreReport {
    /// Timestamp stored in the archive (`i64` microseconds).
    pub archive_micros: i64,
    /// World timestamp at restore time (`i64` microseconds).
    pub world_micros: i64,
    /// `world_micros - archive_micros` (`> 0` = the domain was behind).
    pub gap_micros: i64,
    /// Effective catch-up sub-step in seconds (`0` = no catch-up ran).
    pub sub_dt: f64,
    /// Catch-up steps actually run (`0` = none).
    pub catch_up_steps: u32,
    /// `1` = every attempted catch-up step advanced the world.
    pub caught_up: u8,
    /// `1` = the step count was clamped (the backlog was not consumed).
    pub truncated: u8,
    /// `1` = the archive carried no angular velocities (v4 or older); restored as zero.
    pub angular_velocity_lost: u8,
}

impl CosmosDomainRestoreReport {
    fn from_report(report: &crate::domain_store::DomainRestoreReport) -> Self {
        Self {
            archive_micros: report.archive_micros,
            world_micros: report.world_micros,
            gap_micros: report.gap_micros,
            sub_dt: report.sub_dt,
            catch_up_steps: report.catch_up_steps,
            caught_up: u8::from(report.caught_up),
            truncated: u8::from(report.truncated),
            angular_velocity_lost: u8::from(report.angular_velocity_lost),
        }
    }
}

/// **Read a domain archive and restore it**, reporting the full outcome.
///
/// Increment-only sibling of [`cosmos_domain_restore`]: same arguments plus
/// `out_report`. The out pointer may be null, in which case nothing is written.
///
/// Returns `0` = success; `1013` = path not absolute; `1012` = missing/corrupt
/// file or other IO; otherwise a `COSMOS_FRAME_*` frame-graph code.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_restore_out(
    world: *mut CosmosWorld,
    frame: u32,
    path: *const u8,
    path_len: u32,
    out_report: *mut CosmosDomainRestoreReport,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let id = frame_arg(frame);
        match w.domain_restore_from(id, &path) {
            Ok(report) => {
                if let Some(out) = unsafe { out_report.as_mut() } {
                    *out = CosmosDomainRestoreReport::from_report(&report);
                }
                COSMOS_FRAME_OK
            }
            Err(e) => store_error_code(e),
        }
    })
}

/// **Read a domain archive, restore it and catch up to "now"**, reporting the
/// full outcome.
///
/// Increment-only sibling of [`cosmos_domain_restore_catch_up`]: it keeps that
/// entry point's `out_steps`/`out_gap` information inside `out_report` *and* adds
/// `angular_velocity_lost`, which the older pointer pair cannot express.
///
/// Returns the same codes as [`cosmos_domain_restore_catch_up`].
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_restore_catch_up_out(
    world: *mut CosmosWorld,
    frame: u32,
    path: *const u8,
    path_len: u32,
    out_report: *mut CosmosDomainRestoreReport,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let id = frame_arg(frame);
        match w.domain_restore_and_catch_up_from(id, &path) {
            Ok(report) => {
                if let Some(out) = unsafe { out_report.as_mut() } {
                    *out = CosmosDomainRestoreReport::from_report(&report);
                }
                COSMOS_FRAME_OK
            }
            Err(e) => store_error_code(e),
        }
    })
}

/// **Save the whole world as a snapshot** to an absolute path.
///
/// Unlike the session-level `cosmos_domain_archive`, this also stores the **body definitions** (mass, principal inertia, body type,
/// damping, `gravity_scale`) together with the **gravity sources** (n-body point sources, celestial J zonals), so
/// "save -> process exits -> a new process reads it back -> keep running" holds.
///
/// The path must be **absolute** (same as `cosmos_domain_archive`: a relative path drifts with the working directory).
/// A missing directory is created automatically; the write is atomic.
///
/// Returns `0` = success; `1013` = the path is not absolute; `1012` = the write failed;
/// `1015` = the world cannot be expressed by the archive format (see
/// [`COSMOS_FRAME_WORLD_UNREPRESENTABLE`]) — nothing is written in that case.
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_save(
    world: *const CosmosWorld,
    path: *const u8,
    path_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        use crate::world_store::WorldStoreError;
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        // Fail **before** touching the disk. Building the archive is where an
        // inexpressible source is detected; encoding then re-checks the same
        // invariant, so no partial or permanently unreadable file can be produced.
        let archive = match w.build_world_archive() {
            Ok(archive) => archive,
            Err(e) => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    match &e {
                        WorldStoreError::UnnamedCelestial => {
                            "world contains a celestial source with no stable identity; \
                             the archive format cannot store it"
                        }
                        _ => "world cannot be expressed as an archive",
                    },
                );
                return COSMOS_FRAME_WORLD_UNREPRESENTABLE;
            }
        };
        let store =
            crate::world_store::WorldStore::new(path.parent().unwrap_or(std::path::Path::new(".")));
        match store.save_archive_to(&path, &archive) {
            Ok(_) => COSMOS_FRAME_OK,
            Err(e) if e.kind() == std::io::ErrorKind::InvalidInput => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "storage path rejected (must be absolute)",
                );
                COSMOS_FRAME_ARCHIVE_PATH
            }
            Err(e) if e.kind() == std::io::ErrorKind::InvalidData => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "world snapshot contains a source the archive format cannot express",
                );
                COSMOS_FRAME_WORLD_UNREPRESENTABLE
            }
            Err(_) => {
                set_error(ERR_INTERNAL, "world snapshot write failed");
                COSMOS_FRAME_ARCHIVE_IO
            }
        }
    })
}

/// **Cold start**: read a world snapshot back from an absolute path and rebuild the **whole** world.
///
/// The semantics are "become that world", not "merge": the existing frame graph / bodies / gravity sources are cleared. Merging would produce
/// an unexplainable hybrid whenever handles collide.
///
/// Returns `0` = success; `1013` = the path is not absolute; `1012` = the file is missing or corrupt;
/// `1014` = the archive and this program's world model are not from the same source (an unrecognised integrator ordinal / celestial id / body type, or frame ids and
/// handles that do not match).
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_load(
    world: *mut CosmosWorld,
    path: *const u8,
    path_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        use crate::world_store::WorldStoreError;
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let store =
            crate::world_store::WorldStore::new(path.parent().unwrap_or(std::path::Path::new(".")));
        let archive = match store.load_archive_from(&path) {
            Ok(a) => a,
            Err(e) if e.kind() == std::io::ErrorKind::InvalidInput => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "storage path rejected (must be absolute)",
                );
                return COSMOS_FRAME_ARCHIVE_PATH;
            }
            Err(_) => {
                set_error(ERR_INTERNAL, "world snapshot read failed");
                return COSMOS_FRAME_ARCHIVE_IO;
            }
        };
        match w.restore_world(&archive) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => {
                set_error(
                    ERR_INTERNAL,
                    match &e {
                        WorldStoreError::UnknownIntegrator(_) => "unknown integrator code",
                        WorldStoreError::UnknownCelestial(_) => "unknown celestial id",
                        WorldStoreError::UnknownCelestialName(_) => "unknown celestial name",
                        WorldStoreError::UnnamedCelestial => "unnamed celestial source",
                        WorldStoreError::UnsupportedBodyType => "unsupported body type",
                        WorldStoreError::FrameIdMismatch { .. } => "frame id mismatch",
                        WorldStoreError::HandleMismatch { .. } => "body handle mismatch",
                        WorldStoreError::Frame(_) => "frame graph rejected the rebuild",
                        WorldStoreError::ArenaRejected { .. } => "arena capacity rejected",
                        WorldStoreError::UnknownRelativistic(_) => "unknown relativity mode",
                    },
                );
                COSMOS_FRAME_WORLD_INCOMPATIBLE
            }
        }
    })
}

/// Read the level ordinal a frame declares (`0..=7`); `-1` when undeclared and `-2` when the frame does not exist.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_level(world: *const CosmosWorld, frame: u32) -> i32 {
    ffi_guard(-2, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return -2;
        };
        let id = frame_arg(frame);
        match w.frames().graph().frame(id) {
            Some(f) => f.level().map_or(-1, |l| l.rank() as i32),
            None => -2,
        }
    })
}

/// Set a frame's **human-readable name** (UTF-8; the names `mps-cosmos` writes are Chinese, so callers pass UTF-8 bytes and the length is counted in bytes).
///
/// A null `n` or `ame_len == 0` = **clear** the name ("empty name" and "no name" are the same
/// thing, see `FrameGraph::set_name`). Once written it goes to disk with the domain archive and comes back on restore
/// ( §7).
///
/// The name **takes part in no computation**: the state stepped out before and after a rename is bit-identical.
///
/// Returns `0` = success; `ERR_NULL_POINTER` = a null world; `ERR_INVALID_ARGUMENT` =
/// not valid UTF-8; `ERR_CAPACITY` = too long; `COSMOS_FRAME_UNKNOWN_FRAME` = no such frame.
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_set_name(
    world: *mut CosmosWorld,
    frame: u32,
    name: *const u8,
    name_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        // An empty string and null mean the same: "no name". An archive has exactly one representation, otherwise after a round trip
        // an "empty name" would impersonate "no name".
        let text = if name.is_null() || name_len == 0 {
            None
        } else {
            if name_len > MAX_OUTPUT_CAPACITY {
                set_error(ERR_CAPACITY, "name is too long");
                return ERR_CAPACITY;
            }
            // SAFETY: the caller guarantees `n` has `n` readable bytes.
            let bytes = unsafe { std::slice::from_raw_parts(name, name_len as usize) };
            match std::str::from_utf8(bytes) {
                Ok(s) => Some(s),
                Err(_) => {
                    set_error(ERR_INVALID_ARGUMENT, "name must be valid UTF-8");
                    return ERR_INVALID_ARGUMENT;
                }
            }
        };
        let id = frame_arg(frame);
        if w.frames_mut().graph_mut().set_name(id, text) {
            COSMOS_FRAME_OK
        } else {
            set_error(ERR_NOT_FOUND, "frame does not exist");
            COSMOS_FRAME_UNKNOWN_FRAME
        }
    })
}

/// Read the **UTF-8 byte length** of a frame's name (no NUL included).
///
/// Returns `>= 0` = the byte count (`0` = no name); `-1` = no such frame.
///
/// The first half of a two-pass read: ask for the length first, then allocate a buffer and call [`cosmos_frame_name_out`]. That way
/// the ABI neither has to "guess a large enough buffer" nor write half a UTF-8 code point into the caller's memory.
///
/// **The JNI side does not expose this one separately**: `cosmosFrameName` composes the two passes internally and returns the
/// `jstring` directly. That is not an omission - the two-pass form solves a **memory management** problem of C callers (who allocates,
/// how large), while Java's `String` is managed by the JVM, and exposing it would only add a pointless round trip for the host.
/// So "no JNI" for these two entry points is a design decision, not a coverage gap.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_name_len(world: *const CosmosWorld, frame: u32) -> i64 {
    ffi_guard(-1, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return -1;
        };
        let id = frame_arg(frame);
        match w.frames().graph().frame(id) {
            Some(f) => f.name().map_or(0, |n| n.len() as i64),
            None => -1,
        }
    })
}

/// Write a frame's name bytes (UTF-8) into `out_name` (**no NUL is written**).
///
/// Returns the **complete byte count** of the name regardless of whether it was actually written:
///
/// - `out_name` non-null and `capacity >= the returned length` -> it was written;
/// - otherwise **not one byte is written**; the caller grows the buffer to the returned size and calls again (no truncated UTF-8 can appear).
///
/// `0` = no name; `-1` = a null world or no such frame.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_name_out(
    world: *const CosmosWorld,
    frame: u32,
    out_name: *mut u8,
    capacity: u32,
) -> i64 {
    ffi_guard(-1, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return -1;
        };
        let id = frame_arg(frame);
        let Some(f) = w.frames().graph().frame(id) else {
            return -1;
        };
        let Some(text) = f.name() else {
            return 0;
        };
        let len = text.len();
        if !out_name.is_null() && capacity as usize >= len {
            // SAFETY: the caller guarantees `out_name` has `capacity >= len` writable bytes.
            unsafe {
                std::ptr::copy_nonoverlapping(text.as_ptr(), out_name, len);
            }
        }
        len as i64
    })
}

/// Create a **rotating** frame (a planet-fixed one) under `parent` with origin offset `(dx, dy, dz)` metres and
///
/// a body living in such a frame receives the Coriolis force `−2ω×v` and the centrifugal force `−ω×(ω×r)` (`
/// ). The frame's orientation advances by `ω·dt`
/// on every `step`, so a replay that reproduces the same `dt` sequence lines up bit for bit.
///
/// Returns `COSMOS_FRAME_NESTED_ROTATION` when an ancestor frame is also rotating (rejected rather than approximated).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_child_spinning(
    world: *mut CosmosWorld,
    parent: u32,
    dx: f64,
    dy: f64,
    dz: f64,
    wx: f64,
    wy: f64,
    wz: f64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if !finite(&[dx, dy, dz, wx, wy, wz]) {
            set_error(ERR_INVALID_ARGUMENT, "frame origin/spin must be finite");
            return 0;
        }
        let parent = frame_arg(parent);
        // The initial orientation is the identity: a caller wanting "already turned to some angle" follows up with
        // `cosmos_frame_set_rotation`.
        match w.frames_mut().graph_mut().add_child_spinning(
            parent,
            Offset::new(dx, dy, dz),
            None,
            Vector::new(wx, wy, wz),
        ) {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_child_spinning rejected");
                frame_error_code(e)
            }
        }
    })
}

/// Set a frame's angular velocity (`0` = stop rotating). Returns `0` = success, otherwise a `COSMOS_FRAME_*` code.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_set_angular_velocity(
    world: *mut CosmosWorld,
    frame: u32,
    wx: f64,
    wy: f64,
    wz: f64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_NON_FINITE;
        };
        if !finite(&[wx, wy, wz]) {
            set_error(ERR_INVALID_ARGUMENT, "angular velocity must be finite");
            return COSMOS_FRAME_NON_FINITE;
        }
        let id = frame_arg(frame);
        if w.frames_mut()
            .graph_mut()
            .set_angular_velocity(id, Vector::new(wx, wy, wz))
        {
            COSMOS_FRAME_OK
        } else {
            COSMOS_FRAME_UNKNOWN_FRAME
        }
    })
}

/// Set a frame's orientation relative to its parent (quaternion `(qi, qj, qk, qw)`).
///
/// Independent of the angular velocity: the orientation is the **current angle** and the angular velocity its rate of change. `step` advances the orientation only by the angular velocity,
/// and this entrance is for initialising a frame to some epoch angle.
/// Returns `0` = success, otherwise a `COSMOS_FRAME_*` code.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_set_rotation(
    world: *mut CosmosWorld,
    frame: u32,
    qi: f64,
    qj: f64,
    qk: f64,
    qw: f64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_NON_FINITE;
        };
        if !finite(&[qi, qj, qk, qw]) {
            set_error(ERR_INVALID_ARGUMENT, "rotation must be finite");
            return COSMOS_FRAME_NON_FINITE;
        }
        // In this fork `Rotation` is a bare quaternion (a `DVec4` with xyzw component access,
        // not a `UnitQuaternion` wrapper): there is no `try_normalize`, so degenerate quaternions have to be rejected here.
        // The ABI order is `(qi,qj,qk,qw)` and `from_xyzw` also takes `(x,y,z,w)`.
        let raw = Rotation::from_xyzw(qi, qj, qk, qw);
        let (qx, qy, qz, qw_c) = (raw.x, raw.y, raw.z, raw.w);
        let norm_sq = qx * qx + qy * qy + qz * qz + qw_c * qw_c;
        if !norm_sq.is_finite() || norm_sq <= f64::MIN_POSITIVE {
            set_error(ERR_INVALID_ARGUMENT, "quaternion is degenerate");
            return COSMOS_FRAME_NON_FINITE;
        }
        let rot = raw.normalize();
        let id = frame_arg(frame);
        if w.frames_mut().graph_mut().set_rotation(id, rot) {
            COSMOS_FRAME_OK
        } else {
            COSMOS_FRAME_UNKNOWN_FRAME
        }
    })
}

/// Read a frame's angular velocity relative to its parent (3×f64). Returns `1` = written, `0` = no such frame.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_angular_velocity_out(
    world: *const CosmosWorld,
    frame: u32,
    out_xyz: *mut f64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let Some(out) =
            (unsafe { out_xyz.as_mut() }).map(|s| unsafe { std::slice::from_raw_parts_mut(s, 3) })
        else {
            set_error(ERR_NULL_POINTER, "out_xyz is null");
            return 0;
        };
        let id = frame_arg(frame);
        match w.frames().graph().frame(id) {
            Some(f) => {
                let omega = f.angular_velocity();
                out[0] = omega.x;
                out[1] = omega.y;
                out[2] = omega.z;
                1
            }
            None => 0,
        }
    })
}

/// Register a rigid body under `frame` with the **in-frame coordinates supplied directly by the caller** (`lx, ly, lz` metres).
///
/// This is the correct entrance for multi-scale scenes: deriving them from root-frame coordinates loses bits (`1e26 + 7e6 == 1e26`).
/// Returns `0` = success; anything else is a code from the [`COSMOS_FRAME_OK`] family.
/// `COSMOS_FRAME_UNSUPPORTED_MODE` and `COSMOS_FRAME_NESTED_ROTATION` are stable capability refusals;
/// on either result the body remains in its prior frame. Bodies in distinct frames do not collide;
/// cross-frame contact is unsupported and filtered by collision groups.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_assign_frame_local(
    world: *mut CosmosWorld,
    body: u64,
    frame: u32,
    lx: f64,
    ly: f64,
    lz: f64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_NON_FINITE, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_NON_FINITE;
        };
        if !finite(&[lx, ly, lz]) {
            set_error(ERR_INVALID_ARGUMENT, "frame-local position must be finite");
            return COSMOS_FRAME_NON_FINITE;
        }
        let frame = frame_arg(frame);
        match w.assign_frame_local(unpack_handle(body), frame, Position::new(lx, ly, lz)) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => frame_error_code(e),
        }
    })
}

/// Remove a rigid body's frame scope (back to the root-frame path). Returns `1` = removed, `0` = it had none.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_detach_frame(world: *mut CosmosWorld, body: u64) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        u32::from(w.detach_frame(unpack_handle(body)))
    })
}

/// Get a rigid body's **in-frame** position (3×f64, 24 bytes); when it has no frame the root-frame position is written and 0 is returned.
///
/// Returns `1` = in-frame coordinates were written, `0` = root-frame coordinates were written (the body has no frame).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_frame_local_out(
    world: *const CosmosWorld,
    body: u64,
    out_xyz: *mut f64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        let handle = unpack_handle(body);
        let Some(out) =
            (unsafe { out_xyz.as_mut() }).map(|s| unsafe { std::slice::from_raw_parts_mut(s, 3) })
        else {
            set_error(ERR_NULL_POINTER, "out_xyz is null");
            return 0;
        };
        if let Some(state) = w.frames().state(handle) {
            let (x, y, z) = state.position().xyz();
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return 1;
        }
        match w.body_translation(handle) {
            Some(p) => {
                out[0] = p.x;
                out[1] = p.y;
                out[2] = p.z;
                0
            }
            None => {
                set_error(ERR_NOT_FOUND, "body not found");
                0
            }
        }
    })
}

/// Get the id of the frame a rigid body belongs to (1-based); returns 0 when it has no frame.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_frame_id(world: *const CosmosWorld, body: u64) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        w.frames()
            .state(unpack_handle(body))
            .map_or(0, |s| s.frame().index() + 1)
    })
}

/// The current number of in-frame rigid bodies (the quantified form of `frames.is_active()`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_framed_body_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        w.frames().len() as u32
    })
}

/// Number of frames (roots included; discarded slots excluded - this module offers no removal).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_frame_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        w.frames().graph().len() as u32
    })
}

/// Displacement between two bodies, computed **in the coordinates of their nearest common ancestor** (the correct entrance for cross-scale gravity).
///
/// Writes 3×f64 into `out_xyz`; returns `0` = success, anything else a code from the [`COSMOS_FRAME_OK`] family
/// (typically: the two bodies have different roots -> `DIFFERENT_ROOT`; either has no frame -> `UNKNOWN_FRAME`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_separation_between_bodies(
    world: *const CosmosWorld,
    body_a: u64,
    body_b: u64,
    out_xyz: *mut f64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let Some(out) =
            (unsafe { out_xyz.as_mut() }).map(|s| unsafe { std::slice::from_raw_parts_mut(s, 3) })
        else {
            set_error(ERR_NULL_POINTER, "out_xyz is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let Some(result) = w
            .frames()
            .separation(unpack_handle(body_a), unpack_handle(body_b))
        else {
            set_error(ERR_NOT_FOUND, "both bodies must be frame-scoped");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        match result {
            Ok(offset) => {
                let (x, y, z) = offset.xyz();
                out[0] = x;
                out[1] = y;
                out[2] = z;
                COSMOS_FRAME_OK
            }
            Err(e) => frame_error_code(e),
        }
    })
}

// ---------------------------------------------------------------------------
// Frame-state export / replay ( v3 recording,  replayer)
// ---------------------------------------------------------------------------

/// Slots per scope entry (12). For the host to size its buffers.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_scope_slots() -> u32 {
    ffi_guard(0, || crate::frame_replay::SCOPE_SLOTS as u32)
}

/// Slots per attach entry (8).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_attach_slots() -> u32 {
    ffi_guard(0, || crate::frame_replay::ATTACH_SLOTS as u32)
}

/// Export the current frame-scope state as the **two slot runs of a v3 recording**, written into the caller's buffers.
///
/// Pass `(null, 0, null, 0)` first to query the capacity: the high 16 bits of the return value are the scope **entry count** and
/// the low 16 bits the attach **entry count** (in cosmic scenes both are single digits to tens, so 16 bits suffice). Then allocate by
/// `entry count × cosmos_frame_scope_slots()` / `× cosmos_frame_attach_slots()`.
///
/// Only one of the two runs may be exported (pass `n` for the other pointer to say "not wanted").
///
/// These two runs are exactly the argument shape of `debug_recording_push_frame_scope` /
/// `debug_recording_push_frame_attach`, so the caller needs no conversion of its own.
/// For the layout see .
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_export_frame_slots(
    world: *const CosmosWorld,
    out_scopes: *mut f64,
    out_scope_items: u32,
    out_attaches: *mut f64,
    out_attach_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::{ATTACH_SLOTS, SCOPE_SLOTS};
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let (scopes, attaches, _domains) = w.encode_frame_recording();
        let want_scopes = out_scopes.is_null();
        let want_attaches = out_attaches.is_null();
        if want_scopes && want_attaches {
            // Count query: the low 16 bits are the scope count, the high 16 bits the attach count.
            // The domain count uses the separate `cosmos_world_export_frame_domains` entrance - this entrance is an **already published**
            // ABI, and neither the return encoding nor the parameter list may change (a hard rule in AGENTS.md).
            let s = (scopes.len() as u32) & 0xFFFF;
            let a = (attaches.len() as u32) & 0xFFFF;
            return (s << 16) | a;
        }
        if !want_scopes {
            if (out_scope_items as usize) < scopes.len() {
                set_error(ERR_CAPACITY, "scope buffer too small");
                return COSMOS_FRAME_UNKNOWN_FRAME;
            }
            let n = scopes.len() * SCOPE_SLOTS;
            let out = unsafe { std::slice::from_raw_parts_mut(out_scopes, n) };
            for (i, s) in scopes.iter().enumerate() {
                out[i * SCOPE_SLOTS..(i + 1) * SCOPE_SLOTS].copy_from_slice(s);
            }
        }
        if !want_attaches {
            if (out_attach_items as usize) < attaches.len() {
                set_error(ERR_CAPACITY, "attach buffer too small");
                return COSMOS_FRAME_UNKNOWN_FRAME;
            }
            let n = attaches.len() * ATTACH_SLOTS;
            let out = unsafe { std::slice::from_raw_parts_mut(out_attaches, n) };
            for (i, a) in attaches.iter().enumerate() {
                out[i * ATTACH_SLOTS..(i + 1) * ATTACH_SLOTS].copy_from_slice(a);
            }
        }
        COSMOS_FRAME_OK
    })
}

/// Export the **domain section** of the current frame scope (v5, ).
///
/// A separate entrance rather than an extra parameter on [`cosmos_world_export_frame_slots`]: that entrance
/// is an **already published** ABI (both the parameter list and the return encoding are compiled into host binaries), so adding a parameter breaks it.
///
/// - `out_domains == null` -> query only, returning the **number of domain entries**;
/// - otherwise returns `0` = success, `COSMOS_FRAME_UNKNOWN_FRAME` = the buffer is too small.
///
/// Each entry takes `cosmos_frame_domain_slots()` f64 slots, in the same shape as
/// the arguments of `debug_recording_push_frame_domain`. **Not exporting the domain section means the recorded frames
/// lose their domain membership**, while the dynamics stay bit-identical - and that omission turns no numeric test red.
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_export_frame_domains(
    world: *const CosmosWorld,
    out_domains: *mut f64,
    out_domain_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::DOMAIN_SLOTS;
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let (_, _, domains) = w.encode_frame_recording();
        if out_domains.is_null() {
            return domains.len() as u32;
        }
        if (out_domain_items as usize) < domains.len() {
            set_error(ERR_CAPACITY, "domain buffer too small");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        }
        let n = domains.len() * DOMAIN_SLOTS;
        let out = unsafe { std::slice::from_raw_parts_mut(out_domains, n) };
        for (i, d) in domains.iter().enumerate() {
            out[i * DOMAIN_SLOTS..(i + 1) * DOMAIN_SLOTS].copy_from_slice(d);
        }
        COSMOS_FRAME_OK
    })
}

/// How many f64 slots one domain entry takes (the ABI form of `DOMAIN_SLOTS`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_domain_slots() -> u32 {
    ffi_guard(0, || crate::frame_replay::DOMAIN_SLOTS as u32)
}

/// **Restore** the frame scope from the two slot runs of a v3 recording (load and keep running).
///
/// The shape of `scopes` / `attaches` matches the output of [`cosmos_world_export_frame_slots`] and
/// the arguments of `debug_recording_push_frame_*` exactly - recording it and feeding it back needs no conversion.
///
/// The semantics are "set the state to the recorded values": existing frames are overwritten (orientation and angular velocity included), missing frames are
/// created from the topology, and in-frame bodies are found by `packed_handle`. So the caller has to run the same scene construction first to get
/// the same handles, and then call this entrance.
///
/// Returns `0` = success; anything else is a `COSMOS_FRAME_*` code.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_restore_frame_slots(
    world: *mut CosmosWorld,
    scopes: *const f64,
    scope_items: u32,
    attaches: *const f64,
    attach_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::{ATTACH_SLOTS, ReplayError, SCOPE_SLOTS};
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let scope_slots: &[f64] = if scope_items == 0 {
            &[]
        } else if scopes.is_null() {
            set_error(ERR_NULL_POINTER, "scopes is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        } else {
            unsafe { std::slice::from_raw_parts(scopes, scope_items as usize * SCOPE_SLOTS) }
        };
        let attach_slots: &[f64] = if attach_items == 0 {
            &[]
        } else if attaches.is_null() {
            set_error(ERR_NULL_POINTER, "attaches is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        } else {
            unsafe { std::slice::from_raw_parts(attaches, attach_items as usize * ATTACH_SLOTS) }
        };

        match crate::frame_replay::restore_from_slots(w, scope_slots, attach_slots) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(ReplayError::FrameGraph(e)) => frame_error_code(e),
            Err(_) => {
                set_error(ERR_INVALID_ARGUMENT, "frame slots are corrupt");
                COSMOS_FRAME_NON_FINITE
            }
        }
    })
}

/// **The full path**: decode a whole recording blob and apply it to this world (domain section and cross-frame re-parents included).
///
/// Why this is needed: cosmos_world_restore_frame_slots only takes the scope/attach runs (that is
/// the published ABI shape), and the domain run has to be patched in with cosmos_world_restore_frame_domains.
/// And **the only path that gets all the information in one go** is `frame_replay::decode_recording` - it parses
/// the frame header, the magic and each frame's four sections (event/scope/attach/domain). It used to have **no C ABI exit at all**,
/// so an external host had to take the shortcut, and the most natural usage, "record it and feed it straight back", meant stitching three calls together.
///
/// `blob` is the f64 slots exported by a recording (the output of debug_recording_export). `blob_items` is
/// the **slot count**, not a byte count.
///
/// Returns `0` = success; COSMOS_FRAME_NON_FINITE = the blob is corrupt;
/// COSMOS_FRAME_UNKNOWN_FRAME = the topology does not connect (a parent frame does not exist, etc.).
///
/// The semantics are "apply frame by frame in recording order": when the same frame id appears in a later recording, the later one wins -
/// consistent with `restore_frame`'s "set to the recorded values".
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_restore_recording(
    world: *mut CosmosWorld,
    blob: *const f64,
    blob_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::ReplayError;
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        if blob.is_null() {
            set_error(ERR_NULL_POINTER, "blob is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        }
        // SAFETY: the caller guarantees `blob` points at `blob_items` f64s.
        let slots: &[f64] = unsafe { std::slice::from_raw_parts(blob, blob_items as usize) };
        let recordings = match crate::frame_replay::decode_recording(slots) {
            Ok(r) => r,
            Err(ReplayError::FrameGraph(e)) => return frame_error_code(e),
            Err(_) => {
                set_error(ERR_INVALID_ARGUMENT, "recording blob is corrupt");
                return COSMOS_FRAME_NON_FINITE;
            }
        };
        for rec in &recordings {
            if let Err(e) = crate::frame_replay::restore_frame(w, rec) {
                return match e {
                    ReplayError::FrameGraph(fe) => frame_error_code(fe),
                    _ => {
                        set_error(ERR_INVALID_ARGUMENT, "recording blob is corrupt");
                        COSMOS_FRAME_NON_FINITE
                    }
                };
            }
        }
        COSMOS_FRAME_OK
    })
}

/// How many frames a recording blob holds (for allocation and validation; `0` = the blob is too short or corrupt).
///
/// Used together with [cosmos_world_restore_recording]: the host asks for the frame count first and then decides whether it is worth
/// taking the full path (with many frames it is slower than the raw-slot path, because it parses four sections per frame).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_recording_frame_count(blob: *const f64, blob_items: u32) -> u32 {
    ffi_guard(0, || {
        if blob.is_null() || blob_items < 2 {
            return 0;
        }
        // SAFETY: the caller guarantees `blob` points at `blob_items` f64s.
        let slots: &[f64] = unsafe { std::slice::from_raw_parts(blob, blob_items as usize) };
        match crate::frame_replay::decode_recording(slots) {
            Ok(r) => r.len() as u32,
            Err(_) => 0,
        }
    })
}

/// Restore frames' domain membership from a **raw domain run** (v5,  §7).
///
/// Why no extra parameter on `cosmos_world_restore_frame_slots`: that entrance is an **already published**
/// ABI and adding a parameter breaks it. The domain run gets this separate entrance.
///
/// **Not calling it raises no error** - the replayed world simply loses `Frame::domain()` while the dynamics stay bit-identical.
/// A real recording through `decode_recording` carries the domain table; a host doing "record it and feed it straight back" must add it
/// explicitly.
///
/// `domain_items` is the **entry count** (not the slot count), with `cosmos_frame_domain_slots()` slots per entry.
/// Returns `0` = success; `COSMOS_FRAME_NON_FINITE` = a corrupt slot (a non-integer half, etc.).
///
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_restore_frame_domains(
    world: *mut CosmosWorld,
    domains: *const f64,
    domain_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::{DOMAIN_SLOTS, ReplayError};
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let domain_slots: &[f64] = if domain_items == 0 {
            &[]
        } else if domains.is_null() {
            set_error(ERR_NULL_POINTER, "domains is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        } else {
            unsafe { std::slice::from_raw_parts(domains, domain_items as usize * DOMAIN_SLOTS) }
        };
        match crate::frame_replay::restore_domains_from_slots(w, domain_slots) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(ReplayError::FrameGraph(e)) => frame_error_code(e),
            Err(_) => {
                set_error(ERR_INVALID_ARGUMENT, "domain slots are corrupt");
                COSMOS_FRAME_NON_FINITE
            }
        }
    })
}
// ---------------------------------------------------------------------------
// Built-in celestial catalogues: nearby stars and exoplanets
// ---------------------------------------------------------------------------

/// Build other star systems inside the Milky Way from the built-in star catalogue (`Star` frames plus their own `Sector` frames).
///
/// `galaxy`: the Milky Way frame. Passing `0` means **there is none** and this entrance builds a
/// `Universe -> Domain -> Galaxy` skeleton itself; a non-zero value is reused (usually the solar system's, to avoid
/// two Milky Ways).
///
/// Returns the number of `Star` frames created successfully (a failure returns `ERR_*`). `0` could also mean "the catalogue is empty" -
/// that is a compile-time constant, so it cannot happen in practice.
///
/// # Why a count instead of an output array
///
/// Frame ids can be enumerated afterwards with [`cosmos_frame_child_count`] / [`cosmos_frame_child_at`],
/// or looked up by name ([`cosmos_frame_by_name`]). Giving every entrance an output pointer would bloat the ABI
/// surface, while the only thing actually needed, "how many were built", is satisfied by one count.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_build_nearby_stars(world: *mut CosmosWorld, galaxy: u64) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        // FFI frame handles are **1-based** (0 = none) while the frame graph is 0-based internally:
        // the same convention as `frame.saturating_sub(1)` in `cosmos_frame_set_name`.
        let galaxy = if galaxy == 0 {
            None
        } else {
            Some(crate::frames::FrameId::from_index(
                u32::try_from(galaxy - 1).unwrap_or(u32::MAX),
            ))
        };
        match crate::galaxy::build_nearby_stars(w, galaxy) {
            Ok(frames) => u32::try_from(frames.stars.len()).unwrap_or(u32::MAX),
            Err(e) => {
                set_error(COSMOS_FRAME_WORLD_INCOMPATIBLE, &format!("{e:?}"));
                COSMOS_FRAME_WORLD_INCOMPATIBLE
            }
        }
    })
}

/// Register the catalogue's stars as gravity sources. `n` = register only the nearest `n`; passing `0` means **all**.
///
/// Returns how many were registered. Note this requires [`cosmos_world_build_nearby_stars`] to have been called first
/// - sources without a frame are skipped.
///
/// `n` exists because **the number of gravity sources directly sets the per-step cost**: 29 stars would make a "one ship only"
/// scene evaluate dozens of gravities per step, while most scenes only care about the nearest one.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_register_stellar_gravity(world: *mut CosmosWorld, n: u32) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        // The star frames in the frame tree are the ones already built. Look them up by name so that the host need not store handles.
        let names: Vec<&'static str> = mps_formula::galaxy_data::NEARBY_STARS
            .iter()
            .map(|s| s.name)
            .collect();
        let mut frames = crate::galaxy::StellarFrames {
            galaxy: crate::frames::FrameId::from_index(0),
            sectors: std::collections::BTreeMap::new(),
            stars: Vec::new(),
        };
        for name in names {
            if let Some(f) = w.frames().graph().frame_by_name(name) {
                frames.stars.push((name, f));
            }
        }
        let take = if n == 0 {
            frames.stars.len()
        } else {
            n as usize
        };
        let count = if take >= frames.stars.len() {
            crate::galaxy::register_stellar_gravity(w, &frames)
        } else {
            crate::galaxy::register_nearest_stellar_gravity(w, &frames, take)
        };
        u32::try_from(count).unwrap_or(u32::MAX)
    })
}

/// Build `Planet` frames from the built-in exoplanet data (each under its host star's frame).
///
/// Returns the number of `Planet` frames created successfully. A planet whose host star frame does not exist is skipped - so
/// [`cosmos_world_build_nearby_stars`].
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_build_exoplanets(world: *mut CosmosWorld) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        // Rebuild the star frame table (a name lookup as above).
        let mut frames = crate::galaxy::StellarFrames {
            galaxy: crate::frames::FrameId::from_index(0),
            sectors: std::collections::BTreeMap::new(),
            stars: Vec::new(),
        };
        for s in mps_formula::galaxy_data::NEARBY_STARS {
            if let Some(f) = w.frames().graph().frame_by_name(s.name) {
                frames.stars.push((s.name, f));
            }
        }
        let exo = crate::exoplanets::build_exoplanet_systems(w, &frames);
        u32::try_from(exo.planets.len()).unwrap_or(u32::MAX)
    })
}

/// Register exoplanets as gravity sources (those with an unknown `mass_earth` are skipped). Returns how many were registered.
///
/// Requires [`cosmos_world_build_exoplanets`] to have been called first.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_register_exoplanet_gravity(world: *mut CosmosWorld) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let mut frames = crate::exoplanets::ExoplanetFrames {
            planets: Vec::new(),
            per_host: std::collections::BTreeMap::new(),
        };
        for p in mps_formula::exoplanets::EXOPLANETS {
            if let Some(f) = w.frames().graph().frame_by_name(p.name) {
                frames.planets.push((p.name, f));
            }
        }
        let count = crate::exoplanets::register_exoplanet_gravity(w, &frames);
        u32::try_from(count).unwrap_or(u32::MAX)
    })
}

/// The centre-of-mass position of a celestial gravity source in the **root frame**. Returns `1` = success, `0` = failure.
///
/// Why it is needed: the meaning of [`CelestialSource::position`] depends on `frame` - declaring a frame
/// means **in-frame** coordinates. To get "where is this star in the root frame" one must convert through the frame graph, i.e. go through
/// this entrance. `index` is in `0..cosmos_world_celestial_count()`.
///
/// The position is written into `out` (3 `f64`s, `x y z`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_celestial_root_position(
    world: *const CosmosWorld,
    index: u32,
    out: *mut f64,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        if out.is_null() {
            set_error(ERR_NULL_POINTER, "out is null");
            return ERR_NULL_POINTER;
        }
        let Some(p) = w.celestial_root_position(index as usize) else {
            set_error(
                COSMOS_FRAME_WORLD_INCOMPATIBLE,
                "celestial index or frame invalid",
            );
            return COSMOS_FRAME_WORLD_INCOMPATIBLE;
        };
        unsafe {
            *out = p.x;
            *out.add(1) = p.y;
            *out.add(2) = p.z;
        }
        0
    })
}
/// Look a frame up **by name**, returning its frame id (`>= 1`); `0` = not found.
///
/// The name is the natural key between the host and the data layer: the built-in star catalogue uses star names, exoplanets use planet names and star systems use
/// a sector index. With it the `build_*` entrances need no handle arrays and the host need not walk the frame tree itself.
///
/// Duplicate names return the **first** match; use iteration for all of them. A null `name` or `name_len == 0` returns `0`
/// (an empty name is not a key - an empty string and null mean the same in `cosmos_frame_set_name`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_by_name(
    world: *const CosmosWorld,
    name: *const u8,
    name_len: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if name.is_null() || name_len == 0 {
            return 0;
        }
        if name_len > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "name is too long");
            return 0;
        }
        // SAFETY: the caller guarantees `name` has `name_len` readable bytes.
        let bytes = unsafe { std::slice::from_raw_parts(name, name_len as usize) };
        let Ok(text) = std::str::from_utf8(bytes) else {
            set_error(ERR_INVALID_ARGUMENT, "name must be valid UTF-8");
            return 0;
        };
        match w.frames().graph().frame_by_name(text) {
            Some(id) => id.index().saturating_add(1),
            None => 0,
        }
    })
}

/// The number of celestial gravity sources (`0..count` is the valid `index` range of the most recent
/// `cosmos_world_celestial_root_position`).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_celestial_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        u32::try_from(w.celestials().len()).unwrap_or(u32::MAX)
    })
}

// ---------------------------------------------------------------------------------------
// Belts and comets, and star systems (additive: new names only).
//
// These five functions expose `crate::belt` and `crate::star_system` to C. They follow the
// same rules as everything else in this file: `ffi_guard` around every body, a `u32` status
// where **0 is success** (the frame builders return a handle instead, so their 0 means
// "invalid"), and no existing name or parameter touched.
// ---------------------------------------------------------------------------------------

/// A belt described by an orbit family, mirroring [`crate::belt::BeltSpec`].
///
/// Every range is inclusive and must be ordered; `count` is the nominal population (never
/// iterated) and `seed` is what makes two otherwise identical belts differ. A save file only
/// has to keep these numbers - every body is derived from them.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CosmosBeltSpec {
    /// The frame the belt lives in (a handle from `cosmos_frame_add_*`).
    pub parent: u32,
    /// Gravitational parameter of the central body [m^3/s^2].
    pub mu: f64,
    /// Inclusive semi-major axis range [m].
    pub semi_major_axis_min: f64,
    /// Inclusive semi-major axis range [m].
    pub semi_major_axis_max: f64,
    /// Inclusive eccentricity range (`max < 1`).
    pub eccentricity_min: f64,
    /// Inclusive eccentricity range (`max < 1`).
    pub eccentricity_max: f64,
    /// Inclusive inclination range [rad].
    pub inclination_min: f64,
    /// Inclusive inclination range [rad].
    pub inclination_max: f64,
    /// Inclusive true-anomaly range [rad].
    pub phase_min: f64,
    /// Inclusive true-anomaly range [rad].
    pub phase_max: f64,
    /// Inclusive body radius range [m].
    pub radius_min: f64,
    /// Inclusive body radius range [m].
    pub radius_max: f64,
    /// Nominal population (used to scale sampling, never to iterate).
    pub count: u64,
    /// Deterministic seed: the only thing that distinguishes two otherwise identical belts.
    pub seed: u64,
}

/// One derived belt body, in the belt's parent frame.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CosmosBeltParticle {
    /// The frame the coordinate is expressed in (the belt's parent).
    pub frame: u32,
    /// Position [m].
    pub x: f64,
    /// Position [m].
    pub y: f64,
    /// Position [m].
    pub z: f64,
    /// Body radius [m].
    pub radius_m: f64,
}

/// One star of a multiple system, mirroring [`crate::star_system::StarSpec`].
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CosmosStarSpec {
    /// Mass [kg].
    pub mass_kg: f64,
    /// Semi-major axis of this star's orbit around the barycentre [m].
    pub semi_major_axis_m: f64,
    /// Eccentricity (`0 <= e < 1`).
    pub eccentricity: f64,
    /// Inclination [rad].
    pub inclination_rad: f64,
    /// Longitude of the ascending node [rad].
    pub raan_rad: f64,
    /// Argument of periapsis [rad].
    pub argument_of_periapsis_rad: f64,
    /// True anomaly at the epoch [rad].
    pub phase_rad: f64,
}

/// Where one star sits, in the stellar-system frame ([m]).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CosmosStarAnchor {
    /// Offset from the barycentre [m].
    pub x: f64,
    /// Offset from the barycentre [m].
    pub y: f64,
    /// Offset from the barycentre [m].
    pub z: f64,
}

/// The description is not usable: a non-positive `mu`, an inverted range, `count == 0` or an
/// eccentricity of 1 or more.
pub const COSMOS_SPEC_INVALID: u32 = 1020;
/// The output buffer was smaller than the result; the first `capacity` entries were written
/// and `written` says how many fit.
pub const COSMOS_SPEC_TRUNCATED: u32 = 1021;
/// The query frame is not the belt's parent frame: coordinates in different frames are not
/// the same kind of value, so this is an error rather than an empty list.
pub const COSMOS_SPEC_FOREIGN_FRAME: u32 = 1022;

/// Builds a [`crate::belt::BeltSpec`] from the C description.
fn belt_spec_from_c(
    spec: &CosmosBeltSpec,
) -> Result<crate::belt::BeltSpec, crate::belt::BeltError> {
    crate::belt::BeltSpec::new(
        frame_arg(spec.parent),
        spec.mu,
        (spec.semi_major_axis_min, spec.semi_major_axis_max),
        (spec.eccentricity_min, spec.eccentricity_max),
        (spec.inclination_min, spec.inclination_max),
        (spec.phase_min, spec.phase_max),
        (spec.radius_min, spec.radius_max),
        spec.count,
        spec.seed,
    )
}

/// Maps a belt error onto the status codes above.
fn belt_error_code(error: crate::belt::BeltError) -> u32 {
    match error {
        crate::belt::BeltError::InvalidMu
        | crate::belt::BeltError::InvalidRange
        | crate::belt::BeltError::EmptyBelt => COSMOS_SPEC_INVALID,
        crate::belt::BeltError::ForeignFrame => COSMOS_SPEC_FOREIGN_FRAME,
    }
}

/// Maps a star-system error onto the status codes above (frame failures reuse the frame codes).
fn star_system_error_code(error: crate::star_system::StarSystemError) -> u32 {
    use crate::star_system::StarSystemError;
    match error {
        StarSystemError::NoStars | StarSystemError::InvalidStar => COSMOS_SPEC_INVALID,
        StarSystemError::InvalidEccentricity => COSMOS_SPEC_INVALID,
        StarSystemError::InvalidOrbit => COSMOS_SPEC_INVALID,
        StarSystemError::Frame(e) => frame_error_code(e),
    }
}

/// Validates a belt description without creating anything. Returns 0 when it is usable, or
/// [`COSMOS_SPEC_INVALID`].
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_belt_validate(spec: *const CosmosBeltSpec) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(spec) = (unsafe { spec.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "belt spec is null");
            return ERR_NULL_POINTER;
        };
        match belt_spec_from_c(spec) {
            Ok(_) => ERR_OK,
            Err(e) => {
                set_error(COSMOS_SPEC_INVALID, "belt description is not usable");
                belt_error_code(e)
            }
        }
    })
}

/// Derives the `index`-th body of a belt. The same index always yields the same body.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_belt_particle(
    spec: *const CosmosBeltSpec,
    index: u64,
    out: *mut CosmosBeltParticle,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(spec) = (unsafe { spec.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "belt spec is null");
            return ERR_NULL_POINTER;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "output pointer is null");
            return ERR_NULL_POINTER;
        };
        let Ok(belt) = belt_spec_from_c(spec) else {
            set_error(COSMOS_SPEC_INVALID, "belt description is not usable");
            return COSMOS_SPEC_INVALID;
        };
        let particle = belt.particle(index);
        let (x, y, z) = particle.anchored.local().xyz();
        *out = CosmosBeltParticle {
            frame: particle.anchored.frame().index() + 1,
            x,
            y,
            z,
            radius_m: particle.radius_m,
        };
        ERR_OK
    })
}

/// Deterministic near-field sample: draws `budget` candidates and keeps those inside `radius_m`
/// of `(x, y, z)` **expressed in `frame`**, which must be the belt's parent.
///
/// This is a sample, not an enumeration: the cost is `budget`, not the population. Writes at
/// most `capacity` entries and stores how many were written in `written`; returns
/// [`COSMOS_SPEC_TRUNCATED`] when there were more hits than `capacity`.
///
/// `budget` is clamped to [`crate::belt::MPS_COSMOS_MAX_NEAR_BUDGET`] (65536) and to the belt's population
/// before anything is derived, and every index is drawn at most once per call: a `u32::MAX`
/// budget is a bounded amount of work, not a hang, and the returned entries are distinct bodies.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_belt_particles_near(
    spec: *const CosmosBeltSpec,
    frame: u32,
    x: f64,
    y: f64,
    z: f64,
    radius_m: f64,
    budget: u32,
    out: *mut CosmosBeltParticle,
    capacity: u32,
    written: *mut u32,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(spec) = (unsafe { spec.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "belt spec is null");
            return ERR_NULL_POINTER;
        };
        let Some(written) = (unsafe { written.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "written pointer is null");
            return ERR_NULL_POINTER;
        };
        *written = 0;
        let Ok(belt) = belt_spec_from_c(spec) else {
            set_error(COSMOS_SPEC_INVALID, "belt description is not usable");
            return COSMOS_SPEC_INVALID;
        };
        let at = Anchored::new(frame_arg(frame), Position::new(x, y, z));
        let hits = match belt.particles_near(at, radius_m, budget as usize) {
            Ok(hits) => hits,
            Err(e) => {
                set_error(
                    COSMOS_SPEC_FOREIGN_FRAME,
                    "query frame is not the belt's parent",
                );
                return belt_error_code(e);
            }
        };
        let capacity = capacity as usize;
        if capacity > 0 && out.is_null() {
            set_error(
                ERR_NULL_POINTER,
                "output buffer is null but capacity is not zero",
            );
            return ERR_NULL_POINTER;
        }
        let mut truncated = false;
        for (slot, particle) in hits.iter().take(capacity).enumerate() {
            let (px, py, pz) = particle.anchored.local().xyz();
            // SAFETY: `capacity` entries were checked to be writable by the caller.
            unsafe {
                out.add(slot).write(CosmosBeltParticle {
                    frame: particle.anchored.frame().index() + 1,
                    x: px,
                    y: py,
                    z: pz,
                    radius_m: particle.radius_m,
                });
            }
        }
        *written = hits.len().min(capacity) as u32;
        if hits.len() > capacity {
            truncated = true;
        }
        if truncated {
            set_error(
                COSMOS_SPEC_TRUNCATED,
                "output buffer too small for every hit",
            );
            COSMOS_SPEC_TRUNCATED
        } else {
            ERR_OK
        }
    })
}

/// Builds a barycentre and a stellar-system frame from `count` stars under `parent`.
///
/// Writes the two frame handles to `out_barycenter` / `out_system` and returns 0. The system
/// frame's origin is the barycentre, so a P-type planet attaches there with a zero origin.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_star_system_build(
    world: *mut CosmosWorld,
    parent: u32,
    mu: f64,
    stars: *const CosmosStarSpec,
    count: u32,
    out_barycenter: *mut u32,
    out_system: *mut u32,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let (Some(out_barycenter), Some(out_system)) =
            (unsafe { out_barycenter.as_mut() }, unsafe {
                out_system.as_mut()
            })
        else {
            set_error(ERR_NULL_POINTER, "output pointer is null");
            return ERR_NULL_POINTER;
        };
        if count == 0 {
            set_error(COSMOS_SPEC_INVALID, "a star system needs at least one star");
            return COSMOS_SPEC_INVALID;
        }
        if stars.is_null() {
            set_error(ERR_NULL_POINTER, "star array is null");
            return ERR_NULL_POINTER;
        };
        let specs: Vec<crate::star_system::StarSpec> = (0..count as usize)
            .map(|i| {
                // SAFETY: the caller guarantees `count` valid entries.
                let star = unsafe { &*stars.add(i) };
                crate::star_system::StarSpec {
                    mass_kg: star.mass_kg,
                    semi_major_axis_m: star.semi_major_axis_m,
                    eccentricity: star.eccentricity,
                    inclination_rad: star.inclination_rad,
                    raan_rad: star.raan_rad,
                    argument_of_periapsis_rad: star.argument_of_periapsis_rad,
                    phase_rad: star.phase_rad,
                }
            })
            .collect();
        match crate::star_system::StarSystem::build(
            w.frames_mut().graph_mut(),
            frame_arg(parent),
            mu,
            &specs,
        ) {
            Ok(system) => {
                *out_barycenter = system.barycenter().index() + 1;
                *out_system = system.system().index() + 1;
                ERR_OK
            }
            Err(e) => {
                set_error(COSMOS_SPEC_INVALID, "star system rejected");
                star_system_error_code(e)
            }
        }
    })
}

/// Where star `index` of that description sits **relative to the barycentre**, which is the
/// origin to pass to [`cosmos_star_system_attach_planet`] for an S-type planet.
///
/// A pure computation from the same description the build used, so the host does not have to
/// reproduce the mass weighting (or get it wrong) to place a planet on a star.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_star_system_star_position(
    mu: f64,
    stars: *const CosmosStarSpec,
    count: u32,
    index: u32,
    out: *mut CosmosStarAnchor,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "output pointer is null");
            return ERR_NULL_POINTER;
        };
        if count == 0 || index >= count {
            set_error(COSMOS_SPEC_INVALID, "star index out of range");
            return COSMOS_SPEC_INVALID;
        }
        if stars.is_null() {
            set_error(ERR_NULL_POINTER, "star array is null");
            return ERR_NULL_POINTER;
        };
        let specs: Vec<crate::star_system::StarSpec> = (0..count as usize)
            .map(|i| {
                // SAFETY: the caller guarantees `count` valid entries.
                let star = unsafe { &*stars.add(i) };
                crate::star_system::StarSpec {
                    mass_kg: star.mass_kg,
                    semi_major_axis_m: star.semi_major_axis_m,
                    eccentricity: star.eccentricity,
                    inclination_rad: star.inclination_rad,
                    raan_rad: star.raan_rad,
                    argument_of_periapsis_rad: star.argument_of_periapsis_rad,
                    phase_rad: star.phase_rad,
                }
            })
            .collect();
        match crate::star_system::star_offsets(mu, &specs) {
            Ok(offsets) => {
                let (x, y, z) = offsets[index as usize].xyz();
                *out = CosmosStarAnchor { x, y, z };
                ERR_OK
            }
            Err(e) => {
                set_error(COSMOS_SPEC_INVALID, "star description rejected");
                star_system_error_code(e)
            }
        }
    })
}

/// Creates a planet frame under the stellar-system frame `system`, with its origin at
/// `(x, y, z)` in that frame.
///
/// Pass the zero vector for a P-type planet (orbits the barycentre) or the value from
/// [`cosmos_star_system_star_position`] for an S-type one (orbits that star). Writes the new
/// frame handle to `out_planet` and returns 0.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_star_system_attach_planet(
    world: *mut CosmosWorld,
    system: u32,
    x: f64,
    y: f64,
    z: f64,
    out_planet: *mut u32,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let Some(out_planet) = (unsafe { out_planet.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "output pointer is null");
            return ERR_NULL_POINTER;
        };
        match crate::star_system::attach_planet_at(
            w.frames_mut().graph_mut(),
            frame_arg(system),
            Offset::new(x, y, z),
        ) {
            Ok(id) => {
                *out_planet = id.index() + 1;
                ERR_OK
            }
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "planet attach rejected");
                star_system_error_code(e)
            }
        }
    })
}

/// Attaches an **exact anchor** to a frame, in the self-describing encoding of
/// [`crate::storage::StoredCoord`].
///
/// The anchor is archive-only state: the frame's f64 origin stays authoritative for every
/// computation and for physics, and this value exists so a save file can keep a galaxy
/// catalogue position that f64 cannot hold. Pass the bytes produced by the same encoding the
/// archive uses (tag byte + payload); the length must be exact.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_set_exact_anchor(
    world: *mut CosmosWorld,
    frame: u32,
    bytes: *const u8,
    len: u32,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        if len == 0 {
            set_error(ERR_INVALID_ARGUMENT, "anchor has no bytes");
            return ERR_INVALID_ARGUMENT;
        }
        let Some(raw) = (unsafe { bytes.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "anchor bytes are null");
            return ERR_NULL_POINTER;
        };
        // SAFETY: the caller guarantees `len` readable bytes at `raw`.
        let slice = unsafe { std::slice::from_raw_parts(raw, len as usize) };
        let Ok(anchor) = crate::storage::StoredCoord::decode(slice) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "anchor is not a well-formed coordinate",
            );
            return ERR_INVALID_ARGUMENT;
        };
        match w
            .frames_mut()
            .graph_mut()
            .set_archive_anchor(frame_arg(frame), anchor)
        {
            Ok(()) => ERR_OK,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame does not exist");
                frame_error_code(e)
            }
        }
    })
}

/// Writes the exact anchor attached to `frame`, in the same encoding
/// [`cosmos_frame_set_exact_anchor`] takes. Returns the number of bytes written in `written`,
/// or 0 in `written` when the frame has no anchor (which is not an error).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_exact_anchor_out(
    world: *const CosmosWorld,
    frame: u32,
    out: *mut u8,
    capacity: u32,
    written: *mut u32,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let Some(written) = (unsafe { written.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "written pointer is null");
            return ERR_NULL_POINTER;
        };
        *written = 0;
        let Some(anchor) = w.frames().graph().archive_anchor(frame_arg(frame)) else {
            return ERR_OK;
        };
        let mut encoded = Vec::new();
        anchor.encode(&mut encoded);
        if capacity as usize > 0 && out.is_null() {
            set_error(
                ERR_NULL_POINTER,
                "output buffer is null but capacity is not zero",
            );
            return ERR_NULL_POINTER;
        }
        if encoded.len() > capacity as usize {
            set_error(
                COSMOS_SPEC_TRUNCATED,
                "output buffer too small for the anchor",
            );
            return COSMOS_SPEC_TRUNCATED;
        }
        // SAFETY: `capacity` bytes were promised writable by the caller and `encoded` fits.
        unsafe { std::ptr::copy_nonoverlapping(encoded.as_ptr(), out, encoded.len()) };
        *written = encoded.len() as u32;
        ERR_OK
    })
}

// ---------------------------------------------------------------------------------------
// Declared body classes (v7). Additive: two functions and a flat tag encoding, no new struct.
//
// The tag is the same one the archive writes (`BodyClass::tag`), so a host that reads a save
// file and one that talks to this ABI describe a body the same way:
//
//   0 star          frame = system
//   1 planet        frame = system, star not used (orbits the barycentre)
//   2 planet        frame = system, star = which star (orbits that one)
//   3 satellite     frame = the body it orbits
//   4 comet         frame = system
//   5 asteroid      frame = system
// ---------------------------------------------------------------------------------------

/// Declares what a body is. The declaration is independent of its frame and is **not** rejected
/// when the frame disagrees (see `crate::body_role`); use the returned status only for a body
/// that does not exist.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_set_class(
    world: *mut CosmosWorld,
    body: u64,
    tag: u32,
    frame: u32,
    star: i32,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        use crate::body_role::BodyClass;
        use crate::star_system::PlanetClass;
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let frame = frame_arg(frame);
        let class = match tag {
            0 => BodyClass::Star { system: frame },
            1 => BodyClass::Planet {
                system: frame,
                class: PlanetClass::Barycenter,
            },
            2 => {
                let Ok(star) = usize::try_from(star) else {
                    set_error(ERR_INVALID_ARGUMENT, "star index must be >= 0 for tag 2");
                    return ERR_INVALID_ARGUMENT;
                };
                BodyClass::Planet {
                    system: frame,
                    class: PlanetClass::SingleStar { star },
                }
            }
            3 => BodyClass::Satellite { primary: frame },
            4 => BodyClass::Comet { system: frame },
            5 => BodyClass::Asteroid { system: frame },
            _ => {
                set_error(ERR_INVALID_ARGUMENT, "unknown body-class tag");
                return ERR_INVALID_ARGUMENT;
            }
        };
        match w.set_body_class(unpack_handle(body), class) {
            Ok(()) => ERR_OK,
            Err(e) => {
                set_error(ERR_NOT_FOUND, "body does not exist");
                frame_error_code(e)
            }
        }
    })
}

/// Reads back the declaration written by [`cosmos_body_set_class`]. Returns `1` when the body has
/// a class (and fills the outs), `0` when it has none, or a status code on failure.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_class_out(
    world: *const CosmosWorld,
    body: u64,
    out_tag: *mut u32,
    out_frame: *mut u32,
    out_star: *mut i32,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        use crate::body_role::BodyClass;
        use crate::star_system::PlanetClass;
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let (Some(out_tag), Some(out_frame), Some(out_star)) = (
            unsafe { out_tag.as_mut() },
            unsafe { out_frame.as_mut() },
            unsafe { out_star.as_mut() },
        ) else {
            set_error(ERR_NULL_POINTER, "an output pointer is null");
            return ERR_NULL_POINTER;
        };
        let Some(class) = w.body_class(unpack_handle(body)) else {
            return 0;
        };
        *out_tag = u32::from(class.tag());
        *out_frame = class.primary_frame().index() + 1;
        *out_star = match class {
            BodyClass::Planet {
                class: PlanetClass::SingleStar { star },
                ..
            } => i32::try_from(star).unwrap_or(i32::MAX),
            _ => -1,
        };
        // 1 = 	here is a class and the outs describe it; 0 is reserved for no class.
        1
    })
}

// ---------------------------------------------------------------------------------------
// Body removal and the flight layer (v5). Additive: new symbols and new structs only, no
// existing declaration, parameter or macro is touched.
//
// The two holes this section closes:
//
//   1. A host could insert a body but never take one out: every teardown entry point was
//      missing, so a body's arena slot, gravity, frame scope, radio reflector and per-body
//      tables had to be kept for the lifetime of the world.
//   2. The whole `crate::flight` layer (rotor force synthesis, one-step integration, the trim
//      solver) was reachable only from Rust, so a C host could not fly anything.
//
// The flight surface deliberately exports *only* what the Rust layer already computes:
// `total_forces_and_moments`, `simulate_one_step` and `Trimmer::trim`, wrapped in a per-body
// controller (`crate::flight::controller`). Nothing here invents a fuel model, an engine
// model or a control loop: this layer models a rotorcraft's aerodynamics and its 6-DOF
// response, not a rocket, so there is no propellant mass, no specific impulse and no
// delta-v budget to publish. `mps_formula::spaceflight` has the rocket equation, but it is
// the formula layer's exhaustive computation surface, not a stateful flight controller, and
// nothing in `crate::flight` consumes it.
// ---------------------------------------------------------------------------------------

/// One rotor's physical description, mirroring [`RotorParams`] field for field.
///
/// All quantities are SI: metres, radians, per-radian. A rotor that is degenerate
/// (`radius <= 0`, `n_blades == 0`, a non-finite angle, a non-positive lift slope or
/// chord) is rejected by the flight model itself; the numbers are handed through
/// unchanged rather than clamped, so the rejection stays visible.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CosmosRotorParams {
    /// Rotor radius [m].
    pub radius: f64,
    /// Number of blades.
    pub n_blades: u32,
    /// Blade chord [m].
    pub chord: f64,
    /// Flapping-hinge offset from the hub centre [m] (`0` for a teetering rotor).
    pub hinge_offset: f64,
    /// 2-D lift-curve slope `a0 = dC_L/dalpha` [1/rad] (`2*pi` for a thin flat plate).
    pub lift_slope: f64,
    /// Blade pitch at which the section produces no lift [rad].
    pub zero_lift_alpha: f64,
    /// Zero-lift profile drag coefficient `Cd0`.
    pub profile_cd0: f64,
    /// Induced-drag polar coefficient `k` in `Cd = Cd0 + k*C_L^2`.
    pub cd_k: f64,
}

/// Everything a flight controller needs that is not a per-step pilot input, mirroring
/// [`crate::flight::controller::FlightConfig`].
///
/// The atmosphere and gravity are the two **constant** models the crate ships
/// (`ConstantAtmosphere`, `ConstantGravity`): one air density, one gravity magnitude along
/// world `-z`. A height-dependent density table exists in `crate::perturbation`, but it is
/// keyed by a celestial body plus a solar-activity setting, i.e. scene configuration, and is
/// deliberately not part of a per-body controller.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CosmosFlightConfig {
    /// Main rotor.
    pub main_rotor: CosmosRotorParams,
    /// Tail rotor (anti-torque, thrust along body `+y` at the tail boom).
    pub tail_rotor: CosmosRotorParams,
    /// Main-rotor angular speed at full throttle [rad/s]; must be positive.
    pub rotor_omega: f64,
    /// Airframe equivalent flat-plate area `f = S*Cd` [m^2]; `0` neglects parasite drag.
    pub flat_plate_area: f64,
    /// Distance from the centre of gravity to the tail rotor [m]: the lever arm
    /// the anti-torque force is derived from. Must be finite and positive. The
    /// force is `main-rotor torque / tail_boom`, applied at the boom, so the
    /// moment it produces about the centre of gravity cancels the torque; the
    /// tail rotor's own radius is only its disc size and does not enter that
    /// derivation. Added in v6 (appended, so every earlier field offset is
    /// unchanged).
    pub tail_boom: f64,
    /// Timestep one step advances [s]; must be positive.
    pub dt: f64,
    /// Blade-element stations per rotor evaluation; must be at least 2 (a
    /// one-station sweep has no spanwise integral).
    pub stations: u32,
    /// Constant air density [kg/m^3]; must be finite and positive (the rotor model divides by it).
    pub air_density: f64,
    /// Constant gravity magnitude `g` [m/s^2], applied as `(0, 0, -g)`.
    pub gravity: f64,
}

/// The pilot inputs of a four-channel helicopter model, mirroring
/// [`crate::flight::FlightControls`].
///
/// All channels must be finite. `throttle` is clamped to `[0, 1]` by the model when it turns
/// into a rotor speed; the pitch channels are used as given (a negative collective is a legal
/// input, it just produces downward thrust).
///
/// `Default` is the all-zero set: no collective, no cyclic, no throttle.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct CosmosFlightControls {
    /// Main-rotor collective pitch [rad].
    pub collective: f64,
    /// Longitudinal cyclic pitch [rad] (nose up / down).
    pub cyclic_lon: f64,
    /// Lateral cyclic pitch [rad] (roll).
    pub cyclic_lat: f64,
    /// Tail-rotor collective [rad] (yaw / anti-torque).
    pub tail_collective: f64,
    /// Throttle `[0, 1]`; multiplies `rotor_omega`.
    pub throttle: f64,
}

/// One evaluation of the flight model, mirroring
/// [`crate::flight::controller::FlightReport`].
///
/// This is a snapshot, not a handle: it stays valid after the controller is disposed or the
/// body is removed. `acceleration` is `force / mass`, so a host does not have to re-read the
/// body's mass to interpret the force.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct CosmosFlightReport {
    /// Total force in the world frame [N]: rotors + airframe drag + gravity.
    pub force_x: f64,
    /// See [`CosmosFlightReport::force_x`].
    pub force_y: f64,
    /// See [`CosmosFlightReport::force_x`].
    pub force_z: f64,
    /// Total moment in the body frame [N*m].
    pub moment_x: f64,
    /// See [`CosmosFlightReport::moment_x`].
    pub moment_y: f64,
    /// See [`CosmosFlightReport::moment_x`].
    pub moment_z: f64,
    /// `force / mass` in the world frame [m/s^2].
    pub acceleration_x: f64,
    /// See [`CosmosFlightReport::acceleration_x`].
    pub acceleration_y: f64,
    /// See [`CosmosFlightReport::acceleration_x`].
    pub acceleration_z: f64,
    /// Main-rotor thrust [N].
    pub rotor_thrust: f64,
    /// Main-rotor reaction torque [N*m].
    pub rotor_torque: f64,
    /// Momentum-theory induced velocity the blade-element sweep used [m/s].
    pub induced_velocity: f64,
    /// Rotor + parasite power total [W].
    pub total_power: f64,
    /// The mass the report was evaluated at [kg].
    pub mass: f64,
    /// The main-rotor angular speed actually applied (`rotor_omega * throttle`) [rad/s].
    pub applied_rotor_speed: f64,
    /// How many steps this controller has advanced the body (monotonic, `0` before the first step).
    pub steps: u64,
}

/// A trim solution plus its convergence report, mirroring [`crate::flight::TrimControls`].
///
/// The controls are *answers*, not commands: nothing is applied to the controller or to the
/// body. A host that wants to fly the trimmed point copies them into
/// [`cosmos_flight_set_controls`] itself.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct CosmosFlightTrim {
    /// Trimmed main-rotor collective pitch [rad].
    pub collective: f64,
    /// Trimmed longitudinal cyclic pitch [rad].
    pub cyclic_lon: f64,
    /// Trimmed lateral cyclic pitch [rad] (the hover trim's second unknown: it
    /// cancels the tail rotor's sideways force).
    pub cyclic_lat: f64,
    /// Trimmed tail-rotor collective [rad].
    pub tail_collective: f64,
    /// Trimmed throttle.
    pub throttle: f64,
    /// Residual linear acceleration magnitude at the solution [m/s^2].
    pub residual_linear: f64,
    /// Residual angular acceleration magnitude at the solution [rad/s^2].
    pub residual_angular: f64,
    /// Newton iterations taken.
    pub iterations: u32,
}

/// Build the Rust-side rotor description from the C one.
fn rotor_from_c(rotor: &CosmosRotorParams) -> mps_formula::rotor::RotorParams {
    mps_formula::rotor::RotorParams {
        radius: rotor.radius,
        n_blades: rotor.n_blades,
        chord: rotor.chord,
        hinge_offset: rotor.hinge_offset,
        lift_slope: rotor.lift_slope,
        zero_lift_alpha: rotor.zero_lift_alpha,
        profile_cd0: rotor.profile_cd0,
        cd_k: rotor.cd_k,
    }
}

/// Build the Rust-side controller configuration from the C one (no validation: the caller
/// validates with [`crate::flight::controller::FlightConfig::valid`] first, so it can name the
/// offending field in the error message).
fn flight_config_from_c(config: &CosmosFlightConfig) -> crate::flight::controller::FlightConfig {
    crate::flight::controller::FlightConfig {
        rotor: rotor_from_c(&config.main_rotor),
        tail_rotor: rotor_from_c(&config.tail_rotor),
        rotor_omega: config.rotor_omega,
        flat_plate_area: config.flat_plate_area,
        tail_boom: config.tail_boom,
        dt: config.dt,
        stations: config.stations,
        air_density: config.air_density,
        gravity: config.gravity,
    }
}

/// Build the Rust-side pilot controls from the C ones.
fn flight_controls_from_c(controls: &CosmosFlightControls) -> crate::flight::FlightControls {
    crate::flight::FlightControls {
        collective: controls.collective,
        cyclic_lon: controls.cyclic_lon,
        cyclic_lat: controls.cyclic_lat,
        tail_collective: controls.tail_collective,
        throttle: controls.throttle,
    }
}

/// Write one Rust-side report into the C struct.
fn flight_report_out(report: &crate::flight::controller::FlightReport) -> CosmosFlightReport {
    CosmosFlightReport {
        force_x: report.force_world.x,
        force_y: report.force_world.y,
        force_z: report.force_world.z,
        moment_x: report.moment_body.x,
        moment_y: report.moment_body.y,
        moment_z: report.moment_body.z,
        acceleration_x: report.acceleration.x,
        acceleration_y: report.acceleration.y,
        acceleration_z: report.acceleration.z,
        rotor_thrust: report.rotor_thrust,
        rotor_torque: report.rotor_torque,
        induced_velocity: report.induced_velocity,
        total_power: report.total_power,
        mass: report.mass,
        applied_rotor_speed: report.applied_rotor_speed,
        steps: report.steps,
    }
}

/// Write one Rust-side trim solution into the C struct.
fn flight_trim_out(trim: &crate::flight::TrimControls) -> CosmosFlightTrim {
    CosmosFlightTrim {
        collective: trim.controls.collective,
        cyclic_lon: trim.controls.cyclic_lon,
        cyclic_lat: trim.controls.cyclic_lat,
        tail_collective: trim.controls.tail_collective,
        throttle: trim.controls.throttle,
        residual_linear: trim.residual_lin,
        residual_angular: trim.residual_ang,
        iterations: trim.iterations,
    }
}

/// Map a [`crate::flight::TrimError`] onto this ABI's status codes.
fn trim_error_code(error: crate::flight::TrimError) -> u32 {
    use crate::flight::TrimError;
    match error {
        TrimError::BadInputs => ERR_INVALID_ARGUMENT,
        TrimError::NonConverged | TrimError::Infeasible => ERR_UNSUPPORTED,
    }
}

/// Number of rigid bodies of **any** type currently in the world (`0` for a null world).
///
/// [`cosmos_world_dynamic_body_count`] counts only the dynamic ones; this is the companion of
/// [`cosmos_world_remove_body`], whose effect is visible here whichever body type was removed
/// (removing a fixed gravity source leaves the dynamic count unchanged).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_body_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0, |w| w.body_count() as u32)
    })
}

/// Remove a rigid body and every trace of it (`1` = removed, `0` = refused).
///
/// The teardown is [`crate::CosmosWorld::remove_body`], documented step by step there; in
/// short: the Rapier body, the frame scope (in-frame state, declared body class, framed-handle
/// list), its n-body point mass, its radio reflector, its flight controller, the per-slot
/// perturbation / Kahan / arena-command tables, its entry in any unloaded domain's cache, and
/// finally a re-flush of the shared arena so the host's zero-copy reader sees the removal
/// **without waiting for a step** (the slots compact, the header body count drops, and the
/// vacated slot either carries the body that moved up into it or is generation 0, which is
/// what a host reads as an empty slot).
///
/// Refusal is never a panic and never a silent success: `0` is returned and the thread-local
/// error slot carries
/// - `ERR_NOT_FOUND` when `body` is not a live body — already removed, an out-of-range packed
///   value, or the `0` failure sentinel;
/// - `ERR_NULL_POINTER` when `world` is null.
///
/// It does not touch the timeline, the domain registry, the celestial sources or the world's
/// configuration: removing one body is not a scene reset. Removing a body that another body's
/// in-frame state referred to does not rewrite that other body's coordinates — the frame graph
/// keeps frames, not bodies, as its anchors.
///
/// New symbol (v5); no published signature changed.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_remove_body(world: *mut CosmosWorld, body: u64) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "cosmos world is null") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if !w.remove_body(unpack_handle(body)) {
            set_error(
                ERR_NOT_FOUND,
                "body handle does not name a live body (already removed, out of range, or the \
                 0 failure sentinel); nothing was removed",
            );
            return 0;
        }
        clear_error();
        1
    })
}

/// Attach a flight controller to `body`, replacing any controller already there.
///
/// The controller owns the rotor description, the rotor speed, the reference area, the
/// timestep, the station count, the constant air density and the constant gravity of
/// [`CosmosFlightConfig`], plus the pilot controls and a step counter; the body supplies
/// position, velocity and mass, which are read fresh on every call (nothing is cached, so
/// nothing can go stale).
///
/// Returns `0` (`ERR_OK`) on success, `ERR_NULL_POINTER` for a null `world` or `config`,
/// `ERR_NOT_FOUND` when `body` is not a live body, and `ERR_INVALID_ARGUMENT` when the
/// configuration is outside the flight model's domain (`FlightConfig::valid`: valid rotor
/// parameters, `rotor_omega > 0`, `dt > 0`, `stations >= 2`, `flat_plate_area >= 0`,
/// `tail_boom > 0`, `air_density > 0`, everything finite). A refused configuration stores
/// nothing.
///
/// The new controller starts with **zeroed pilot inputs**, i.e. throttle 0, i.e. a stopped
/// rotor — and the blade-element model refuses a non-positive rotor speed, so
/// [`cosmos_flight_evaluate`] and [`cosmos_flight_step`] refuse the body until
/// [`cosmos_flight_set_controls`] sets a throttle. That is the layer's real behaviour, not a
/// bug hidden by a default that would silently start a burn.
///
/// It does not dispose a controller when the body is later removed — that is
/// [`cosmos_world_remove_body`]'s job, and it does it.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_controller_create(
    world: *mut CosmosWorld,
    body: u64,
    config: *const CosmosFlightConfig,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let Some(config) = (unsafe { config.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "flight config is null");
            return ERR_NULL_POINTER;
        };
        let handle = unpack_handle(body);
        if w.body_translation(handle).is_none() {
            set_error(ERR_NOT_FOUND, "body handle does not name a live body");
            return ERR_NOT_FOUND;
        }
        let config = flight_config_from_c(config);
        if !config.valid() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "flight config is outside the model's domain: rotor parameters must be valid, \
                 rotor_omega > 0, tail_boom > 0, dt > 0, stations >= 2, flat_plate_area >= 0, \
                 air_density > 0, and every value finite",
            );
            return ERR_INVALID_ARGUMENT;
        }
        if !w.flight_controller_create(handle, config) {
            set_error(
                ERR_INTERNAL,
                "the body disappeared between validation and the controller creation",
            );
            return ERR_INTERNAL;
        }
        clear_error();
        ERR_OK
    })
}

/// Dispose the flight controller attached to `body`.
///
/// Returns `0` (`ERR_OK`) when a controller was dropped, `ERR_NOT_FOUND` when the body had
/// none (an unknown handle included — a controller is per body, so a stale handle cannot have
/// one either), `ERR_NULL_POINTER` for a null `world`.
///
/// Disposing stops the burn exactly as far as this layer has a burn: after it,
/// [`cosmos_flight_step`] refuses the body and the world's own integrators are the only thing
/// left moving it. The body itself is not touched or removed.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_controller_destroy(world: *mut CosmosWorld, body: u64) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        if !w.flight_controller_dispose(unpack_handle(body)) {
            set_error(ERR_NOT_FOUND, "this body has no flight controller");
            return ERR_NOT_FOUND;
        }
        clear_error();
        ERR_OK
    })
}

/// `1` when `body` has a flight controller, `0` otherwise (including a null world or an
/// unknown handle). Not an error: absence is the answer.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_controller_exists(world: *const CosmosWorld, body: u64) -> u32 {
    ffi_guard(0, || {
        unsafe { cosmos_world_ref(world, "") }.map_or(0, |w| {
            u32::from(w.flight_controller_exists(unpack_handle(body)))
        })
    })
}

/// Set the four pilot channels plus the throttle of the controller bound to `body`.
///
/// Returns `0` (`ERR_OK`), `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (no controller for that body)
/// or `ERR_INVALID_ARGUMENT` (a channel is not finite; nothing is written).
///
/// The values are stored, not applied: the burn happens on the next
/// [`cosmos_flight_step`], and [`cosmos_flight_evaluate`] sees them immediately.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_set_controls(
    world: *mut CosmosWorld,
    body: u64,
    controls: *const CosmosFlightControls,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let Some(controls) = (unsafe { controls.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "flight controls are null");
            return ERR_NULL_POINTER;
        };
        let handle = unpack_handle(body);
        if !w.flight_controller_exists(handle) {
            set_error(ERR_NOT_FOUND, "this body has no flight controller");
            return ERR_NOT_FOUND;
        }
        let controls = flight_controls_from_c(controls);
        if !controls.valid() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "flight controls must be finite (throttle is clamped to [0, 1] by the model, \
                 the pitch channels are used as given)",
            );
            return ERR_INVALID_ARGUMENT;
        }
        if !w.flight_set_controls(handle, controls) {
            set_error(
                ERR_INTERNAL,
                "the controller disappeared between the existence check and the write",
            );
            return ERR_INTERNAL;
        }
        clear_error();
        ERR_OK
    })
}

/// Read back the pilot controls the controller of `body` currently holds.
///
/// Returns `0` (`ERR_OK`) when the out was filled, `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (no
/// controller for that body).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_controls_out(
    world: *const CosmosWorld,
    body: u64,
    out: *mut CosmosFlightControls,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "flight controls output is null");
            return ERR_NULL_POINTER;
        };
        let Some(controls) = w.flight_controls(unpack_handle(body)) else {
            set_error(ERR_NOT_FOUND, "this body has no flight controller");
            return ERR_NOT_FOUND;
        };
        *out = CosmosFlightControls {
            collective: controls.collective,
            cyclic_lon: controls.cyclic_lon,
            cyclic_lat: controls.cyclic_lat,
            tail_collective: controls.tail_collective,
            throttle: controls.throttle,
        };
        clear_error();
        ERR_OK
    })
}

/// Evaluate the controller of `body` at the body's **current** state without advancing it.
///
/// This is `total_forces_and_moments`: the total world-frame force (rotors + airframe drag +
/// gravity), the body-frame moment, the resulting acceleration, the main-rotor thrust and
/// reaction torque, the induced velocity and the power total. It answers "what is the
/// aircraft doing right now" and costs one blade-element sweep; nothing is integrated and
/// nothing is stored.
///
/// Returns `0` (`ERR_OK`) when the out was filled, `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (a
/// handle with no controller), or `ERR_INVALID_ARGUMENT` when the flight model refuses the
/// current state — a zero-mass body (Rapier reports `0` for a fixed body), a **stopped
/// rotor** (throttle `0` makes the applied angular speed zero and the blade-element model
/// refuses a non-positive speed), a density the rotor model cannot divide by, or a
/// configuration that has left the model's domain.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_evaluate(
    world: *const CosmosWorld,
    body: u64,
    out: *mut CosmosFlightReport,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "flight report output is null");
            return ERR_NULL_POINTER;
        };
        let handle = unpack_handle(body);
        if !w.flight_controller_exists(handle) {
            set_error(ERR_NOT_FOUND, "this body has no flight controller");
            return ERR_NOT_FOUND;
        }
        let Some(report) = w.flight_evaluate(handle) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "the flight model refuses the body's current state (zero mass, or a value \
                 outside its domain); nothing was computed",
            );
            return ERR_INVALID_ARGUMENT;
        };
        *out = flight_report_out(&report);
        clear_error();
        ERR_OK
    })
}

/// Advance the body flown by its controller `steps` times and report the **last** step.
///
/// `steps` must be at least 1 (a zero would advance nothing and report a stale state, which
/// is why it is refused rather than treated as a query — [`cosmos_flight_evaluate`] is the
/// query). The body is moved by `simulate_one_step`: semi-implicit Euler on the linear
/// channels and the body-frame Euler equation on the angular ones, with the attitude advanced
/// by the full scaled-axis increment. The counter in the report is monotonic.
///
/// Returns `0` (`ERR_OK`), `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (a handle with no controller),
/// `ERR_INVALID_ARGUMENT` (`steps == 0`, or the model refuses a step — a stopped rotor
/// included; the body is then left at the last successful step).
///
/// **What it does not do**: it does not touch the world's clock, its timestamp, the shared
/// arena, or any other body. It also does not fly a body that is inside a frame scope
/// correctly: such a body's authoritative coordinates live in the frame graph and are
/// advanced by the frame path, which overwrites the Rapier translation this entry writes.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_step(
    world: *mut CosmosWorld,
    body: u64,
    steps: u32,
    out: *mut CosmosFlightReport,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "flight report output is null");
            return ERR_NULL_POINTER;
        };
        let handle = unpack_handle(body);
        if !w.flight_controller_exists(handle) {
            set_error(ERR_NOT_FOUND, "this body has no flight controller");
            return ERR_NOT_FOUND;
        }
        if steps == 0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "steps must be at least 1; use cosmos_flight_evaluate for a query",
            );
            return ERR_INVALID_ARGUMENT;
        }
        let Some(report) = w.flight_step(handle, steps) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "the flight model refuses a step at the body's current state; the body stays \
                 at its last successful step",
            );
            return ERR_INVALID_ARGUMENT;
        };
        *out = flight_report_out(&report);
        clear_error();
        ERR_OK
    })
}

/// Solve the hover trim for the controller of `body` and write the answer out.
///
/// Hover means: zero horizontal velocity, zero angular velocity, body level. The unknowns are
/// the main-rotor collective with the throttle held at 1, and the **lateral cyclic**, which
/// cancels the tail rotor's sideways force; the yaw moment itself is already balanced because
/// the model derives the anti-torque thrust from the main-rotor torque and the tail boom. The
/// solver is [`crate::flight::Trimmer::trim`], Newton–Raphson with a central-difference
/// Jacobian and a damped Gauss–Newton step.
///
/// `mass` (kg) and `altitude` (m) are **inputs**: the Rust solver takes the aircraft's mass
/// from the caller (it does not read it off the body), because "what collective holds *this*
/// mass" is a question about the aircraft, not about where it currently is. `altitude` only
/// selects the density in the environment model, and this controller's is constant, so the
/// altitude's only role is the convergence report's own bookkeeping.
///
/// The result is **not applied**: [ `CosmosFlightTrim` ] is a proposal. Copy it into
/// [`cosmos_flight_set_controls`] to fly it.
///
/// Returns `0` (`ERR_OK`) when the answer is inside the solver's own tolerance,
/// `ERR_NULL_POINTER`, `ERR_NOT_FOUND` (no controller), `ERR_INVALID_ARGUMENT` (a non-finite /
/// non-positive mass or altitude — the solver's `BadInputs`), or `ERR_UNSUPPORTED`:
///
/// - **the solver gave up**: `Trimmer::trim` returns `Ok` with its last iterate when the
///   60-iteration budget runs out, so this entry compares the reported residual against the
///   solver's own stop tolerance ([`crate::flight::trim_converged`]) instead of reporting
///   "converged" for "answered". The out-struct is still filled — it is the best answer found,
///   with its residual — and nothing is applied;
/// - or the rotor cannot hold this target (`Infeasible`).
///
/// **Why this used to answer `ERR_UNSUPPORTED`** — the anti-torque thrust was derived by dividing
/// the main-rotor torque by the *tail rotor radius* instead of by the tail boom, which turned a
/// few hundred N·m into a multi-kN lateral force no collective could cancel, and the trim landed
/// at a residual of a few m/s². With the force derived from the boom (`tail_boom`) and applied at
/// the boom, a hover trim on a real airframe converges and this entry answers `ERR_OK`.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_trim_hover(
    world: *const CosmosWorld,
    body: u64,
    altitude: f64,
    mass: f64,
    out: *mut CosmosFlightTrim,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "flight trim output is null");
            return ERR_NULL_POINTER;
        };
        if !finite(&[altitude, mass]) {
            set_error(ERR_INVALID_ARGUMENT, "altitude and mass must be finite");
            return ERR_INVALID_ARGUMENT;
        }
        match w.flight_trim(
            unpack_handle(body),
            crate::flight::hover_target(altitude, mass),
        ) {
            None => {
                set_error(ERR_NOT_FOUND, "this body has no flight controller");
                ERR_NOT_FOUND
            }
            Some(Ok(trim)) => {
                *out = flight_trim_out(&trim);
                if crate::flight::trim_converged(&trim) {
                    clear_error();
                    ERR_OK
                } else {
                    set_error(
                        ERR_UNSUPPORTED,
                        "the trim solver returned its best answer but its residual is above \
                         the solver's own stop tolerance; the answer and its residual were \
                         written out and nothing was applied",
                    );
                    ERR_UNSUPPORTED
                }
            }
            Some(Err(error)) => {
                set_error(
                    trim_error_code(error),
                    "the hover trim did not converge for this rotor and mass",
                );
                trim_error_code(error)
            }
        }
    })
}

/// Solve a steady level-flight trim for the controller of `body` and write the answer out.
///
/// Level flight means wings-level forward flight at `airspeed` (m/s) and `altitude` (m). The
/// unknowns are the collective, the longitudinal cyclic and the throttle. Everything else is
/// identical to [`cosmos_flight_trim_hover`]: the answer is a proposal, `mass` is an input,
/// `ERR_UNSUPPORTED` also means "the solver's best answer is above its own tolerance", and the
/// same status codes apply (`ERR_INVALID_ARGUMENT` additionally covers a zero airspeed, which
/// is not a level-flight trim).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_trim_level(
    world: *const CosmosWorld,
    body: u64,
    airspeed: f64,
    altitude: f64,
    mass: f64,
    out: *mut CosmosFlightTrim,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "flight trim output is null");
            return ERR_NULL_POINTER;
        };
        if !finite(&[airspeed, altitude, mass]) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "airspeed, altitude and mass must be finite",
            );
            return ERR_INVALID_ARGUMENT;
        }
        match w.flight_trim(
            unpack_handle(body),
            crate::flight::level_flight_target(airspeed, altitude, mass),
        ) {
            None => {
                set_error(ERR_NOT_FOUND, "this body has no flight controller");
                ERR_NOT_FOUND
            }
            Some(Ok(trim)) => {
                *out = flight_trim_out(&trim);
                if crate::flight::trim_converged(&trim) {
                    clear_error();
                    ERR_OK
                } else {
                    set_error(
                        ERR_UNSUPPORTED,
                        "the trim solver returned its best answer but its residual is above \
                         the solver's own stop tolerance; the answer and its residual were \
                         written out and nothing was applied",
                    );
                    ERR_UNSUPPORTED
                }
            }
            Some(Err(error)) => {
                set_error(
                    trim_error_code(error),
                    "the level-flight trim did not converge for this rotor and target",
                );
                trim_error_code(error)
            }
        }
    })
}

/// Store the airframe's **principal inertia** on the flight controller of `body` (additive symbol).
///
/// The trim solver needs a principal inertia to turn the body-frame moment the flight
/// model reports into the angular acceleration its `residual_angular` is expressed in,
/// and [`CosmosFlightConfig`] cannot carry one (its layout is published and fixed). Until
/// this entry existed the solver therefore *estimated* it from the only dimension every
/// rotorcraft configuration carries — the main-rotor radius `R` — as a uniform thin disc
/// (`I_xx = I_yy = m*R^2/4`, `I_zz = m*R^2/2`, see
/// [`crate::flight::airframe_principal_inertia`]). That estimate is proportional, so a
/// host whose body has a different mass distribution got a residual off by the same
/// factor. This entry is how the host injects the real tensor.
///
/// `ix`, `iy`, `iz` are the principal moments in kg*m^2 on the body axes: `x` roll, `y`
/// pitch, `z` yaw. **Every component must be finite and strictly positive** — a principal
/// tensor is divided into a moment per axis, so a zero or negative axis is not a usable
/// inertia. The value is stored on the controller of `body`; it is runtime state (like
/// the pilot controls and the step counter), so it is not written into a world archive.
///
/// What it changes: the `residual_angular` of **level-flight trims**
/// ([`cosmos_flight_trim_level`]) and of the trim solver [`crate::flight::Trimmer`] is now
/// `|I^-1 * moment_body|` against this tensor instead of against the estimate; for the same
/// moment an airframe with four times the inertia reports a quarter of the residual. A
/// hover trim reports a zero angular residual by construction and does not consume it.
/// [`cosmos_flight_principal_inertia_out`] reads back the value in effect.
///
/// Returns `0` (`ERR_OK`) on success, `ERR_NULL_POINTER` for a null `world`,
/// `ERR_NOT_FOUND` when `body` has no flight controller (attach one with
/// [`cosmos_flight_controller_create`] first), and `ERR_INVALID_ARGUMENT` when a
/// component is not finite or not strictly positive (nothing is stored).
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_set_principal_inertia(
    world: *mut CosmosWorld,
    body: u64,
    ix: f64,
    iy: f64,
    iz: f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let handle = unpack_handle(body);
        if !w.flight_controller_exists(handle) {
            set_error(ERR_NOT_FOUND, "this body has no flight controller");
            return ERR_NOT_FOUND;
        }
        let inertia = Vector::new(ix, iy, iz);
        if !crate::flight::trim::principal_inertia_valid(inertia) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "principal inertia components must be finite and strictly positive \
                 (kg*m^2 on the body x/y/z axes); nothing was stored",
            );
            return ERR_INVALID_ARGUMENT;
        }
        if !w.flight_set_principal_inertia(handle, inertia) {
            set_error(
                ERR_INTERNAL,
                "the controller disappeared between the existence check and the write",
            );
            return ERR_INTERNAL;
        }
        clear_error();
        ERR_OK
    })
}

/// Drop the principal-inertia override of `body`'s flight controller, returning the trim
/// solver to the thin-disc estimate (additive symbol).
///
/// This is the inverse of [`cosmos_flight_set_principal_inertia`]: after it,
/// [`cosmos_flight_trim_level`]'s `residual_angular` is divided by
/// [`crate::flight::airframe_principal_inertia`]'s estimate again, and
/// [`cosmos_flight_principal_inertia_out`] answers that estimate.
///
/// Returns `0` (`ERR_OK`) when the controller of `body` now holds no override — including
/// a controller that held none already (clearing is idempotent, not an error),
/// `ERR_NULL_POINTER` for a null `world`, and `ERR_NOT_FOUND` when `body` has no flight
/// controller.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_clear_principal_inertia(world: *mut CosmosWorld, body: u64) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        if !w.flight_clear_principal_inertia(unpack_handle(body)) {
            set_error(ERR_NOT_FOUND, "this body has no flight controller");
            return ERR_NOT_FOUND;
        }
        clear_error();
        ERR_OK
    })
}

/// Read the principal inertia **in effect** for `body`'s flight controller (additive
/// symbol): the override when one was stored with
/// [`cosmos_flight_set_principal_inertia`], otherwise the thin-disc estimate.
///
/// `out` must point at **3 writable `f64`s**, filled `x` roll, `y` pitch, `z` yaw (kg*m^2).
/// The failure answer is `0` with the thread-local error slot set; the success answer is
/// `3`, the number of `f64`s written — deliberately not `ERR_OK`, so a host can tell
/// "three values" from "no values" from the return alone.
///
/// Failures: `ERR_NULL_POINTER` for a null `world` or `out`; `ERR_NOT_FOUND` when `body`
/// has no flight controller; and `ERR_INVALID_ARGUMENT` when the controller exists but no
/// inertia is in effect — no override is stored **and** the estimate is unavailable
/// because the body's mass is not positive (Rapier reports `0` for a fixed body) or the
/// configured main-rotor radius cannot support one. The out buffer is left untouched on
/// every failure.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_flight_principal_inertia_out(
    world: *const CosmosWorld,
    body: u64,
    out: *mut f64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { cosmos_world_ref(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return 0;
        };
        if out.is_null() {
            set_error(ERR_NULL_POINTER, "principal inertia output is null");
            return 0;
        }
        match w.flight_effective_principal_inertia(unpack_handle(body)) {
            None => {
                set_error(ERR_NOT_FOUND, "this body has no flight controller");
                0
            }
            Some(None) => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "no principal inertia is in effect: no override is stored and the \
                     body's mass or the configured rotor radius cannot support the \
                     thin-disc estimate",
                );
                0
            }
            Some(Some(inertia)) => {
                // SAFETY: the caller guarantees `out` points at 3 writable `f64`s; the
                // pointer was null-checked above. Writes are component-wise, so the
                // caller's buffer layout (x, y, z) is the only contract.
                unsafe {
                    out.write(inertia.x);
                    out.add(1).write(inertia.y);
                    out.add(2).write(inertia.z);
                }
                clear_error();
                3
            }
        }
    })
}

/// In-frame velocity after the Hohmann departure burn.
///
/// `velocity` is the ship's current in-frame tangential velocity. The departure
/// delta-v is taken from `hohmann_transfer` and applied along that velocity.
/// The result is written to `out` and is not applied to any rigid body; the
/// caller writes it with the existing velocity setter. This entry does not
/// detect periapsis or fire the burn.
///
/// Returns `0` (`ERR_OK`) on success. `ERR_NULL_POINTER` when `out` is null.
/// `ERR_INVALID_ARGUMENT` when `mu`, `radius1`, or `radius2` is not a finite
/// positive value, or when `velocity` is zero or non-finite (no direction is
/// guessed). `out` is left untouched on failure.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_hohmann_departure_velocity(
    mu: f64,
    radius1: f64,
    radius2: f64,
    velocity: Vec3,
    out: *mut Vec3,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(
                ERR_NULL_POINTER,
                "hohmann departure velocity output is null",
            );
            return ERR_NULL_POINTER;
        };
        let Some(next) = hohmann_departure_velocity(
            mu,
            radius1,
            radius2,
            Vector::new(velocity.x, velocity.y, velocity.z),
        ) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "hohmann departure needs finite positive mu and radii and a finite non-zero velocity",
            );
            return ERR_INVALID_ARGUMENT;
        };
        out.x = next.x;
        out.y = next.y;
        out.z = next.z;
        clear_error();
        ERR_OK
    })
}

/// One finite-burn step: new mass and the velocity increment, not a new body velocity.
///
/// Propellant use, thrust and `delta_v` follow [`crate::flight::dynamics::rocket_burn_step`].
/// Nothing is written onto a rigid body; the caller applies `out_delta_v` itself.
///
/// Returns `0` (`ERR_OK`) on success. `ERR_NULL_POINTER` when either output pointer
/// is null. `ERR_INVALID_ARGUMENT` when the burn inputs are rejected (non-finite
/// values, dry mass above the current mass or negative, negative flow or specific
/// impulse, `dt` not strictly positive, or a zero thrust direction). Neither output
/// is written on failure.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_rocket_burn_step(
    mass: f64,
    dry_mass: f64,
    specific_impulse: f64,
    mass_flow: f64,
    thrust_direction: Vec3,
    dt: f64,
    out_mass: *mut f64,
    out_delta_v: *mut Vec3,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(out_mass) = (unsafe { out_mass.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "rocket burn mass output is null");
            return ERR_NULL_POINTER;
        };
        let Some(out_delta_v) = (unsafe { out_delta_v.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "rocket burn delta-v output is null");
            return ERR_NULL_POINTER;
        };
        let Some((new_mass, delta_v)) = crate::flight::dynamics::rocket_burn_step(
            mass,
            dry_mass,
            specific_impulse,
            mass_flow,
            Vector::new(thrust_direction.x, thrust_direction.y, thrust_direction.z),
            dt,
        ) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "rocket burn needs finite mass, non-negative dry mass at or below the current mass, non-negative specific impulse and mass flow, a strictly positive dt, and a finite non-zero thrust direction",
            );
            return ERR_INVALID_ARGUMENT;
        };
        *out_mass = new_mass;
        out_delta_v.x = delta_v.x;
        out_delta_v.y = delta_v.y;
        out_delta_v.z = delta_v.z;
        clear_error();
        ERR_OK
    })
}

/// Apply one finite burn onto a rigid body and report the resulting mass.
///
/// `body` is the packed handle returned by `cosmos_world_insert_body`. Mass,
/// specific impulse, flow, direction and `dt` are forwarded to
/// [`CosmosWorld::apply_body_burn`], which writes the new mass and the new
/// linear velocity. The new mass is also written to `out_mass`.
///
/// Returns `0` (`ERR_OK`) on success. `ERR_NULL_POINTER` when `world` or
/// `out_mass` is null. `ERR_NOT_FOUND` when the packed handle does not name a
/// body. `ERR_INVALID_ARGUMENT` when the burn inputs are rejected. `out_mass`
/// is left untouched on every failure.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_apply_body_burn(
    world: *mut CosmosWorld,
    body: u64,
    dry_mass: f64,
    isp: f64,
    mass_flow: f64,
    direction: Vec3,
    dt: f64,
    out_mass: *mut f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let Some(out_mass) = (unsafe { out_mass.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "body burn mass output is null");
            return ERR_NULL_POINTER;
        };
        let Some(w) = (unsafe { cosmos_world_mut(world, "") }) else {
            if world.is_null() {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
            }
            return ERR_NULL_POINTER;
        };
        let handle = unpack_handle(body);
        if w.body_mass(handle).is_none() {
            set_error(ERR_NOT_FOUND, "unknown body handle");
            return ERR_NOT_FOUND;
        }
        let Some(new_mass) = w.apply_body_burn(
            handle,
            dry_mass,
            isp,
            mass_flow,
            Vector::new(direction.x, direction.y, direction.z),
            dt,
        ) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "body burn needs finite mass, non-negative dry mass at or below the current mass, non-negative specific impulse and mass flow, a strictly positive dt, and a finite non-zero direction",
            );
            return ERR_INVALID_ARGUMENT;
        };
        *out_mass = new_mass;
        clear_error();
        ERR_OK
    })
}

// ---------------------------------------------------------------------------
// Orbit diagnostics (read-only observability exits)
//
// The pure functions live in `crate::orbit_diagnostics`; the entries below are
// their C ABI exits. They read no world state and change none: every value a
// caller gets back is bit-identical to what the internal function returns, with
// one difference at the boundary — the internal `0`-on-invalid sentinel is
// replaced by `ERR_INVALID_ARGUMENT`, so "0 because the input was rejected" can
// no longer be mistaken for a measurable zero.
//
// Every entry takes an optional `out` pointer: a null `out` means the caller
// only wants the status (it is not an error), following the same convention as
// `cosmos_body_angvel_out` / `cosmos_frame_sector_out`. `out` is left untouched
// on failure.
// ---------------------------------------------------------------------------

/// Mean motion `n = sqrt(GM / a³)` (rad/s) of a two-body orbit.
///
/// The C ABI exit of [`crate::orbit_diagnostics::mean_motion`]: the same value
/// the internal function returns, with the failure case reported through
/// `ERR_INVALID_ARGUMENT` instead of the internal `0` sentinel.
///
/// Returns `0` (`ERR_OK`) on success, writing `n` to `out`. `ERR_INVALID_ARGUMENT`
/// when `gm` or `semi_major_axis` is not finite and positive.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_mean_motion(gm: f64, semi_major_axis: f64, out: *mut f64) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        if !finite(&[gm, semi_major_axis]) || gm <= 0.0 || semi_major_axis <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "mean motion needs a finite positive gm and semi-major axis",
            );
            return ERR_INVALID_ARGUMENT;
        }
        let value = crate::orbit_diagnostics::mean_motion(gm, semi_major_axis);
        if value <= 0.0 || !value.is_finite() || (!out.is_null() && !out.is_aligned()) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "mean motion or output pointer is outside its valid range",
            );
            return ERR_INVALID_ARGUMENT;
        }
        if let Some(out) = unsafe { out.as_mut() } {
            *out = value;
        }
        clear_error();
        ERR_OK
    })
}

/// Ratio of the Keplerian mean motions of two orbits, `n1/n2`.
/// Commensurability suggests a resonance candidate. Confirming resonance
/// requires additional dynamical evidence such as resonant-angle libration.
///
/// The C ABI exit of [`crate::orbit_diagnostics::mean_motion_ratio`].
///
/// Returns `0` (`ERR_OK`) on success, writing the ratio to `out`.
/// `ERR_INVALID_ARGUMENT` when any of the four inputs is not finite and positive.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_mean_motion_ratio(
    gm1: f64,
    semi_major_axis1: f64,
    gm2: f64,
    semi_major_axis2: f64,
    out: *mut f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        if !finite(&[gm1, semi_major_axis1, gm2, semi_major_axis2])
            || gm1 <= 0.0
            || gm2 <= 0.0
            || semi_major_axis1 <= 0.0
            || semi_major_axis2 <= 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "mean motion ratio needs finite positive gm and semi-major axis pairs",
            );
            return ERR_INVALID_ARGUMENT;
        }
        let value = crate::orbit_diagnostics::mean_motion_ratio(
            gm1,
            semi_major_axis1,
            gm2,
            semi_major_axis2,
        );
        if value <= 0.0 || !value.is_finite() || (!out.is_null() && !out.is_aligned()) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "mean-motion ratio or output pointer is outside its valid range",
            );
            return ERR_INVALID_ARGUMENT;
        }
        if let Some(out) = unsafe { out.as_mut() } {
            *out = value;
        }
        clear_error();
        ERR_OK
    })
}

/// Laplace-Runge-Lenz (eccentricity) vector `e_vec = (v × h)/GM − r̂` with
/// `h = r × v` the specific angular momentum; its magnitude is the eccentricity
/// and it points towards periapsis.
///
/// The C ABI exit of [`crate::orbit_diagnostics::eccentricity_vector`]. The
/// position / velocity components are relative to the primary in metres and m/s
/// in one inertial basis. Vector components rotate with that basis.
///
/// Returns `0` (`ERR_OK`) on success, writing the vector to `out`.
/// `ERR_INVALID_ARGUMENT` when `gm` is not finite and positive, or any position
/// or velocity component is not finite. A degenerate state with no angular
/// momentum (`h = 0`, a purely radial orbit) is **not** an error: the internal
/// function answers the zero vector for it and that zero vector is what `out`
/// receives.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_eccentricity_vector(
    position_x: f64,
    position_y: f64,
    position_z: f64,
    velocity_x: f64,
    velocity_y: f64,
    velocity_z: f64,
    gm: f64,
    out: *mut Vec3,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        if !finite(&[
            position_x, position_y, position_z, velocity_x, velocity_y, velocity_z,
        ]) || !gm.is_finite()
            || gm <= 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "eccentricity vector needs finite position/velocity components and a finite positive gm",
            );
            return ERR_INVALID_ARGUMENT;
        }
        let Some(e) = crate::orbit_diagnostics::checked_eccentricity_vector(
            Vector::new(position_x, position_y, position_z),
            Vector::new(velocity_x, velocity_y, velocity_z),
            gm,
        ) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "eccentricity vector is outside the finite output range",
            );
            return ERR_INVALID_ARGUMENT;
        };
        if !out.is_null() && !out.is_aligned() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "eccentricity output pointer is misaligned",
            );
            return ERR_INVALID_ARGUMENT;
        }
        if let Some(out) = unsafe { out.as_mut() } {
            out.x = e.x;
            out.y = e.y;
            out.z = e.z;
        }
        clear_error();
        ERR_OK
    })
}

/// Legacy Kozai-Lidov timescale proxy (s), retained for compatibility,
/// `P_KL = (2/(3π)) · ((M1+M3)/M3) · (a_out/a_in)³ · (1−e_out²)^{3/2} · P_out`.
///
/// The C ABI exit of [`crate::orbit_diagnostics::kozai_period`].
/// Its `a_out^4.5` scaling differs from the quadrupole secular-timescale law.
/// It assumes a dominant tertiary and omits the inner companion mass,
/// stability and inclination checks. Use only as a legacy diagnostic proxy.
///
/// Returns `0` (`ERR_OK`) on success, writing the period to `out`.
/// `ERR_INVALID_ARGUMENT` when a semi-major axis or a mass is not finite and
/// positive, or `outer_eccentricity` is not finite and inside `[0, 1)` — the
/// internal function answers `0` for those, which would read as a zero-length
/// cycle rather than as a rejected query.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_kozai_period(
    inner_semi_major_axis: f64,
    outer_semi_major_axis: f64,
    outer_eccentricity: f64,
    primary_mass: f64,
    tertiary_mass: f64,
    out: *mut f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        if !finite(&[
            inner_semi_major_axis,
            outer_semi_major_axis,
            outer_eccentricity,
            primary_mass,
            tertiary_mass,
        ]) || inner_semi_major_axis <= 0.0
            || outer_semi_major_axis <= 0.0
            || primary_mass <= 0.0
            || tertiary_mass <= 0.0
            || !(0.0..1.0).contains(&outer_eccentricity)
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "kozai period needs finite positive axes and masses and an outer eccentricity in [0, 1)",
            );
            return ERR_INVALID_ARGUMENT;
        }
        let value = crate::orbit_diagnostics::kozai_period(
            inner_semi_major_axis,
            outer_semi_major_axis,
            outer_eccentricity,
            primary_mass,
            tertiary_mass,
        );
        if value <= 0.0 || !value.is_finite() || (!out.is_null() && !out.is_aligned()) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "Kozai proxy or output pointer is outside its valid range",
            );
            return ERR_INVALID_ARGUMENT;
        }
        if let Some(out) = unsafe { out.as_mut() } {
            *out = value;
        }
        clear_error();
        ERR_OK
    })
}

/// Roche limit report for a rigid body in this world — the world-side wrapper
/// of [`CosmosWorld::roche_limit_for`], the criterion complementary to
/// [`cosmos_hill_radius_for`]: the Roche limit is the distance at which a
/// satellite is torn apart by the primary's tides.
///
/// The primary's data comes from the body registered by
/// `cosmos_world_set_central_body` (its `equatorial_radius` and `gm` fix the
/// primary's mean density); `secondary_density` (kg/m³) is the satellite's
/// density and must come from the caller, since a `RigidBody` carries none. The
/// orbital distance is the body's current distance to the central body's centre
/// of mass. The four fields of `RocheLimitReport` are written to `out`.
///
/// Returns `0` (`ERR_OK`) on success. `ERR_NULL_POINTER` when `world` is null.
/// `ERR_INVALID_ARGUMENT` when the handle is stale, `secondary_density` is not
/// finite and positive, or no usable central body is registered.
/// `ERR_NOT_FOUND` when the packed handle names no body. `out` is left
/// untouched on every failure.
///
/// # Safety
/// `world` may be null (answered with `ERR_NULL_POINTER`); otherwise it must be
/// a pointer produced by `cosmos_world_create`. `out` may be null (the caller
/// does not need the report) or point at room for one `RocheLimitReport`.
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_roche_limit_for(
    world: *const CosmosWorld,
    body: u64,
    secondary_density: f64,
    out: *mut RocheLimitReport,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let w = match unsafe { cosmos_world_ref(world, "cosmos world is null") } {
            Some(w) => w,
            None => {
                return if world.is_null() {
                    ERR_NULL_POINTER
                } else {
                    ERR_INVALID_ARGUMENT
                };
            }
        };
        if !secondary_density.is_finite() || secondary_density <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "secondary density must be finite and positive",
            );
            return ERR_INVALID_ARGUMENT;
        }
        let handle = unpack_handle(body);
        if w.bodies().get(handle).is_none() {
            set_error(ERR_NOT_FOUND, "unknown body handle");
            return ERR_NOT_FOUND;
        }
        let Some(report) = w.roche_limit_for(handle, secondary_density) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "no usable central body: register one with cosmos_world_set_central_body \
                 (its equatorial_radius and gm must be positive)",
            );
            return ERR_INVALID_ARGUMENT;
        };
        if let Some(out) = unsafe { out.as_mut() } {
            *out = report;
        }
        clear_error();
        ERR_OK
    })
}
