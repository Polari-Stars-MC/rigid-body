//! Shared imports and argument helpers of the JNI surface.
//!
//! Every `jni!` / `jni_e_c!` / `jni_space!` leaf module starts with
//! `use crate::prelude::*;`, so an entry body reads exactly as it did when the whole
//! surface lived in `lib.rs`. The items here are crate-visible on purpose: they are
//! the vocabulary of the bindings, not part of any public API.

pub(crate) use crate::helper::{jbytearray_set, jbytearray_to_array};
pub(crate) use ljni::JNIEnv;
pub(crate) use ljni::sys::{
    jbyte, jbyteArray, jclass, jdouble, jdoubleArray, jint, jlong, jstring,
};
#[cfg(feature = "anvilkit-bridge")]
pub(crate) use mps_core::rapier::anvilkit as ak;
#[cfg(feature = "anvilkit-bridge")]
pub(crate) use mps_core::rapier::ffi::AnvilKitAppHandle as AKH;
pub(crate) use mps_core::rapier::ffi::{
    AabbDesc, AeroForceReport, AeroSurface, AirDragLaw, Bool, CRbTreeHandle as CRTH, Capsule,
    CharacterCollision, CharacterControllerHandle as CCH, ColliderBuilderHandle as CBH,
    ColliderHandleRaw as CRaw, CollisionEventRecord as CER, ContactForceEventRecord,
    CoulombFrictionLaw, Cylinder, DynamicalFrictionLaw, EddingtonRadiationPressureLaw,
    EffectiveCharacterMovement, Ellipsoid, ExternalForceLaw, FluidForceReport, FluidVolume,
    ForceQueueHeader, FractureEnergyReport, FractureFragmentDesc, FractureMaterial,
    FractureModeReport, FractureReplaceReport, GriffithReport, HohmannTransfer,
    ImpulseJointHandleRaw as JRaw, InteractionGroupsDesc, JeansEscapeLaw,
    JointBuilderHandle as JBH, MinerDamageReport, MolecularForceLaw, MolecularPairReport,
    MolecularParticle, MonDGravityLaw, NeuralBoundsDesc, NewtonGravityLaw, Obb, PointProjection,
    Prism, PulsarMagneticDipoleLaw, Quat, QuaternionDerivative, QueryFilterDesc,
    RTreeHandle as RTH, RayHit, RigidBodyBuilderHandle as RBH, RigidBodyHandleRaw as RRaw,
    ScalarKalman, ShapeCastHit, ShapeCastOptionsDesc, ShapeDesc, SnCurveReport,
    SolarWindPressureLaw, Sphere, SphericalShell, Ssv, StressIntensityReport,
    TrajectoryEnvironment, TrajectoryForceReport, Vec3, VoxelBuildStats, VoxelColliderOptions,
    WorldHandle as WH, XrayIrradiationLaw, rigid_body_consume_force_queue,
};
// The three anvilkit bridge records are used only by the `anvilkit` modules,
// which exist only behind the same feature: without it these were unused
// imports under a default build.
#[cfg(feature = "anvilkit-bridge")]
pub(crate) use mps_core::rapier::ffi::{
    HertzContactReport, MaterialProperties, StressStrainReport,
};
pub(crate) use mps_core::rapier::{
    articulation as ar, balloon as bl, bounds as bo, character_body as cb_, circuit_motor as cm,
    cloth as cl, collider as col, compat as com, controller as cc, crbtree as crt,
    disasters as dis, dop, emag as em, error as er, events as ev, fracture as fr,
    fracture_mesh as fm, granular as gr, hair as hr, joints as jo, matmech as mm, minecraft as mc,
    molecular as mol, neural as neu, query as qu, rigid_body as rb, rope as rp, rope_knot as rk,
    rtree as rt, sensor as sz, servo_body as sv, soft_body as sb, soft_pipeline as sp,
    spaceflight as sf, thermo as th, tire_model as tm, vehicle as vc, volcano as vol, voxel as vx,
    world as wo,
};
// `ColliderMemHandle` (not rapier's `Collider`) is the opaque built-collider
// type the FFI surface uses — `world_insert_collider` / `collider_destroy_raw` /
// `collider_builder_build` take/return `*mut ColliderMemHandle`.
pub(crate) use mps_core::rapier::ffi::ColliderMemHandle as CB;
// Same for the built rigid body: `*mut RigidBodyMemHandle`.
pub(crate) use mps_core::rapier::aerodynamics as aero_jni;
pub(crate) use mps_core::rapier::bridge as br;
pub(crate) use mps_core::rapier::ffi::RigidBodyMemHandle as RB;
pub(crate) use mps_core::rapier::fluid as fluid_jni;
// SPH fluid creation / particle access, the particle pipeline switches and the
// Tyndall spectral read-out. These three modules were C-ABI only until the
// pipeline and spectral surfaces gained a JNI mirror.
pub(crate) use mps_core::rapier::fluid_sph as fs;
pub(crate) use mps_core::rapier::particle_pipeline as pp;
pub(crate) use mps_core::rapier::trajectory as traj_jni;
pub(crate) use mps_core::rapier::tyndall_scene as ts;
pub(crate) use mps_ffm as abi;

pub(crate) fn to_jlong<T>(value: *mut T) -> jlong {
    value as isize as jlong
}

pub(crate) fn to_jint(value: usize) -> jlong {
    value as jlong
}

pub(crate) fn m<T>(value: jlong) -> *mut T {
    value as isize as *mut T
}

pub(crate) fn cp<T>(value: jlong) -> *const T {
    value as isize as *const T
}

pub(crate) fn p<T>(value: jlong) -> *const T {
    value as isize as *const T
}

pub(crate) fn pm<T>(value: jlong) -> *mut T {
    value as isize as *mut T
}

/// Copy one value out of a caller-supplied buffer, rejecting null or misaligned input.
///
/// The Java surface passes raw addresses as `long`, and `null`/`0` is a value a
/// caller can reach by accident (an uninitialised `Unsafe` field, a failed
/// allocation, or a fixture that only fills the pointer on success). Dereferencing
/// it inside a JNI entry kills the whole JVM: `catch_unwind` cannot catch an access
/// violation, so every **by-value** read of a caller pointer goes through this
/// guard instead of a bare `*p::<T>(..)`.
///
/// Out-parameters do not need this: the core FFI already validates them
/// (`out.as_mut()` → `ERR_NULL_POINTER`), it is only the `T`-by-value arguments
/// that the JNI layer has to materialise itself.
pub(crate) fn read_arg<T: Copy>(ptr: *const T) -> Option<T> {
    if ptr.is_null() {
        er::set_error(er::ERR_NULL_POINTER, "null pointer argument");
        return None;
    }
    if !ptr.is_aligned() {
        er::set_error(er::ERR_INVALID_ARGUMENT, "misaligned pointer argument");
        return None;
    }
    // SAFETY: non-null and aligned; the caller's contract makes it a live `T`.
    Some(unsafe { *ptr })
}

/// Validate the layout of a caller-supplied slice before forming a Rust reference.
///
/// Null and misaligned pointers are reported separately. Every other failure
/// (count/byte overflow, a slice larger than `isize::MAX`, or address addition
/// overflow) is an invalid argument: no dereference is attempted.
/// A zero-length slice still requires a non-null, aligned pointer, as
/// `from_raw_parts` does. The size limit applies to bytes rather than elements,
/// so a zero-sized type remains valid even when its element count exceeds
/// `isize::MAX`.
fn checked_slice_layout<T>(ptr: *const T, len: usize, parameter: &'static str) -> Option<()> {
    if ptr.is_null() {
        er::set_error(er::ERR_NULL_POINTER, &format!("{parameter} is null"));
        return None;
    }
    if !ptr.is_aligned() {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            &format!("{parameter} is misaligned"),
        );
        return None;
    }
    // Checking `len` itself would reject large ZST slices even though their
    // total byte size is zero. Conversely, zero length must not bypass the
    // non-null/alignment requirements above.
    let Some(bytes) = len.checked_mul(std::mem::size_of::<T>()) else {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            &format!("{parameter} byte count overflows"),
        );
        return None;
    };
    if bytes > isize::MAX as usize || (ptr as usize).checked_add(bytes).is_none() {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            &format!("{parameter} address range overflows"),
        );
        return None;
    }
    Some(())
}

/// Borrow a caller-supplied input slice after checking its complete layout.
///
/// # Safety
/// `ptr` must point to `len` initialized, readable values for the returned
/// lifetime. The allocation must remain valid and must not be mutated while
/// the slice is borrowed. The checks do not prove allocation size or lifetime.
pub(crate) unsafe fn checked_input_slice<'a, T>(
    ptr: *const T,
    len: usize,
    parameter: &'static str,
) -> Option<&'a [T]> {
    checked_slice_layout(ptr, len, parameter)?;
    // SAFETY: the caller upholds readability and lifetime; the helper checked
    // null, alignment and the complete byte/address range first.
    Some(unsafe { std::slice::from_raw_parts(ptr, len) })
}

/// Borrow a caller-supplied output slice after checking its complete layout.
///
/// # Safety
/// `ptr` must point to `len` writable values for the returned lifetime. The
/// allocation must remain valid and no aliased access may occur while the
/// slice is borrowed. The checks do not prove allocation size or lifetime.
pub(crate) unsafe fn checked_output_slice<'a, T>(
    ptr: *mut T,
    len: usize,
    parameter: &'static str,
) -> Option<&'a mut [T]> {
    checked_slice_layout(ptr, len, parameter)?;
    // SAFETY: the caller upholds writability, lifetime and exclusive access;
    // the helper checked null, alignment and the byte/address range first.
    Some(unsafe { std::slice::from_raw_parts_mut(ptr, len) })
}

pub(crate) fn jb(value: jint) -> Bool {
    Bool((value != 0) as u8)
}
/// Mutable world handle: [`checked::<WH>`], so a stale (already destroyed) or
/// forged `jlong` yields null instead of a dangling pointer and the core entry
/// points' existing `world.as_mut()` null-check reports its failure instead of
/// dereferencing freed memory.
pub(crate) fn wm(value: jlong) -> *mut WH {
    checked::<WH>(value).unwrap_or(std::ptr::null_mut())
}

/// Const world handle: same validation as [`wm`], const flavor.
pub(crate) fn wcp(value: jlong) -> *const WH {
    checked::<WH>(value)
        .map(|ptr| ptr as *const WH)
        .unwrap_or(std::ptr::null())
}

/// Handle families the JNI layer can pre-check before a pointer is handed to a
/// downstream crate's C entries.
///
/// The Java surface passes raw addresses as `jlong`, and a non-null one can
/// name memory this process never allocated. Dereferencing such a pointer kills
/// the whole JVM — `catch_unwind` cannot catch an access violation — so the
/// checks that never read the allocation (null, alignment) plus, for the
/// families whose addresses a downstream crate keeps in a live set, the
/// membership of that set, run here, before any C entry sees the value.
pub(crate) trait CheckedHandle: Sized {
    /// Whether `ptr` names an allocation this family still owns.
    ///
    /// The default answers `true` for families with no reachable live set
    /// (anvilkit's app handle, for instance): those receive the null and
    /// alignment pre-checks only, which is already more than the C entries
    /// behind them classify.
    ///
    /// # Safety
    /// `ptr` must be non-null and aligned for `Self`. The check itself is
    /// address-only — a registry probe or a magic read — and never dereferences
    /// the allocation.
    unsafe fn is_live(ptr: *mut Self) -> bool {
        let _ = ptr;
        true
    }

    /// Error-slot text reported when a non-null `jlong` fails [`checked`].
    fn rejected_message() -> &'static str;
}

impl CheckedHandle for WH {
    // SAFETY: address-only registry probe; the method itself is unsafe by
    // contract so existing call sites do not change.
    unsafe fn is_live(ptr: *mut Self) -> bool {
        unsafe { WH::is_valid(ptr as *const WH) }
    }

    fn rejected_message() -> &'static str {
        "world handle is stale or misaligned"
    }
}

impl CheckedHandle for mps_cosmos::world::CosmosWorld {
    // SAFETY: the registered borrow only probes the live set by address; the
    // returned borrow is discarded.
    unsafe fn is_live(ptr: *mut Self) -> bool {
        mps_cosmos::ffi::cosmos_world_is_registered(ptr)
    }

    fn rejected_message() -> &'static str {
        "world handle is stale or was not created by cosmos_world_create"
    }
}

impl CheckedHandle for mps_cosmos::bodies::CosmosRigidBodyBuilder {
    // SAFETY: see the `CosmosWorld` impl.
    unsafe fn is_live(ptr: *mut Self) -> bool {
        mps_cosmos::ffi::cosmos_builder_is_registered(ptr)
    }

    fn rejected_message() -> &'static str {
        "builder handle is stale or was not created here"
    }
}

// No live set is reachable for the anvilkit app handle from this crate (the
// liveness bit sits behind `mps-core`'s crate-private gate), so the family gets
// the null and alignment pre-checks: the C entries behind it classify only the
// null case and would read a misaligned address as-is.
#[cfg(feature = "anvilkit-bridge")]
impl CheckedHandle for AKH {
    fn rejected_message() -> &'static str {
        "anvilkit app handle is stale or misaligned"
    }
}

/// Validate a raw handle `jlong` before any downstream entry dereferences it.
///
/// A null value yields `None` silently: the callee's own null path is the
/// documented answer for it, and every entry keeps that behaviour byte for
/// byte. A non-null value that is misaligned, or — for the families in the
/// [`CheckedHandle`] live sets — not currently registered, yields `None` with
/// `ERR_INVALID_ARGUMENT` in the error slot, so the caller hands the C entry a
/// null pointer (its own failure path) instead of a wild one.
pub(crate) fn checked<T: CheckedHandle>(value: jlong) -> Option<*mut T> {
    let ptr = value as isize as *mut T;
    if ptr.is_null() {
        return None;
    }
    // SAFETY: non-null; `is_live` is address-only (registry probe / magic read)
    // and short-circuits before it on a misaligned pointer.
    if !ptr.is_aligned() || !unsafe { T::is_live(ptr) } {
        er::set_error(er::ERR_INVALID_ARGUMENT, T::rejected_message());
        return None;
    }
    Some(ptr)
}

/// Cosmos world handle for a C entry: [`checked::<CosmosWorld>`] or null.
///
/// Null keeps the callee's null path — the documented failure answer — while a
/// forged non-null value is reported once, here, instead of being classified
/// again inside `mps-cosmos` after crossing the boundary.
pub(crate) fn cw(value: jlong) -> *mut mps_cosmos::world::CosmosWorld {
    checked::<mps_cosmos::world::CosmosWorld>(value).unwrap_or(std::ptr::null_mut())
}

/// Const flavor of [`cw`].
pub(crate) fn cwc(value: jlong) -> *const mps_cosmos::world::CosmosWorld {
    checked::<mps_cosmos::world::CosmosWorld>(value)
        .map(|ptr| ptr as *const mps_cosmos::world::CosmosWorld)
        .unwrap_or(std::ptr::null())
}

/// Entity-id / per-entity collection-index conversion: a **wrapping** cast on
/// purpose. A negative `jint` becomes `u32::MAX` — the established
/// "not found" sentinel — which every core lookup rejects.
pub(crate) fn id_from_jint(value: jint) -> u32 {
    value as u32
}

/// Capacity / count / size conversion: a negative `jint` is invalid, so report
/// `ERR_INVALID_ARGUMENT` and use `0`, the natural "nothing to read/write" answer.
///
/// This is the default for a **bound**: an array length, a `capacity`/`count` the
/// callee walks, a loop bound. `0` is either rejected by the callee (a query
/// capacity of `0` is `ERR_CAPACITY`, a shared-arena size of `0` cannot exist) or
/// simply means "nothing to do", which is the same answer a truncated buffer gets.
///
/// When `0` is a **documented no-op** ("clear the table", "query only", "skip this
/// segment") this collapsing is wrong: a negative count would take the no-op path
/// and report success. Those entries call [`count_from_jint`] instead.
///
/// Flags, modes, enums and dense ids do not come through here: they use
/// [`u32_from_jint`], because their numeric value is a tag, not a bound.
pub(crate) fn checked_u32_from_jint(value: jint) -> u32 {
    if value < 0 {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "negative capacity/count/size argument",
        );
        0
    } else {
        value as u32
    }
}

/// Capacity / count / size conversion that keeps "the caller asked for zero"
/// apart from "the caller passed a negative number".
///
/// [`checked_u32_from_jint`] collapses both to `0`, which is right where `0` is
/// invalid or a failure. It is *not* right where `0` is a documented no-op --
/// `cosmosWorldRadioSubmitNodes(0)` clears the table, `cosmosWorldExportFrameDomains(0)`
/// is a count query, `cosmosWorldRestoreFrameSlots(0, ..)` skips a segment -- because a
/// negative count would then silently take that no-op path and report success.
///
/// Returns `None` with `ERR_INVALID_ARGUMENT` already in the error slot; the caller
/// answers its own failure value (`-1` for a status, `0` for a written count).
pub(crate) fn count_from_jint(value: jint) -> Option<u32> {
    if value < 0 {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "negative capacity/count/size argument",
        );
        return None;
    }
    Some(value as u32)
}

/// A raw rigid-body / collider handle argument (`RigidBodyHandleRaw` / `ColliderHandleRaw`).
///
/// The ABI packs a handle as `((generation << 32) | index) + 1`
/// (`mps-core`'s `pack_handle_parts`), so **`0` never names an allocation**. It is
/// what an uninitialised Java field, a failed builder or a host-side "none"
/// sentinel leaves behind, and handing it to an entry that reads a pose answers the
/// one failure mode that body *cannot* have -- "this body exists but has no
/// published pose" (`ERR_UNSUPPORTED` from the mirror) instead of "this is not a
/// handle at all".
///
/// Returns `None` with `ERR_INVALID_ARGUMENT` already in the error slot. Entries
/// whose C layer already classifies a stale handle as `ERR_NOT_FOUND` keep their own
/// path; this helper is for the entries that would otherwise conflate `0` with a
/// valid handle that happens to be missing.
pub(crate) fn handle_arg(value: jlong) -> Option<u64> {
    if value == 0 {
        er::set_error(
            er::ERR_INVALID_ARGUMENT,
            "0 is not a minted body/collider handle",
        );
        return None;
    }
    Some(value as u64)
}

/// Failure contract on the Java side: **handles/pointers always return -1 on failure** (0 is a valid handle).
/// Internally (mps-core / mps-cosmos) 0 historically meant failure; here it is uniformly translated to -1,
/// so the sentinel collision "the first inserted rigid body packs to 0" cannot come back.
pub(crate) fn handle_or_fail(value: u64) -> jlong {
    if value == 0 { -1 } else { value as jlong }
}

/// Same as [`handle_or_fail`], for `*mut T`.
pub(crate) fn ptr_or_fail<T>(value: *mut T) -> jlong {
    if value.is_null() { -1 } else { to_jlong(value) }
}

/// Failure contract for the *dense id* family (soft body, balloon, granular, articulation):
/// ids start at 0, so only the `u32::MAX` sentinel means failure and maps to -1.
///
/// [`handle_or_fail`] is the wrong helper here: it treats 0 as failure, which is correct
/// for rapier handles (an `Index` is never 0) but would report the first soft body of a
/// world as a failure that never happened.
pub(crate) fn id_or_fail(value: u32) -> jlong {
    if value == u32::MAX {
        -1
    } else {
        value as jlong
    }
}

/// Tag / mode / flag / enum / dense-id conversion.
///
/// The numeric value is a **tag**, not a bound: nobody walks `value` elements
/// with it, so clamping a negative to `0` is harmless -- it selects the first
/// tag, which every tag lookup rejects or maps to its documented default.
///
/// **Bounds do not come through here.** An array length, a `capacity`, a `count`
/// or a loop bound is a suffix of memory or of work, so a negative one must be
/// refused before the callee walks it: those use [`checked_u32_from_jint`]
/// (bound, `0` means "nothing") or [`count_from_jint`] (where `0` is a no-op).
pub(crate) fn u32_from_jint(value: jint) -> u32 {
    u32::try_from(value).unwrap_or(0)
}

pub(crate) fn v3(x: jdouble, y: jdouble, z: jdouble) -> Vec3 {
    Vec3 { x, y, z }
}

pub(crate) fn qt(i: jdouble, j: jdouble, k: jdouble, w: jdouble) -> Quat {
    Quat { i, j, k, w }
}

pub(crate) fn grp(memberships: jint, filter: jint) -> InteractionGroupsDesc {
    InteractionGroupsDesc {
        memberships: memberships as u32,
        filter: filter as u32,
    }
}

pub(crate) fn aa(
    min_x: jdouble,
    min_y: jdouble,
    min_z: jdouble,
    max_x: jdouble,
    max_y: jdouble,
    max_z: jdouble,
) -> AabbDesc {
    AabbDesc {
        mins: v3(min_x, min_y, min_z),
        maxs: v3(max_x, max_y, max_z),
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn qfilter(
    flags: jint,
    memberships: jint,
    filter: jint,
    use_groups: jint,
    exclude_collider: jlong,
    use_exclude_collider: jint,
    exclude_rigid_body: jlong,
    use_exclude_rigid_body: jint,
) -> QueryFilterDesc {
    QueryFilterDesc {
        flags: flags as u32,
        groups: grp(memberships, filter),
        use_groups: jb(use_groups),
        exclude_collider: exclude_collider as CRaw,
        use_exclude_collider: jb(use_exclude_collider),
        exclude_rigid_body: exclude_rigid_body as RRaw,
        use_exclude_rigid_body: jb(use_exclude_rigid_body),
    }
}

pub(crate) fn shape_type(value: jint) -> u32 {
    u32_from_jint(value)
}

pub(crate) fn body_status(value: jint) -> u32 {
    u32_from_jint(value)
}

pub(crate) fn joint_type(value: jint) -> u32 {
    u32_from_jint(value)
}

pub(crate) fn joint_axis(value: jint) -> u32 {
    u32_from_jint(value)
}

pub(crate) fn kdop_preset(value: jint) -> u32 {
    u32_from_jint(value)
}

pub(crate) fn neural_activation(value: jint) -> u32 {
    u32_from_jint(value)
}

pub(crate) fn voxel_mode(value: jint) -> u32 {
    u32_from_jint(value)
}

pub(crate) fn vec3_to_j_double_array(_env: JNIEnv, vec3: Vec3) -> jdoubleArray {
    let Ok(arr) = _env.new_double_array(3) else {
        return std::ptr::null_mut();
    };
    if _env
        .set_double_array_region(&arr, 0, &[vec3.x, vec3.y, vec3.z])
        .is_err()
    {
        return std::ptr::null_mut();
    }
    arr.as_raw()
}

pub(crate) fn quat_to_j_double_array(_env: JNIEnv, quat: Quat) -> jdoubleArray {
    let Ok(arr) = _env.new_double_array(4) else {
        return std::ptr::null_mut();
    };
    if _env
        .set_double_array_region(&arr, 0, &[quat.i, quat.j, quat.k, quat.w])
        .is_err()
    {
        return std::ptr::null_mut();
    }
    arr.as_raw()
}

pub(crate) fn sd(shape_type: jint, a: jdouble, b: jdouble, c: jdouble, d: jdouble) -> ShapeDesc {
    ShapeDesc {
        shape_type: self::shape_type(shape_type),
        a,
        b,
        c,
        d,
    }
}

/// Convert a (possibly non-unit) quaternion `q = (i, j, k, w)` into Rapier's
/// builder-rotation convention: an axis-angle encoded as a `Vec3` whose
/// direction is the rotation axis and whose magnitude is the rotation angle
/// in radians. This mirrors `Rotation3::scaled_axis_angle()`.
///
/// Returns `(0, 0, 0)` for the identity / near-identity case so that bizzare
/// callers passing `(0,0,0,1)` end up with no rotation rather than NaNs.
pub(crate) fn quat_to_axis_angle(q: Quat) -> Vec3 {
    // angle = 2 * acos(|w|); clamp w to [-1, 1] so acos never sees an OOB value.
    let w = q.w.clamp(-1.0, 1.0);
    let angle = 2.0 * w.acos();
    let s = (1.0 - w * w).sqrt();
    // s tiny ⇒ (near-)identity quaternion; pick zero rotation to stay finite.
    if s < 1e-12 {
        return Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
    }
    let k = angle / s;
    Vec3 {
        x: q.i * k,
        y: q.j * k,
        z: q.k * k,
    }
}
