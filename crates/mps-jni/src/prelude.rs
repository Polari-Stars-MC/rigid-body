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
    FractureModeReport, FractureReplaceReport, GriffithReport, HertzContactReport,
    HohmannTransfer,
    ImpulseJointHandleRaw as JRaw, InteractionGroupsDesc, JeansEscapeLaw,
    JointBuilderHandle as JBH, MinerDamageReport, MolecularForceLaw, MolecularPairReport,
    MaterialProperties, MolecularParticle, MonDGravityLaw, NeuralBoundsDesc, NewtonGravityLaw, Obb,
    PointProjection,
    Prism, PulsarMagneticDipoleLaw, Quat, QuaternionDerivative, QueryFilterDesc,
    RTreeHandle as RTH, RayHit, RigidBodyBuilderHandle as RBH, RigidBodyHandleRaw as RRaw,
    ScalarKalman, ShapeCastHit, ShapeCastOptionsDesc, ShapeDesc, SnCurveReport,
    StressStrainReport,
    SolarWindPressureLaw, Sphere, SphericalShell, Ssv, StressIntensityReport,
    TrajectoryEnvironment, TrajectoryForceReport, Vec3, VoxelBuildStats, VoxelColliderOptions,
    WorldHandle as WH, XrayIrradiationLaw, rigid_body_consume_force_queue,
};
pub(crate) use mps_core::rapier::{
    articulation as ar, balloon as bl, bounds as bo, character_body as cb_, cloth as cl,
    collider as col, compat as com, controller as cc, crbtree as crt, disasters as dis, dop,
    emag as em, error as er, events as ev, fracture as fr, fracture_mesh as fm, granular as gr,
    hair as hr,
    joints as jo, matmech as mm, minecraft as mc, molecular as mol, neural as neu, query as qu,
    rigid_body as rb, rope as rp, rope_knot as rk, rtree as rt, sensor as sz, servo_body as sv,
    soft_body as sb, soft_pipeline as sp, spaceflight as sf, thermo as th, tire_model as tm,
    vehicle as vc, volcano as vol, voxel as vx, world as wo,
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
pub(crate) use std::panic::{AssertUnwindSafe, catch_unwind};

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

/// Copy one value out of a caller-supplied buffer, or report `ERR_NULL_POINTER`.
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
    // SAFETY: non-null, and the caller's contract makes it a live, aligned `T`.
    Some(unsafe { *ptr })
}

pub(crate) fn jb(value: jint) -> Bool {
    Bool((value != 0) as u8)
}
/// Mutable world handle: cast **and** validate the `WorldHandle` magic. A stale
/// (already destroyed) or forged `jlong` yields null instead of a dangling
/// pointer, so the core entry points' existing `world.as_mut()` null-check
/// reports `ERR_NULL_POINTER` instead of dereferencing freed memory.
pub(crate) fn wm(value: jlong) -> *mut WH {
    let ptr = value as isize as *mut WH;
    // SAFETY: `ptr` is null or a pointer previously returned by `world_create`
    // — the provenance contract `WorldHandle::is_valid` documents.
    if unsafe { WH::is_valid(ptr) } {
        ptr
    } else {
        std::ptr::null_mut()
    }
}

/// Const world handle: same magic validation as [`wm`], const flavor.
pub(crate) fn wcp(value: jlong) -> *const WH {
    let ptr = value as isize as *const WH;
    // SAFETY: see [`wm`].
    if unsafe { WH::is_valid(ptr) } {
        ptr
    } else {
        std::ptr::null()
    }
}

/// Entity-id / per-entity collection-index conversion: a **wrapping** cast on
/// purpose. A negative `jint` becomes `u32::MAX` — the established
/// "not found" sentinel — which every core lookup rejects.
pub(crate) fn id_from_jint(value: jint) -> u32 {
    value as u32
}

/// Capacity / count / size conversion: a negative `jint` is invalid, so report
/// `ERR_INVALID_ARGUMENT` and use `0`, the natural "nothing to read/write" answer.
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

/// Failure contract on the Java side: **handles/pointers always return -1 on failure** (0 is a valid handle).
///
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
