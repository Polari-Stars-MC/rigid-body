mod helper;

use crate::helper::{jbytearray_set, jbytearray_to_array};
use ljni::JNIEnv;
use ljni::sys::{jbyte, jbyteArray, jclass, jdouble, jdoubleArray, jint, jlong, jstring};
#[cfg(feature = "anvilkit-bridge")]
use mps_core::rapier::anvilkit as ak;
#[cfg(feature = "anvilkit-bridge")]
use mps_core::rapier::ffi::AnvilKitAppHandle as AKH;
use mps_core::rapier::ffi::{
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
use mps_core::rapier::{
    articulation as ar, balloon as bl, bounds as bo, character_body as cb_, cloth as cl,
    collider as col, compat as com, controller as cc, crbtree as crt, disasters as dis, dop,
    error as er, events as ev, fracture as fr, fracture_mesh as fm, granular as gr, hair as hr,
    joints as jo, matmech as mm, minecraft as mc, molecular as mol, neural as neu, query as qu,
    rigid_body as rb, rope as rp, rope_knot as rk, rtree as rt, sensor as sz, servo_body as sv,
    soft_body as sb, soft_pipeline as sp, spaceflight as sf, thermo as th, tire_model as tm,
    vehicle as vc, volcano as vol, voxel as vx, world as wo,
};
// `ColliderMemHandle` (not rapier's `Collider`) is the opaque built-collider
// type the FFI surface uses — `world_insert_collider` / `collider_destroy_raw` /
// `collider_builder_build` take/return `*mut ColliderMemHandle`.
use mps_core::rapier::ffi::ColliderMemHandle as CB;
// Same for the built rigid body: `*mut RigidBodyMemHandle`.
use mps_core::rapier::ffi::RigidBodyMemHandle as RB;
use mps_ffm as abi;
use std::panic::{AssertUnwindSafe, catch_unwind};

fn to_jlong<T>(value: *mut T) -> jlong {
    value as isize as jlong
}

fn to_jint(value: usize) -> jlong {
    value as jlong
}

fn m<T>(value: jlong) -> *mut T {
    value as isize as *mut T
}

fn cp<T>(value: jlong) -> *const T {
    value as isize as *const T
}

fn p<T>(value: jlong) -> *const T {
    value as isize as *const T
}

fn pm<T>(value: jlong) -> *mut T {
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
fn read_arg<T: Copy>(ptr: *const T) -> Option<T> {
    if ptr.is_null() {
        er::set_error(er::ERR_NULL_POINTER, "null pointer argument");
        return None;
    }
    // SAFETY: non-null, and the caller's contract makes it a live, aligned `T`.
    Some(unsafe { *ptr })
}

fn jb(value: jint) -> Bool {
    Bool((value != 0) as u8)
}
/// Mutable world handle: cast **and** validate the `WorldHandle` magic. A stale
/// (already destroyed) or forged `jlong` yields null instead of a dangling
/// pointer, so the core entry points' existing `world.as_mut()` null-check
/// reports `ERR_NULL_POINTER` instead of dereferencing freed memory.
fn wm(value: jlong) -> *mut WH {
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
fn wcp(value: jlong) -> *const WH {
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
fn id_from_jint(value: jint) -> u32 {
    value as u32
}

/// Capacity / count / size conversion: a negative `jint` is invalid, so report
/// `ERR_INVALID_ARGUMENT` and use `0`, the natural "nothing to read/write" answer.
fn checked_u32_from_jint(value: jint) -> u32 {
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
fn handle_or_fail(value: u64) -> jlong {
    if value == 0 { -1 } else { value as jlong }
}

/// Same as [`handle_or_fail`], for `*mut T`.
fn ptr_or_fail<T>(value: *mut T) -> jlong {
    if value.is_null() { -1 } else { to_jlong(value) }
}

/// Failure contract for the *dense id* family (soft body, balloon, granular, articulation):
/// ids start at 0, so only the `u32::MAX` sentinel means failure and maps to -1.
///
/// [`handle_or_fail`] is the wrong helper here: it treats 0 as failure, which is correct
/// for rapier handles (an `Index` is never 0) but would report the first soft body of a
/// world as a failure that never happened.
fn id_or_fail(value: u32) -> jlong {
    if value == u32::MAX { -1 } else { value as jlong }
}

fn u32_from_jint(value: jint) -> u32 {
    u32::try_from(value).unwrap_or(0)
}

fn v3(x: jdouble, y: jdouble, z: jdouble) -> Vec3 {
    Vec3 { x, y, z }
}

fn qt(i: jdouble, j: jdouble, k: jdouble, w: jdouble) -> Quat {
    Quat { i, j, k, w }
}

fn grp(memberships: jint, filter: jint) -> InteractionGroupsDesc {
    InteractionGroupsDesc {
        memberships: memberships as u32,
        filter: filter as u32,
    }
}

fn aa(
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
fn qfilter(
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

fn shape_type(value: jint) -> u32 {
    u32_from_jint(value)
}

fn body_status(value: jint) -> u32 {
    u32_from_jint(value)
}

fn joint_type(value: jint) -> u32 {
    u32_from_jint(value)
}

fn joint_axis(value: jint) -> u32 {
    u32_from_jint(value)
}

fn kdop_preset(value: jint) -> u32 {
    u32_from_jint(value)
}

fn neural_activation(value: jint) -> u32 {
    u32_from_jint(value)
}

fn voxel_mode(value: jint) -> u32 {
    u32_from_jint(value)
}

fn vec3_to_j_double_array(_env: JNIEnv, vec3: Vec3) -> jdoubleArray {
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

fn quat_to_j_double_array(_env: JNIEnv, quat: Quat) -> jdoubleArray {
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

fn sd(shape_type: jint, a: jdouble, b: jdouble, c: jdouble, d: jdouble) -> ShapeDesc {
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
fn quat_to_axis_angle(q: Quat) -> Vec3 {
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

macro_rules! jni {
    (@ty long) => { jlong };
    (@ty boolean) => { jbyte };
    (@ty byte_array) => { jbyteArray };
    (@ty double) => { jdouble };
    (@ty int) => { jint };
    (@ty void) => { () };
    (@ty double_array) => { jdoubleArray };
    (@ty long_array) => { jlongArray };
    (@ty bool_array) => { jbooleanArray };
    (@ty String) => { jstring };
    // Java-side failure contract: uniformly -1 (0 is a valid handle/index)
    (@default long) => { -1i64 };
    (@default boolean) => { 0 };
    (@default byte_array) => { std::ptr::null_mut() };
    (@default double) => { -1.0f64 };
    (@default int) => { -1i32 };
    (@default void) => { () };
    (@default double_array) => { std::ptr::null_mut() };
    (@default long_array) => { std::ptr::null_mut() };
    (@default bool_array) => { std::ptr::null_mut() };
    (@default String) => { std::ptr::null_mut() };
    ($ret:ident $method:ident ( $($kind:ident $arg:ident),* ) $body:block) => {
        #[unsafe(export_name = concat!(
            "Java_org_polaris2023_mps_MPSNative_",
            stringify!($method)
        ))]
        #[allow(non_snake_case)]
        pub extern "system" fn $method(_env: JNIEnv, _class: jclass, $($arg: jni!(@ty $kind)),*) -> jni!(@ty $ret) {
            match catch_unwind(AssertUnwindSafe(|| $body)) {
                Ok(value) => value,
                Err(_) => {
                    er::set_error(er::ERR_INTERNAL, "internal panic");
                    jni!(@default $ret)
                }
            }
        }
    };
}

macro_rules! jni_e_c {
    // Delegate the shared @ty / @default table to `jni!`, only adding the two
    // extras (`env` / `class`) that `jni_e_c` needs but `jni!` does not provide.
    // Keeps the two macros' type tables in lockstep — see OPTIMIZATION.md §5.A.
    (@ty env) => { JNIEnv };
    (@ty class) => { jclass };
    (@ty $kind:ident) => { jni!(@ty $kind) };
    (@default $kind:ident) => { jni!(@default $kind) };
    ($ret:ident $method:ident ( $($kind:ident $arg:ident),* ) $body:block) => {
        #[unsafe(export_name = concat!(
            "Java_org_polaris2023_mps_MPSNative_",
            stringify!($method)
        ))]
        #[allow(non_snake_case)]
        pub extern "system" fn $method( $($arg: jni_e_c!(@ty $kind)),*) -> jni_e_c!(@ty $ret) {
            match catch_unwind(AssertUnwindSafe(|| $body)) {
                Ok(value) => value,
                Err(_) => {
                    er::set_error(er::ERR_INTERNAL, "internal panic");
                    jni_e_c!(@default $ret)
                }
            }
        }
    };
}

macro_rules! jni_space {
    // Same shape as `jni!`: after the orbit and rigid-body physics merge both go through one Java class,
    // and the export prefix is uniformly `Java_org_polaris2023_mps_MPSNative_`.
    (@ty $kind:ident) => { jni!(@ty $kind) };
    (@default $kind:ident) => { jni!(@default $kind) };
    ($ret:ident $method:ident ( $($kind:ident $arg:ident),* ) $body:block) => {
        #[unsafe(export_name = concat!(
            "Java_org_polaris2023_mps_MPSNative_",
            stringify!($method)
        ))]
        #[allow(non_snake_case)]
        pub extern "system" fn $method(_env: JNIEnv, _class: jclass, $($arg: jni_space!(@ty $kind)),*) -> jni_space!(@ty $ret) {
            match catch_unwind(AssertUnwindSafe(|| $body)) {
                Ok(value) => value,
                Err(_) => {
                    er::set_error(er::ERR_INTERNAL, "internal panic");
                    jni_space!(@default $ret)
                }
            }
        }
    };
}

jni!(int abiVersion(){ abi::abi_version() as jint });
jni!(boolean abiSupportsFfm() { abi::abi_supports_ffm().0 as jbyte });
jni!(boolean abiSupportsJni() { abi::abi_supports_jni().0 as jbyte });
jni!(int abiLastErrorCode() { er::last_error_code() as jint });
jni!(void abiClearLastError() { er::last_error_clear(); });

#[unsafe(export_name = "Java_org_polaris2023_mps_MPSNative_abiLastErrorMessage")]
#[allow(non_snake_case)]
pub extern "system" fn abiLastErrorMessage(env: JNIEnv, _class: jclass) -> jstring {
    catch_unwind(AssertUnwindSafe(|| {
        let ptr = er::last_error_message();
        if ptr.is_null() {
            return std::ptr::null_mut();
        }
        let message = unsafe { std::ffi::CStr::from_ptr(ptr) }
            .to_string_lossy()
            .into_owned();
        env.new_string(message)
            .map(|value| value.as_raw())
            .unwrap_or(std::ptr::null_mut())
    }))
    .unwrap_or(std::ptr::null_mut())
}

// World management
jni!(long worldCreate(double gravity_x, double gravity_y, double gravity_z) { to_jlong(wo::world_create(v3(gravity_x, gravity_y, gravity_z))) });
jni!(long worldCreateWithCollisionMode(double gravity_x, double gravity_y, double gravity_z, int mode) { to_jlong(mps_core::rapier::collision_mode::world_create_with_collision_mode(v3(gravity_x, gravity_y, gravity_z), mode as u32)) });
jni!(boolean worldSetDefaultCollisionMode(long world, int mode) { mps_core::rapier::collision_mode::world_set_default_collision_mode(wm(world), mode as u32).0 as jbyte });
jni!(int worldGetDefaultCollisionMode(long world) { mps_core::rapier::collision_mode::world_get_default_collision_mode(wcp(world)) as jint });
jni!(long worldInsertDefaultCollider(long world, long body, long simple_builder, long compound_builder) { mps_core::rapier::collision_mode::world_insert_default_collider(wm(world), body as u64, cp::<CBH>(simple_builder), cp::<CBH>(compound_builder)) as jlong });
jni!(void worldDestroy(long world) { wo::world_destroy(wm(world)); });
jni!(void worldStep(long world, double delta_seconds) { wo::world_step(wm(world), delta_seconds); });
jni!(boolean worldApplyRuntimeSettings(long world, int solver_iterations, int ccd_substeps, int collision_events, int contact_force_events, int enable_ccd, int enable_sleeping) { wo::world_apply_runtime_settings(wm(world), solver_iterations as u32, ccd_substeps as u32, collision_events as u32, contact_force_events as u32, enable_ccd as u32, enable_sleeping as u32).0 as jbyte });

// Floating-origin auto recenter (see §2): once the pivot body is more than `threshold`
// metres from the world origin, translate every rigid body pose by `-pivot` (velocity/gravity unchanged).
// Returns 1 = performed, with `out_offset` (3×f64 native buffer, 24 bytes) receiving the actual translation;
// 0 = not performed. When it returns 0 the error details are in `abiLastErrorCode`: invalid threshold
// (ERR_INVALID_ARGUMENT), dead pivot handle (ERR_NOT_FOUND), or the world contains
// soft bodies/fluids/granular bodies/is recording (ERR_UNSUPPORTED; no half translation is done).
jni!(int worldAutoRecenter(long world, long pivot, double threshold, long out_offset) {
    unsafe {
        wo::world_auto_recenter(wm(world), pivot as u64, threshold, pm::<Vec3>(out_offset)) as jint
    }
});
jni!(int worldGetPipelineTimings(long world, long out_values, int capacity) { wo::world_get_pipeline_timings(wcp(world), pm::<f64>(out_values), checked_u32_from_jint(capacity)) as jint });
jni!(int worldSetRegionActive(long world, double x, double y, double z, double radius, boolean active) { wo::world_set_region_active(wm(world), v3(x,y,z), radius, if active != 0 { mps_core::rapier::ffi::Bool::TRUE } else { mps_core::rapier::ffi::Bool::FALSE }) as jint });
jni!(boolean worldSetRegionStepInterval(long world, double x, double y, double z, double radius, int interval) { wo::world_set_region_step_interval(wm(world), v3(x,y,z), radius, interval as u32).0 as jbyte });
jni!(int worldWakeRegion(long world, double x, double y, double z, double radius) { wo::world_wake_region(wm(world), v3(x,y,z), radius) as jint });
jni!(boolean worldSetRegionPriority(long world, double x, double y, double z, double radius, int priority) { wo::world_set_region_priority(wm(world), v3(x, y, z), radius, priority).0 as jbyte });
jni!(boolean worldInvalidateRegionIndex(long world) { wo::world_invalidate_region_index(wm(world)).0 as jbyte });
jni!(int worldGetRegionBodyCount(long world, double x, double y, double z, double radius) { wo::world_get_region_body_count(wcp(world), v3(x,y,z), radius) as jint });
jni!(boolean rigidBodySetSimulationDomain(long world, long body, int domain) { wo::rigid_body_set_simulation_domain(wm(world), body as u64, domain as u32).0 as jbyte });
jni!(int worldSetDomainActive(long world, int domain, boolean active) { wo::world_set_domain_active(wm(world), domain as u32, if active != 0 { mps_core::rapier::ffi::Bool::TRUE } else { mps_core::rapier::ffi::Bool::FALSE }) as jint });
jni!(int worldDomainBodyCount(long world, int domain) { wo::world_domain_body_count(wcp(world), domain as u32) as jint });
jni!(int worldAutoFractureFromContactForces(long world, double scale, long out_ids, int out_cap) { fm::world_auto_fracture_from_contact_forces(wm(world), scale, if out_ids == 0 { std::ptr::null_mut() } else { pm::<u32>(out_ids) }, out_cap as u32) as jint });

jni!(void worldSetGravity(long world, double x, double y, double z) { wo::world_set_gravity(wm(world), v3(x, y, z)); });

jni_e_c!(double_array worldGetGravity(env _env, class _class, long world) { vec3_to_j_double_array(_env, wo::world_get_gravity(wcp(world))) });
jni!(void worldGetGravityOut(long world, long out_gravity) { wo::world_get_gravity_out(wcp(world), pm::<Vec3>(out_gravity)); });
jni!(int worldGetRigidBodySetSize(long world) { wo::world_get_rigid_body_set_size(wcp(world)) });
jni!(int worldGetColliderSetSize(long world) { wo::world_get_collider_set_size(wcp(world)) });

jni!(int worldDynamicBodySnapshotCount(long world) { wo::world_dynamic_body_snapshot_count(wcp(world)) as jint });
jni!(int worldDynamicBodySnapshot(long world, long out_handles, long out_values, int capacity) { wo::world_dynamic_body_snapshot(wcp(world),pm::<RRaw>(out_handles),pm::<f64>(out_values),u32_from_jint(capacity)) as jint });
jni!(boolean worldSetIntegrationParameters(long world, double dt, int solver_iterations, int ccd_substeps) { wo::world_set_integration_parameters(wm(world), dt, u32_from_jint(solver_iterations), u32_from_jint(ccd_substeps)).0 as jbyte });
jni!(int worldGetIntegrationParameters(long world, long out_values, int capacity) { wo::world_get_integration_parameters(wcp(world), pm::<f64>(out_values), u32_from_jint(capacity)) as jint });
jni!(int worldBodySnapshotCount(long world) { wo::world_body_snapshot_count(wcp(world)) as jint });
jni!(int worldBodySnapshot(long world, long out_handles, long out_values, int capacity) { wo::world_body_snapshot(wcp(world), pm::<RRaw>(out_handles), pm::<f64>(out_values), u32_from_jint(capacity)) as jint });
jni!(int worldUpdateBodyPoses(long world, long handles, long values, int count, int wake_up) { wo::world_update_body_poses(wm(world), p::<RRaw>(handles), p::<f64>(values), u32_from_jint(count), jb(wake_up)) as jint });
jni!(int worldUpdateBodyVelocities(long world, long handles, long values, int count, int wake_up) { wo::world_update_body_velocities(wm(world), p::<RRaw>(handles), p::<f64>(values), u32_from_jint(count), jb(wake_up)) as jint });

#[cfg(feature = "relative-force")]
jni!(boolean worldSetRelativeForceEnabled(long world, long handle, int enabled, double lx, double ly, double lz) { wo::world_set_relative_force_enabled(wm(world), handle as RRaw, jb(enabled), v3(lx, ly, lz)).0 as jbyte });
#[cfg(feature = "relative-force")]
jni!(boolean worldGetRelativeForceEnabled(long world, long handle) { wo::world_get_relative_force_enabled(wcp(world), handle as RRaw).0 as jbyte });
#[cfg(feature = "relative-force")]
jni_e_c!(double_array worldGetRelativeForceLocalPoint(env _env, class _class, long world, long handle) { vec3_to_j_double_array(_env, wo::world_get_relative_force_local_point(wcp(world), handle as RRaw)) });
#[cfg(feature = "relative-force")]
jni!(boolean worldSetRelativeForceLocalPoint(long world, long handle, double lx, double ly, double lz) { wo::world_set_relative_force_local_point(wm(world), handle as RRaw, v3(lx, ly, lz)).0 as jbyte });
#[cfg(feature = "relative-force")]
jni!(boolean worldRemoveRelativeForce(long world, long handle) { wo::world_remove_relative_force(wm(world), handle as RRaw).0 as jbyte });

// World insertion
jni!(long worldInsertRigidBody(long world, long memory_handle) { handle_or_fail(rb::world_insert_rigid_body(wm(world), m::<RB>(memory_handle)) as u64) });
jni!(boolean worldRemoveRigidBody(long world, long handle, int remove_attached_colliders) { rb::world_remove_rigid_body(wm(world), handle as RRaw, jb(remove_attached_colliders)).0 as jbyte });
jni!(long worldCopyRigidBody(long world, long handle) { handle_or_fail(rb::world_copy_rigid_body(wm(world), handle as RRaw) as u64) });
jni!(void rigidBodyDestroyRaw(long rigid_body) { rb::rigid_body_destroy_raw(m::<RB>(rigid_body)); });
jni!(long worldInsertCollider(long world, long memory_handle) { handle_or_fail(col::world_insert_collider(wm(world), m::<CB>(memory_handle)) as u64) });
jni!(long worldInsertColliderWithParent(long world, long memory_handle, long parent) { handle_or_fail(col::world_insert_collider_with_parent(wm(world), m::<CB>(memory_handle), parent as RRaw) as u64) });
jni!(boolean worldRemoveCollider(long world, long handle, int wake_up) { col::world_remove_collider(wm(world), handle as CRaw, jb(wake_up)).0 as jbyte });
jni!(long worldCopyCollider(long world, long handle)  { handle_or_fail(col::world_copy_collider(wm(world), handle as CRaw) as u64) });
jni!(void colliderDestroyRaw(long collider) { col::collider_destroy_raw(m::<CB>(collider)); });

jni!(long colliderBuilderCreate(int shape_type, double a, double b, double c) { ptr_or_fail(col::collider_builder_create(self::shape_type(shape_type), v3(a, b, c))) });
jni!(long colliderBuilderCreateHalfSpace(double nx, double ny, double nz) { ptr_or_fail(col::collider_builder_create_halfspace(v3(nx, ny, nz))) });
jni_e_c!(long colliderBuilderCreateHeightmap(env _env, class _class, long data, int data_x, int data_y, double scale_x, double scale_y, double scale_z) { ptr_or_fail(col::collider_builder_create_heightmap(p::<f64>(data), u32_from_jint(data_x), u32_from_jint(data_y), Vec3 { x: scale_x, y: scale_y, z: scale_z })) });
// Terrain chunk snapshot -> collider builder (does not attach a rigid body). snapshot is a Java-side Unsafe pinned-memory pointer, length is the actual byte count.
// The material table no longer travels with the chunk: after loading the data pack Java plugs in the shared-memory pointer of the global table (reload calls it again).
jni!(boolean terrainSetGlobalTables(long pointer) {
    (unsafe { mc::set_global_tables(p::<u8>(pointer)) }) as jbyte
});
jni_e_c!(long terrainColliderBuilderCreate(env _env, class _class, long snapshot, int length) {
    if snapshot == 0 || length <= 0 {
        return -1;
    }
    ptr_or_fail(mc::terrain_collider_builder_create(p::<u8>(snapshot), u32_from_jint(length) as usize))
});
jni!(long colliderBuilderCreateEx(int shape_type, double a, double b, double c, double d) { ptr_or_fail(col::collider_builder_create_ex(sd(shape_type, a, b, c, d))) });
jni!(long colliderBuilderCreateSphere(double x, double y, double z, double radius) { ptr_or_fail(col::collider_builder_create_sphere(Sphere { center: v3(x, y, z), radius })) });
jni!(long colliderBuilderCreateObb(double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw) { ptr_or_fail(col::collider_builder_create_obb(Obb {center: v3(cx, cy, cz),half_extents: v3(hx, hy, hz),rotation: qt(qi, qj, qk, qw),})) });
jni!(long colliderBuilderCreateCompoundBoxes(long box_data, int box_count) { ptr_or_fail(col::collider_builder_create_compound_boxes(p::<f64>(box_data), u32_from_jint(box_count))) });
jni_e_c!(long colliderBuilderCreateCompoundBoxesArray(env _env, class _class, double_array box_data, int box_count) {
    let count = match usize::try_from(box_count) {
        Ok(value) => value,
        Err(_) => {
            er::set_error(er::ERR_INVALID_ARGUMENT, "negative compound box count");
            return -1;
        }
    };
    let Some(needed) = count.checked_mul(6) else {
        er::set_error(er::ERR_CAPACITY, "compound box count overflow");
        return -1;
    };
    let Some(values) = crate::helper::jdoublearray_to_array_exact(
        &_env,
        box_data,
        needed,
        "compound box data",
    ) else {
        return -1;
    };
    ptr_or_fail(col::collider_builder_create_compound_boxes(values.as_ptr(), count as u32))
});
jni!(long colliderBuilderCreateConvexHull(long points_xyz, int point_count) { ptr_or_fail(col::collider_builder_create_convex_hull(p::<f64>(points_xyz), u32_from_jint(point_count))) });
jni!(long colliderBuilderCreatePointCloudBounds(long points_xyz, int point_count) { ptr_or_fail(col::collider_builder_create_point_cloud_bounds(p::<f64>(points_xyz), u32_from_jint(point_count))) });
jni!(long colliderBuilderCreateDoubleBv(double a_min_x, double a_min_y, double a_min_z, double a_max_x, double a_max_y, double a_max_z, double b_min_x, double b_min_y, double b_min_z, double b_max_x, double b_max_y, double b_max_z) { ptr_or_fail(col::collider_builder_create_double_bv(aa(a_min_x,a_min_y,a_min_z,a_max_x,a_max_y,a_max_z), aa(b_min_x,b_min_y,b_min_z,b_max_x,b_max_y,b_max_z))) });
jni!(long colliderBuilderCreateSkewedObb(double cx, double cy, double cz, double ax_x, double ax_y, double ax_z, double ay_x, double ay_y, double ay_z, double az_x, double az_y, double az_z) { ptr_or_fail(col::collider_builder_create_skewed_obb(v3(cx,cy,cz), v3(ax_x,ax_y,ax_z), v3(ay_x,ay_y,ay_z), v3(az_x,az_y,az_z))) });
jni!(long colliderBuilderCreateDiscreteObb(long points_xyz, int point_count, int axis) { ptr_or_fail(col::collider_builder_create_discrete_obb(p::<f64>(points_xyz), u32_from_jint(point_count), u32_from_jint(axis))) });
jni!(long colliderBuilderCreateFusedCollapsingBounds(long points_xyz, int point_count, double padding) { ptr_or_fail(col::collider_builder_create_fused_collapsing_bounds(p::<f64>(points_xyz), u32_from_jint(point_count), padding)) });
jni!(long colliderBuilderCreateEdgeBvh(long vertices_xyz, int vertex_count, long edges, int edge_count, double radius) { ptr_or_fail(col::collider_builder_create_edge_bvh(p::<f64>(vertices_xyz), u32_from_jint(vertex_count), p::<u32>(edges), u32_from_jint(edge_count), radius)) });
jni!(long colliderBuilderCreateMedialSpheres(long spheres_xyzw, int sphere_count) { ptr_or_fail(col::collider_builder_create_medial_spheres(p::<f64>(spheres_xyzw), u32_from_jint(sphere_count))) });
jni!(long colliderBuilderCreateCapsule(double ax, double ay, double az, double bx, double by, double bz, double radius) { ptr_or_fail(bo::collider_builder_create_capsule(Capsule { a: v3(ax, ay, az), b: v3(bx, by, bz), radius })) });
jni!(long colliderBuilderCreateSsv(double ax, double ay, double az, double bx, double by, double bz, double radius) { ptr_or_fail(bo::collider_builder_create_ssv(Ssv { a: v3(ax, ay, az), b: v3(bx, by, bz), radius })) });
jni!(long colliderBuilderCreateEllipsoid(double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments) { ptr_or_fail(bo::collider_builder_create_ellipsoid(Ellipsoid { center: v3(cx, cy, cz), radii: v3(rx, ry, rz), rotation: qt(qi, qj, qk, qw), segments: u32_from_jint(segments) })) });
jni!(long colliderBuilderCreatePrism(double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw) { ptr_or_fail(bo::collider_builder_create_prism(Prism { center: v3(cx, cy, cz), radius, half_height, sides: u32_from_jint(sides), rotation: qt(qi, qj, qk, qw) })) });
jni!(long colliderBuilderCreateCylinder(double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw) { ptr_or_fail(bo::collider_builder_create_cylinder(Cylinder { center: v3(cx, cy, cz), radius, half_height, rotation: qt(qi, qj, qk, qw) })) });
jni!(long colliderBuilderCreateSphericalShell(double cx, double cy, double cz, double inner_radius, double outer_radius) { ptr_or_fail(bo::collider_builder_create_spherical_shell(SphericalShell { center: v3(cx, cy, cz), inner_radius, outer_radius })) });
jni!(long colliderBuilderCreateKdop(long points_xyz, int point_count, int preset) { ptr_or_fail(dop::collider_builder_create_kdop(p::<f64>(points_xyz), u32_from_jint(point_count), kdop_preset(preset))) });
jni!(long colliderBuilderCreateFdh(long points_xyz, int point_count, long directions_xyz, int direction_count) { ptr_or_fail(dop::collider_builder_create_fdh(p::<f64>(points_xyz), u32_from_jint(point_count), p::<f64>(directions_xyz), u32_from_jint(direction_count))) });
jni!(long colliderBuilderCreateNeuralBounds(double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count) { ptr_or_fail(neu::collider_builder_create_neural_bounds(NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: u32_from_jint(sample_resolution), hidden_width: u32_from_jint(hidden_width), hidden_layers: u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding,}, p::<f64>(weights), u32_from_jint(weight_count))) });
jni!(long colliderBuilderCreateVoxels(long voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) { ptr_or_fail(vx::collider_builder_create_voxels(p::<u8>(voxels), u32_from_jint(size_x), u32_from_jint(size_y), u32_from_jint(size_z), voxel_size_x, voxel_size_y, voxel_size_z, v3(origin_x, origin_y, origin_z), VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) })) });
jni!(long colliderBuilderCreateVoxelsAuto(long voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int dynamic_body) { ptr_or_fail(vx::collider_builder_create_voxels_auto(p::<u8>(voxels), u32_from_jint(size_x), u32_from_jint(size_y), u32_from_jint(size_z), voxel_size_x, voxel_size_y, voxel_size_z, v3(origin_x, origin_y, origin_z), jb(dynamic_body))) });
jni_e_c!(long colliderBuilderCreateVoxelBytes(env _env, class _class, byte_array voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    // The C ABI receives the array pointer plus the three dimensions and walks
    // `size_x * size_y * size_z` cells, so the length of the copy is the only place the
    // real buffer size is known: a short `byte[]` (or a grid count that overflows) would
    // otherwise be read past its end inside the collider build.
    let Some(needed) = crate::helper::voxel_len(
        u32_from_jint(size_x),
        u32_from_jint(size_y),
        u32_from_jint(size_z),
    ) else {
        er::set_error(er::ERR_CAPACITY, "voxel grid size overflow");
        return -1;
    };
    let Some(values) = crate::helper::jbytearray_to_array_exact(&_env, voxels, needed, "voxel data") else {
        return -1;
    };
    ptr_or_fail(vx::collider_builder_create_voxels(values.as_ptr(), u32_from_jint(size_x), u32_from_jint(size_y), u32_from_jint(size_z), voxel_size_x, voxel_size_y, voxel_size_z, v3(origin_x, origin_y, origin_z), VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) }))
});
jni_e_c!(long colliderBuilderCreateVoxelBytesAuto(env _env, class _class, byte_array voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int dynamic_body) {
    // Same length contract as `colliderBuilderCreateVoxelBytes`.
    let Some(needed) = crate::helper::voxel_len(
        u32_from_jint(size_x),
        u32_from_jint(size_y),
        u32_from_jint(size_z),
    ) else {
        er::set_error(er::ERR_CAPACITY, "voxel grid size overflow");
        return -1;
    };
    let Some(values) = crate::helper::jbytearray_to_array_exact(&_env, voxels, needed, "voxel data") else {
        return -1;
    };
    ptr_or_fail(vx::collider_builder_create_voxels_auto(values.as_ptr(), u32_from_jint(size_x), u32_from_jint(size_y), u32_from_jint(size_z), voxel_size_x, voxel_size_y, voxel_size_z, v3(origin_x, origin_y, origin_z), jb(dynamic_body)))
});
jni!(long colliderBuilderCreateVoxelAabb(double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    ptr_or_fail(vx::collider_builder_create_voxel_aabb(
        aa(min_x, min_y, min_z, max_x, max_y, max_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) }
    ))
});
jni!(long colliderBuilderCreateVoxelAabbAuto(double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, int dynamic_body) {
    ptr_or_fail(vx::collider_builder_create_voxel_aabb_auto(
        aa(min_x, min_y, min_z, max_x, max_y, max_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        jb(dynamic_body)
    ))
});
jni!(long colliderBuilderCreateVoxelObb(double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    ptr_or_fail(vx::collider_builder_create_voxel_obb(
        Obb { center: v3(cx, cy, cz), half_extents: v3(hx, hy, hz), rotation: qt(qi, qj, qk, qw) },
        voxel_size_x, voxel_size_y, voxel_size_z,
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) }
    ))
});
jni!(long colliderBuilderCreateVoxelObbAuto(double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, double voxel_size_x, double voxel_size_y, double voxel_size_z, int dynamic_body) {
    ptr_or_fail(vx::collider_builder_create_voxel_obb_auto(
        Obb { center: v3(cx, cy, cz), half_extents: v3(hx, hy, hz), rotation: qt(qi, qj, qk, qw) },
        voxel_size_x, voxel_size_y, voxel_size_z,
        jb(dynamic_body)
    ))
});
jni!(void voxelBuildStats(long voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit, long out_stats) {
    let stats = vx::voxel_build_stats(
        p::<u8>(voxels),
        u32_from_jint(size_x),
        u32_from_jint(size_y),
        u32_from_jint(size_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        v3(origin_x, origin_y, origin_z),
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) },
    );
    if let Some(out) = unsafe { pm::<VoxelBuildStats>(out_stats).as_mut() } { *out = stats; }
});
jni!(void voxelAabbBuildStats(double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit, long out_stats) {
    let stats = vx::voxel_aabb_build_stats(
        aa(min_x, min_y, min_z, max_x, max_y, max_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) },
    );
    if let Some(out) = unsafe { pm::<VoxelBuildStats>(out_stats).as_mut() } { *out = stats; }
});
jni!(void voxelObbBuildStats(double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit, long out_stats) {
    let stats = vx::voxel_obb_build_stats(
        Obb { center: v3(cx, cy, cz), half_extents: v3(hx, hy, hz), rotation: qt(qi, qj, qk, qw) },
        voxel_size_x, voxel_size_y, voxel_size_z,
        VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) },
    );
    if let Some(out) = unsafe { pm::<VoxelBuildStats>(out_stats).as_mut() } { *out = stats; }
});

jni!(void colliderBuilderSetTranslation(long builder, double x, double y, double z) { col::collider_builder_set_translation(m::<CBH>(builder), v3(x, y, z)); });
jni!(void colliderBuilderSetRotation(long builder, double qi, double qj, double qk, double qw) {
    // Rapier's builder-level `set_rotation` consumes an axis-angle `Vec3`,
    // but Java/ColliderBody callers pass a unit quaternion (i, j, k, w).
    // Convert quaternion → axis-angle (axis * angle) here so the existing
    // FFI `collider_builder_set_rotation(builder, Vec3)` can be reused and
    // Java keeps its (x, y, z, w) quaternion signature — see SKILL §FFI.
    col::collider_builder_set_rotation(m::<CBH>(builder), quat_to_axis_angle(qt(qi, qj, qk, qw)))
});
jni!(void colliderBuilderSetPose(long builder, double x, double y, double z, double qi, double qj, double qk, double qw) { col::collider_builder_set_pose(m::<CBH>(builder), v3(x, y, z), qt(qi, qj, qk, qw)); });
jni!(void colliderBuilderSetSensor(long builder, int sensor) { col::collider_builder_set_sensor(m::<CBH>(builder), jb(sensor)); });
jni!(void colliderBuilderSetFriction(long builder, double friction) { col::collider_builder_set_friction(m::<CBH>(builder), friction); });
jni!(void colliderBuilderSetRestitution(long builder, double restitution) { col::collider_builder_set_restitution(m::<CBH>(builder), restitution); });
jni!(void colliderBuilderSetContactSkin(long builder, double skin) { col::collider_builder_set_contact_skin(m::<CBH>(builder), skin); });
jni!(void colliderBuilderSetDensity(long builder, double density) { col::collider_builder_set_density(m::<CBH>(builder), density); });
jni!(void colliderBuilderSetCollisionGroups(long builder, int memberships, int filter) { col::collider_builder_set_collision_groups(m::<CBH>(builder), grp(memberships, filter)); });
jni!(void colliderBuilderSetSolverGroups(long builder, int memberships, int filter) { col::collider_builder_set_solver_groups(m::<CBH>(builder), grp(memberships, filter)); });
jni!(void colliderBuilderSetActiveEvents(long builder, int bits) { col::collider_builder_set_active_events(m::<CBH>(builder), bits as u32); });
jni!(void colliderBuilderSetActiveHooks(long builder, int bits) { col::collider_builder_set_active_hooks(m::<CBH>(builder), bits as u32); });
jni!(void colliderBuilderSetContactForceEventThreshold(long builder, double threshold) { col::collider_builder_set_contact_force_event_threshold(m::<CBH>(builder), threshold); });

jni!(long colliderBuilderBuild(long builder) { ptr_or_fail(col::collider_builder_build(m::<CBH>(builder))) });

// In-place voxel editing: update the geometry of an already inserted voxel collider in place; the handle is unchanged.
// Flipping a single cell matches Minecraft dig/place one block best; bulk overwrite serves chunk reloads.
// Both functions require the collider to have been created by collider_builder_create_voxel* (the world
// keeps the source grid internally); otherwise they return false and report ERR_UNSUPPORTED.
jni!(boolean colliderVoxelEdit(long world, long handle, int x, int y, int z, int solid) {
    vx::collider_voxel_edit(wm(world), handle as CRaw, x as i64, y as i64, z as i64, solid).0 as jbyte
});
jni_e_c!(boolean colliderSetVoxels(env _env, class _class, long world, long handle, byte_array voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    // Same length contract as `colliderBuilderCreateVoxelBytes`: the in-place update
    // walks `size_x * size_y * size_z` cells of the pointer it is handed.
    let Some(needed) = crate::helper::voxel_len(
        u32_from_jint(size_x),
        u32_from_jint(size_y),
        u32_from_jint(size_z),
    ) else {
        er::set_error(er::ERR_CAPACITY, "voxel grid size overflow");
        return 0;
    };
    let Some(values) = crate::helper::jbytearray_to_array_exact(&_env, voxels, needed, "voxel data") else {
        return 0;
    };
    vx::collider_set_voxels(
        wm(world),
        handle as CRaw,
        values.as_ptr(),
        u32_from_jint(size_x),
        u32_from_jint(size_y),
        u32_from_jint(size_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        v3(origin_x, origin_y, origin_z),
        shape_type(mode),
        dynamic_body,
        u32_from_jint(small_voxel_limit),
        u32_from_jint(mesh_voxel_limit),
    ).0 as jbyte
});

// Ray picking: cast a ray at a single voxel collider and look up the hit voxel (ix,iy,iz).
// out_block is the address of a caller-allocated 56-byte buffer (VoxelCoord C layout).
jni!(boolean colliderVoxelRayPick(long world, long collider, double ox, double oy, double oz, double dx, double dy, double dz, double max_toi, int solid, long out_block) {
    vx::collider_voxel_ray_pick(
        wm(world),
        collider as CRaw,
        v3(ox, oy, oz),
        v3(dx, dy, dz),
        max_toi,
        jb(solid),
        out_block as *mut vx::VoxelCoord,
    ).0 as jbyte
});
jni!(boolean colliderVoxelCellAtPoint(long world, long collider, double px, double py, double pz, long out_block) {
    vx::collider_voxel_cell_at_point(
        wm(world),
        collider as CRaw,
        v3(px, py, pz),
        out_block as *mut vx::VoxelCoord,
    ).0 as jbyte
});

// Read whether a single voxel cell is solid (the read counterpart of collider_voxel_edit).
// out_solid is a caller-allocated 1-byte address that a Java `boolean` can be written to.
jni!(boolean colliderVoxelGet(long world, long collider, int x, int y, int z, long out_solid) {
    vx::collider_voxel_read_cell(
        wm(world),
        collider as CRaw,
        x as i64, y as i64, z as i64,
        out_solid as *mut u8,
    ).0 as jbyte
});

jni!(void colliderBuilderDestroy(long builder) { col::collider_builder_destroy(m::<CBH>(builder)); });

jni_e_c!(double_array colliderGetTranslation(env _env, class _class, long world, long handle) { vec3_to_j_double_array(_env, col::collider_get_translation(wcp(world), handle as CRaw)) });
jni_e_c!(double_array colliderGetRotation(env _env, class _class, long world, long handle) { quat_to_j_double_array(_env, col::collider_get_rotation(wcp(world), handle as CRaw)) });
jni!(void colliderGetTranslationOut(long world, long handle, long out_translation) { col::collider_get_translation_out(wcp(world), handle as CRaw, pm::<Vec3>(out_translation)); });
jni!(void colliderGetRotationOut(long world, long handle, long out_rotation) { col::collider_get_rotation_out(wcp(world), handle as CRaw, pm::<Quat>(out_rotation)); });
jni!(long colliderGetShapeSize(long world, long handle) { to_jint(col::collider_get_shape_count(wcp(world), handle as CRaw)) });

jni!(boolean colliderSetPose(long world, long handle, double x, double y, double z, double qi, double qj, double qk, double qw) { col::collider_set_pose(wm(world), handle as CRaw, v3(x, y, z), qt(qi, qj, qk, qw)).0 as jbyte });
jni!(boolean colliderSetTranslation(long world, long handle, double x, double y, double z) { col::collider_set_translation(wm(world), handle as CRaw, v3(x, y, z)).0 as jbyte });
jni!(boolean colliderSetRotation(long world, long handle, double qi, double qj, double qk, double qw) { col::collider_set_rotation(wm(world), handle as CRaw, qt(qi, qj, qk, qw)).0 as jbyte });
jni!(boolean colliderSetSensor(long world, long handle, int sensor) { col::collider_set_sensor(wm(world), handle as CRaw, jb(sensor)).0 as jbyte });
jni!(boolean colliderSetFriction(long world, long handle, double friction) { col::collider_set_friction(wm(world), handle as CRaw, friction).0 as jbyte });
jni!(boolean colliderSetFrictionCombineRule(long world, long handle, int rule) { col::collider_set_friction_combine_rule(wm(world), handle as CRaw, u32_from_jint(rule)).0 as jbyte });
jni!(boolean colliderSetRestitution(long world, long handle, double restitution) { col::collider_set_restitution(wm(world), handle as CRaw, restitution).0 as jbyte });
jni!(boolean colliderSetRestitutionCombineRule(long world, long handle, int rule) { col::collider_set_restitution_combine_rule(wm(world), handle as CRaw, u32_from_jint(rule)).0 as jbyte });
jni!(boolean colliderSetCollisionGroups(long world, long handle, int memberships, int filter) { col::collider_set_collision_groups(wm(world), handle as CRaw, grp(memberships, filter)).0 as jbyte });
jni!(boolean colliderSetSolverGroups(long world, long handle, int memberships, int filter) { col::collider_set_solver_groups(wm(world), handle as CRaw, grp(memberships, filter)).0 as jbyte });
jni!(boolean colliderSetActiveEvents(long world, long handle, int bits) { col::collider_set_active_events(wm(world), handle as CRaw, bits as u32).0 as jbyte });
jni!(boolean colliderSetActiveHooks(long world, long handle, int bits) { col::collider_set_active_hooks(wm(world), handle as CRaw, bits as u32).0 as jbyte });
jni!(boolean colliderSetContactForceEventThreshold(long world, long handle, double threshold) { col::collider_set_contact_force_event_threshold(wm(world), handle as CRaw, threshold).0 as jbyte });
jni!(double colliderGetDensity(long world, long handle) { col::collider_get_density(wcp(world), handle as CRaw) });

jni!(long rigidBodyBuilderCreate(int status) { ptr_or_fail(rb::rigid_body_builder_create(body_status(status))) });

jni!(void rigidBodyBuilderSetTranslation(long builder, double x, double y, double z) { rb::rigid_body_builder_set_translation(m::<RBH>(builder), v3(x, y, z)); });
jni!(void rigidBodyBuilderSetRotation(long builder, double x, double y, double z) { rb::rigid_body_builder_set_rotation(m::<RBH>(builder), v3(x, y, z)); });
jni!(void rigidBodyBuilderSetPose(long builder, double x, double y, double z, double qi, double qj, double qk, double qw) { rb::rigid_body_builder_set_pose(m::<RBH>(builder), v3(x, y, z), qt(qi, qj, qk, qw)); });
jni!(void rigidBodyBuilderSetAdditionalMassProperties(long builder, double cx, double cy, double cz, double mass, double lx, double ly, double lz) { rb::rigid_body_builder_set_additional_mass_properties(m::<RBH>(builder), v3(cx, cy, cz), mass, v3(lx, ly, lz)); });
jni!(void rigidBodyBuilderSetLinvel(long builder, double x, double y, double z) { rb::rigid_body_builder_set_linvel(m::<RBH>(builder), v3(x, y, z)); });
jni!(void rigidBodyBuilderSetAngvel(long builder, double x, double y, double z) { rb::rigid_body_builder_set_angvel(m::<RBH>(builder), v3(x, y, z)); });
jni!(void rigidBodyBuilderSetGravityScale(long builder, double value) { rb::rigid_body_builder_set_gravity_scale(m::<RBH>(builder), value); });
jni!(void rigidBodyBuilderSetLinearDamping(long builder, double value) { rb::rigid_body_builder_set_linear_damping(m::<RBH>(builder), value); });
jni!(void rigidBodyBuilderSetAngularDamping(long builder, double value) { rb::rigid_body_builder_set_angular_damping(m::<RBH>(builder), value); });
jni!(void rigidBodyBuilderSetCanSleep(long builder, int value) { rb::rigid_body_builder_set_can_sleep(m::<RBH>(builder), jb(value)); });
jni!(void rigidBodyBuilderSetEnabledRotations(long builder, int x, int y, int z) { rb::rigid_body_builder_set_enabled_rotations(m::<RBH>(builder), jb(x), jb(y), jb(z)); });
jni!(void rigidBodyBuilderSetUserData(long builder, long low, long high) { rb::rigid_body_builder_set_user_data(m::<RBH>(builder), low as u64, high as u64); });
jni!(void rigidBodyBuilderSetAdditionalMass(long builder, double mass) { rb::rigid_body_builder_set_additional_mass(m::<RBH>(builder), mass); });

jni!(long rigidBodyBuilderBuild(long builder) { ptr_or_fail(rb::rigid_body_builder_build(m::<RBH>(builder))) });

jni!(void rigidBodyBuilderDestroy(long builder) { rb::rigid_body_builder_destroy(m::<RBH>(builder)); });

jni!(int rigidBodyGetStatus(long world, long handle) { rb::rigid_body_get_status(wcp(world), handle as RRaw) as jint });
jni!(boolean rigidBodySetStatus(long world, long handle, int status, int wake_up) { rb::rigid_body_set_status(wm(world), handle as RRaw, body_status(status), jb(wake_up)).0 as jbyte });

jni_e_c!(double_array rigidBodyGetTranslation(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_translation(wcp(world), body as RRaw)) });
jni_e_c!(double_array rigidBodyGetRotation(env _env, class _class, long world, long body) { quat_to_j_double_array(_env, rb::rigid_body_get_rotation(wcp(world), body as RRaw)) });
jni!(void rigidBodyGetTranslationOut(long world, long body, long out_translation) { rb::rigid_body_get_translation_out(wcp(world), body as RRaw, pm::<Vec3>(out_translation)); });
jni!(void rigidBodyGetRotationOut(long world, long body, long out_rotation) { rb::rigid_body_get_rotation_out(wcp(world), body as RRaw, pm::<Quat>(out_rotation)); });
jni!(boolean rigidBodySetPose(long world, long body, double x, double y, double z, double qi, double qj, double qk, double qw, int wake_up) { rb::rigid_body_set_pose(wm(world), body as RRaw, v3(x, y, z), qt(qi, qj, qk, qw), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodySetTranslation(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_set_translation(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodySetNextKinematicPosition(long world, long body, double x, double y, double z) { rb::rigid_body_set_next_kinematic_position(wm(world), body as RRaw, v3(x, y, z)).0 as jbyte });
jni!(boolean rigidBodySetRotation(long world, long body, double qi, double qj, double qk, double qw, int wake_up) { rb::rigid_body_set_rotation(wm(world), body as RRaw, qt(qi, qj, qk, qw), jb(wake_up)).0 as jbyte });
jni!(double rigidBodyGetMass(long world, long body) { rb::rigid_body_get_mass(wm(world), body as RRaw) });
jni_e_c!(double_array rigidBodyGetForce(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_force(wcp(world), body as RRaw)) });
jni_e_c!(double_array rigidBodyGetLinvel(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_linvel(wcp(world), body as RRaw)) });
jni!(void rigidBodyGetLinvelOut(long world, long body, long out_linvel) { rb::rigid_body_get_linvel_out(wcp(world), body as RRaw, pm::<Vec3>(out_linvel)); });
jni!(boolean rigidBodySetLinvel(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_set_linvel(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni_e_c!(double_array rigidBodyGetAngvel(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_angvel(wcp(world), body as RRaw)) });
jni!(void rigidBodyGetAngvelOut(long world, long body, long out_angvel) { rb::rigid_body_get_angvel_out(wcp(world), body as RRaw, pm::<Vec3>(out_angvel)); });
jni!(boolean rigidBodySetAngvel(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_set_angvel(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyAddForce(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_add_force(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyAddForceAtPoint(long world, long body, double x, double y, double z, double px, double py, double pz, int wake_up) { rb::rigid_body_add_force_at_point(wm(world), body as RRaw, v3(x, y, z), v3(px, py, pz), jb(wake_up)).0 as jbyte });
#[cfg(feature = "relative-force")]
jni!(boolean rigidBodyAddForceAtLocalPoint(long world, long body, double x, double y, double z, double lx, double ly, double lz, int wake_up) { rb::rigid_body_add_force_at_local_point(wm(world), body as RRaw, v3(x, y, z), v3(lx, ly, lz), jb(wake_up)).0 as jbyte });
#[cfg(feature = "relative-force")]
jni!(boolean rigidBodyAddTorqueAtLocalPoint(long world, long body, double x, double y, double z, double lx, double ly, double lz, int wake_up) { rb::rigid_body_add_torque_at_local_point(wm(world), body as RRaw, v3(x, y, z), v3(lx, ly, lz), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyResetForce(long world, long body, int wake_up) { rb::rigid_body_reset_force(wm(world), body as RRaw, jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyAddTorque(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_add_torque(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyResetTorque(long world, long body, int wake_up) { rb::rigid_body_reset_torque(wm(world), body as RRaw, jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyApplyImpulse(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_apply_impulse(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyApplyTorqueImpulse(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_apply_torque_impulse(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyEnableCcd(long world, long body, int enabled) { rb::rigid_body_enable_ccd(wm(world), body as RRaw, jb(enabled)).0 as jbyte });
jni!(boolean rigidBodySleep(long world, long body) { rb::rigid_body_sleep(wm(world), body as RRaw).0 as jbyte });
jni!(boolean rigidBodyWakeUp(long world, long body, int strong) { rb::rigid_body_wake_up(wm(world), body as RRaw, jb(strong)).0 as jbyte });
jni!(boolean rigidBodyIsSleeping(long world, long body) { rb::rigid_body_is_sleeping(wcp(world), body as RRaw).0 as jbyte });
jni!(boolean rigidBodySetSleep(long world, long body) { rb::rigid_body_sleep(wm(world), body as RRaw).0 as jbyte });
jni!(boolean rigidBodySetWakeUp(long world, long body, int strong) { rb::rigid_body_wake_up(wm(world), body as RRaw, jb(strong)).0 as jbyte });
jni!(boolean rigidBodyGetIsSleeping(long world, long body) { rb::rigid_body_is_sleeping(wcp(world), body as RRaw).0 as jbyte });

macro_rules! query_filter_args {
    ($flags:ident,$memberships:ident,$filter:ident,$use_groups:ident,$exclude_collider:ident,$use_exclude_collider:ident,$exclude_rigid_body:ident,$use_exclude_rigid_body:ident) => {
        qfilter(
            $flags,
            $memberships,
            $filter,
            $use_groups,
            $exclude_collider,
            $use_exclude_collider,
            $exclude_rigid_body,
            $use_exclude_rigid_body,
        )
    };
}

jni!(long queryCastRay(long world, double ox, double oy, double oz, double dx, double dy, double dz, double max_toi, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let world_ptr = wcp(world);
    if world_ptr.is_null() {
        er::set_error(er::ERR_NULL_POINTER, "world is null");
        return -1;
    }
    let filter_desc = query_filter_args!(flags, memberships, filter, use_groups, exclude_collider, use_exclude_collider, exclude_rigid_body, use_exclude_rigid_body);
    let hit = qu::query_cast_ray(world_ptr, v3(ox, oy, oz), v3(dx, dy, dz), max_toi, jb(solid), filter_desc);
    if out_hit != 0
        && let Some(out) = unsafe { pm::<RayHit>(out_hit).as_mut() } {
            *out = hit;
        }
    handle_or_fail(hit.collider as u64)
});

jni!(int queryCastRays(long world, long rays, int ray_count, double max_toi, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hits, int capacity) {
    qu::query_cast_rays(wcp(world), p::<f64>(rays), u32_from_jint(ray_count), max_toi, jb(solid), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<RayHit>(out_hits), u32_from_jint(capacity)) as jint
});

jni!(long queryProjectPoint(long world, double x, double y, double z, double max_dist, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_projection) {
    let mut collider: CRaw = 0;
    let projection = qu::query_project_point(wcp(world), v3(x, y, z), max_dist, jb(solid), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), &mut collider as *mut CRaw);
    if let Some(out) = unsafe { pm::<PointProjection>(out_projection).as_mut() } { *out = projection; }
    handle_or_fail(collider as u64)
});
// Phase 5h: fill in JNI for the query *_out variants (bind query_cast_ray_out / query_project_point_out / query_cast_shape_out directly)
jni!(long queryCastRayOut(long world, double ox, double oy, double oz, double dx, double dy, double dz, double max_toi, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let world_ptr = wcp(world);
    if world_ptr.is_null() { er::set_error(er::ERR_NULL_POINTER, "world is null"); return -1; }
    let filter_desc = query_filter_args!(flags, memberships, filter, use_groups, exclude_collider, use_exclude_collider, exclude_rigid_body, use_exclude_rigid_body);
    let hit = qu::query_cast_ray_out(world_ptr, v3(ox, oy, oz), v3(dx, dy, dz), max_toi, jb(solid), filter_desc, pm::<RayHit>(out_hit));
    handle_or_fail(hit as u64)
});
jni!(long queryProjectPointOut(long world, double x, double y, double z, double max_dist, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_collider, long out_projection) {
    let world_ptr = wcp(world);
    if world_ptr.is_null() { er::set_error(er::ERR_NULL_POINTER, "world is null"); return -1; }
    let filter_desc = query_filter_args!(flags, memberships, filter, use_groups, exclude_collider, use_exclude_collider, exclude_rigid_body, use_exclude_rigid_body);
    let collider = qu::query_project_point_out(world_ptr, v3(x, y, z), max_dist, jb(solid), filter_desc, pm::<CRaw>(out_collider), pm::<PointProjection>(out_projection));
    handle_or_fail(collider as u64)
});
jni!(long queryCastShapeOut(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double qi, double qj, double qk, double qw, double vx, double vy, double vz, double max_toi, double target_distance, int stop_at_penetration, int compute_impact_geometry_on_penetration, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let hit = qu::query_cast_shape_out(wcp(world), sd(shape_type, a, b, c, d), v3(tx,ty,tz), qt(qi,qj,qk,qw), v3(vx,vy,vz), ShapeCastOptionsDesc { max_time_of_impact: max_toi, target_distance, stop_at_penetration: jb(stop_at_penetration), compute_impact_geometry_on_penetration: jb(compute_impact_geometry_on_penetration) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<ShapeCastHit>(out_hit));
    handle_or_fail(hit as u64)
});

jni!(int queryIntersectPointCount(long world, double x, double y, double z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_point_count(wcp(world), v3(x, y, z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectAabbCount(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_aabb_count(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectObb(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    qu::query_intersect_obb(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectSphere(long world, double cx, double cy, double cz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    qu::query_intersect_sphere(wcp(world), Sphere { center: v3(cx,cy,cz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Phase 5g: fill in JNI for the query_intersect family (sphere_all / *_count / *_count_all / *_counts / aabb / obb / rigid_bodies)
jni!(int queryIntersectSphereAll(long world, double cx, double cy, double cz, double radius, long out_handles, int capacity) {
    qu::query_intersect_sphere_all(wcp(world), Sphere { center: v3(cx,cy,cz), radius }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectSphereCount(long world, double cx, double cy, double cz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_sphere_count(wcp(world), Sphere { center: v3(cx,cy,cz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectSphereCountAll(long world, double cx, double cy, double cz, double radius) {
    qu::query_intersect_sphere_count_all(wcp(world), Sphere { center: v3(cx,cy,cz), radius }) as jint
});
jni!(int queryIntersectSphereCounts(long world, long spheres, int queryCount, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_counts, int capacity) {
    qu::query_intersect_sphere_counts(wcp(world), p::<Sphere>(spheres), u32_from_jint(queryCount), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<u32>(out_counts), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectAabb(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    qu::query_intersect_aabb(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectAabbCountAll(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) {
    qu::query_intersect_aabb_count_all(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z)) as jint
});
jni!(int queryIntersectAabbCounts(long world, long aabbs, int queryCount, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_counts, int capacity) {
    qu::query_intersect_aabb_counts(wcp(world), p::<AabbDesc>(aabbs), u32_from_jint(queryCount), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<u32>(out_counts), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectAabbRigidBodyCountAll(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) {
    qu::query_intersect_aabb_rigid_body_count_all(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z)) as jint
});
jni!(int queryIntersectAabbRigidBodiesAll(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, long out_handles, int capacity) {
    qu::query_intersect_aabb_rigid_bodies_all(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), pm::<RRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Phase 5j: fill in JNI for the non-_all compat aabb_rigid_body variants
jni!(int queryIntersectAabbRigidBodyCount(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    com::query_intersect_aabb_rigid_body_count(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectAabbRigidBodies(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    com::query_intersect_aabb_rigid_bodies(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<RRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectObbCount(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_obb_count(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectObbCountAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw) {
    qu::query_intersect_obb_count_all(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }) as jint
});
jni!(int queryIntersectObbCounts(long world, long obbs, int queryCount, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_counts, int capacity) {
    qu::query_intersect_obb_counts(wcp(world), p::<Obb>(obbs), u32_from_jint(queryCount), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<u32>(out_counts), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectObbAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, long out_handles, int capacity) {
    qu::query_intersect_obb_all(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

// Phase 5i: complete JNI for the bounds/neural geometry intersection family (capsule/ssv/ellipsoid/prism/cylinder/spherical_shell/neural_bounds)
// Capsule
jni!(int queryIntersectCapsuleCount(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_capsule_count(wcp(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectCapsuleCountAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius) {
    bo::query_intersect_capsule_count_all(wcp(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }) as jint
});
jni!(int queryIntersectCapsule(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_capsule(wcp(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectCapsuleAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, long out_handles, int capacity) {
    bo::query_intersect_capsule_all(wcp(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Ssv
jni!(int queryIntersectSsvCount(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_ssv_count(wcp(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectSsvCountAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius) {
    bo::query_intersect_ssv_count_all(wcp(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }) as jint
});
jni!(int queryIntersectSsv(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_ssv(wcp(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectSsvAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, long out_handles, int capacity) {
    bo::query_intersect_ssv_all(wcp(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Ellipsoid
jni!(int queryIntersectEllipsoidCount(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_ellipsoid_count(wcp(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: u32_from_jint(segments) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectEllipsoidCountAll(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments) {
    bo::query_intersect_ellipsoid_count_all(wcp(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: u32_from_jint(segments) }) as jint
});
jni!(int queryIntersectEllipsoid(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_ellipsoid(wcp(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: u32_from_jint(segments) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectEllipsoidAll(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments, long out_handles, int capacity) {
    bo::query_intersect_ellipsoid_all(wcp(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: u32_from_jint(segments) }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Prism
jni!(int queryIntersectPrismCount(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_prism_count(wcp(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectPrismCountAll(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw) {
    bo::query_intersect_prism_count_all(wcp(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }) as jint
});
jni!(int queryIntersectPrism(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_prism(wcp(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectPrismAll(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw, long out_handles, int capacity) {
    bo::query_intersect_prism_all(wcp(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Cylinder
jni!(int queryIntersectCylinderCount(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_cylinder_count(wcp(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectCylinderCountAll(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw) {
    bo::query_intersect_cylinder_count_all(wcp(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }) as jint
});
jni!(int queryIntersectCylinder(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_cylinder(wcp(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectCylinderAll(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw, long out_handles, int capacity) {
    bo::query_intersect_cylinder_all(wcp(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// SphericalShell
jni!(int queryIntersectSphericalShellCount(long world, double cx, double cy, double cz, double inner_radius, double outer_radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_spherical_shell_count(wcp(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectSphericalShellCountAll(long world, double cx, double cy, double cz, double inner_radius, double outer_radius) {
    bo::query_intersect_spherical_shell_count_all(wcp(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }) as jint
});
jni!(int queryIntersectSphericalShell(long world, double cx, double cy, double cz, double inner_radius, double outer_radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_spherical_shell(wcp(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectSphericalShellAll(long world, double cx, double cy, double cz, double inner_radius, double outer_radius, long out_handles, int capacity) {
    bo::query_intersect_spherical_shell_all(wcp(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// NeuralBounds
jni!(int queryIntersectNeuralBoundsCount(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    neu::query_intersect_neural_bounds_count(wcp(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: u32_from_jint(sample_resolution), hidden_width: u32_from_jint(hidden_width), hidden_layers: u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), u32_from_jint(weight_count), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectNeuralBoundsCountAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count) {
    neu::query_intersect_neural_bounds_count_all(wcp(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: u32_from_jint(sample_resolution), hidden_width: u32_from_jint(hidden_width), hidden_layers: u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), u32_from_jint(weight_count)) as jint
});
jni!(int queryIntersectNeuralBounds(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    neu::query_intersect_neural_bounds(wcp(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: u32_from_jint(sample_resolution), hidden_width: u32_from_jint(hidden_width), hidden_layers: u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), u32_from_jint(weight_count), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectNeuralBoundsAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count, long out_handles, int capacity) {
    neu::query_intersect_neural_bounds_all(wcp(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: u32_from_jint(sample_resolution), hidden_width: u32_from_jint(hidden_width), hidden_layers: u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), u32_from_jint(weight_count), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectVoxelAabb(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    vx::query_intersect_voxel_aabb(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectVoxelAabbCount(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    vx::query_intersect_voxel_aabb_count(wcp(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectVoxelObb(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    vx::query_intersect_voxel_obb(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectVoxelObbCount(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    vx::query_intersect_voxel_obb_count(wcp(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(long queryCastShape(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double qi, double qj, double qk, double qw, double vx, double vy, double vz, double max_toi, double target_distance, int stop_at_penetration, int compute_impact_geometry_on_penetration, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let hit = qu::query_cast_shape(
        wcp(world),
        sd(shape_type, a, b, c, d),
        v3(tx,ty,tz),
        qt(qi,qj,qk,qw),
        v3(vx,vy,vz),
        ShapeCastOptionsDesc { max_time_of_impact: max_toi, target_distance, stop_at_penetration: jb(stop_at_penetration), compute_impact_geometry_on_penetration: jb(compute_impact_geometry_on_penetration) },
        query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body),
    );
    if let Some(out) = unsafe { pm::<ShapeCastHit>(out_hit).as_mut() } { *out = hit; }
    handle_or_fail(hit.collider as u64)
});

jni!(int neuralBoundsRequiredWeightCount(int hidden_width, int hidden_layers) {
    neu::neural_bounds_required_weight_count(u32_from_jint(hidden_width), u32_from_jint(hidden_layers)) as jint
});

jni!(long worldInsertDynamicCuboids(long world, double x, double y, double z, double qi, double qj, double qk, double qw, double lvx, double lvy, double lvz, long cuboids, int cuboid_count, double density, double friction, double restitution, int collision_memberships, int collision_filter, int solver_memberships, int solver_filter) {
    handle_or_fail(com::world_insert_dynamic_cuboids(wm(world), v3(x,y,z), qt(qi,qj,qk,qw), v3(lvx,lvy,lvz), p::<f64>(cuboids), u32_from_jint(cuboid_count), density, friction, restitution, grp(collision_memberships, collision_filter), grp(solver_memberships, solver_filter)) as u64)
});
jni!(long worldInsertStaticTrimesh(long world, long vertices_xyz, int vertex_xyz_len, long indices, int index_len, double friction, double restitution) {
    handle_or_fail(com::world_insert_static_trimesh(wm(world), p::<f64>(vertices_xyz), u32_from_jint(vertex_xyz_len), p::<u32>(indices), u32_from_jint(index_len), friction, restitution) as u64)
});
jni!(boolean worldRegisterTerrainGravityPolyhedron(long world, long vertices_xyz, int n_vertices, long face_indices, int n_faces, double density) {
    ev::world_register_terrain_gravity_polyhedron(wm(world), p::<f64>(vertices_xyz), u32_from_jint(n_vertices), p::<u32>(face_indices), u32_from_jint(n_faces), density).0 as jbyte
});
jni!(boolean worldRegisterTerrainGravityDem(long world, long dem, int nx, int ny, double resolution, double reference_radius, double surface_density) {
    ev::world_register_terrain_gravity_dem(wm(world), p::<f64>(dem), u32_from_jint(nx), u32_from_jint(ny), resolution, reference_radius, surface_density).0 as jbyte
});
jni!(boolean worldRegisterTerrainGravityMascon(long world) {
    ev::world_register_terrain_gravity_mascon(wm(world)).0 as jbyte
});
jni!(boolean worldUnregisterTerrainGravity(long world) {
    ev::world_unregister_terrain_gravity(wm(world)).0 as jbyte
});
jni!(long worldInsertStaticVoxelAabb(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int small_voxel_limit, int mesh_voxel_limit, double friction, double restitution) {
    handle_or_fail(vx::world_insert_static_voxel_aabb(wm(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), voxel_size_x, voxel_size_y, voxel_size_z, VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: Bool::FALSE, small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) }, friction, restitution) as u64)
});
jni!(long worldInsertDynamicVoxelObb(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int small_voxel_limit, int mesh_voxel_limit, double density, double friction, double restitution) {
    handle_or_fail(vx::world_insert_dynamic_voxel_obb(wm(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, voxel_size_x, voxel_size_y, voxel_size_z, VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: Bool::TRUE, small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) }, density, friction, restitution) as u64)
});

jni!(long jointBuilderCreate(int joint_type, double ax, double ay, double az, double b, double c) {
    ptr_or_fail(jo::joint_builder_create(self::joint_type(joint_type), v3(ax, ay, az), b, c))
});
jni!(void jointBuilderDestroy(long builder) { jo::joint_builder_destroy(m::<JBH>(builder)); });
jni!(void jointBuilderSetContactsEnabled(long builder, int enabled) { jo::joint_builder_set_contacts_enabled(m::<JBH>(builder), jb(enabled)); });
jni!(void jointBuilderSetLocalAnchor1(long builder, double x, double y, double z) { jo::joint_builder_set_local_anchor1(m::<JBH>(builder), v3(x,y,z)); });
jni!(void jointBuilderSetLocalAnchor2(long builder, double x, double y, double z) { jo::joint_builder_set_local_anchor2(m::<JBH>(builder), v3(x,y,z)); });
jni!(void jointBuilderSetLimits(long builder, int axis, double min, double max) { jo::joint_builder_set_limits(m::<JBH>(builder), joint_axis(axis), min, max); });
jni!(void jointBuilderSetMotorVelocity(long builder, int axis, double target_vel, double factor) { jo::joint_builder_set_motor_velocity(m::<JBH>(builder), joint_axis(axis), target_vel, factor); });
jni!(void jointBuilderSetMotorPosition(long builder, int axis, double target_pos, double stiffness, double damping) { jo::joint_builder_set_motor_position(m::<JBH>(builder), joint_axis(axis), target_pos, stiffness, damping); });
jni!(long worldInsertImpulseJoint(long world, long body1, long body2, long builder, int wake_up) { handle_or_fail(jo::world_insert_impulse_joint(wm(world), body1 as RRaw, body2 as RRaw, m::<JBH>(builder), jb(wake_up)) as u64) });
jni!(boolean worldRemoveImpulseJoint(long world, long handle, int wake_up) { jo::world_remove_impulse_joint(wm(world), handle as JRaw, jb(wake_up)).0 as jbyte });
// Force/torque servo for impulse joints (C ABI `world_joint_set_motor`). The multibody side has its own
// `worldMultibodyJointSetMotor`; the two signatures differ and cannot replace each other -- Java declares both separately.
jni!(boolean worldJointSetMotor(long world, long handle, int axis, double target, double stiffness, double damping, double max_force) {
    jo::world_joint_set_motor(wm(world), handle as JRaw, axis as u32, target, stiffness, damping, max_force).0 as jbyte
});

// ---- multibody joint (the equation-of-motion variant) ----
jni!(long worldInsertMultibodyJoint(long world, long body1, long body2, long builder, int wake_up) {
    handle_or_fail(jo::world_insert_multibody_joint(wm(world), body1 as RRaw, body2 as RRaw, m::<JBH>(builder), jb(wake_up)))
});
jni!(boolean worldMultibodyJointSetMotor(long world, long handle, int axis, double target, double stiffness) {
    jo::world_multibody_joint_set_motor(wm(world), handle as u64, axis as u32, target, stiffness).0 as jbyte
});
// A real brake: drop stiffness, keep damping. A servo (k>0) still pulls the joint back to the old target angle after release,
// whereas pure damping (k=0, c>0) has no target angle and only drains angular velocity -- that is what stops the joint.
jni!(boolean worldMultibodyJointSetSpringDamping(long world, long handle, int axis, double damping) {
    jo::world_multibody_joint_set_spring_damping(wm(world), handle as u64, axis as u32, damping).0 as jbyte
});
jni!(boolean worldMultibodyJointBrake(long world, long handle, int axis, double damping) {
    jo::world_multibody_joint_brake(wm(world), handle as u64, axis as u32, damping).0 as jbyte
});
// Read the joint's own generalized coordinate. For a body attached to a multibody, the solver overwrites its angvel every step,
// so observing joint motion can only read this.
jni!(double worldMultibodyJointGetCoordinate(long world, long handle, int axis) {
    jo::world_multibody_joint_get_coordinate(wm(world), handle as u64, axis as u32)
});
// Torque/force limit: corresponds to maxForce of `worldJointSetMotor` on the impulse-joint side.
// A real motor's available torque is a function of speed; the host computes the envelope per step via mps-formula::motors and writes it in.
jni!(boolean worldMultibodyJointSetMaxForce(long world, long handle, int axis, double max_force) {
    jo::world_multibody_joint_set_max_force(wm(world), handle as u64, axis as u32, max_force).0 as jbyte
});
jni!(double worldMultibodyJointGetMaxForce(long world, long handle, int axis) {
    jo::world_multibody_joint_get_max_force(wm(world), handle as u64, axis as u32)
});
// Authoritative generalized velocity: the solver uses it each step to overwrite body velocities internally, so torque-envelope computation must read this.
jni!(double worldMultibodyJointGetVelocity(long world, long handle, int axis) {
    jo::world_multibody_joint_get_velocity(wm(world), handle as u64, axis as u32)
});
jni!(boolean worldRemoveMultibodyJoint(long world, long handle, int wake_up) {
    jo::world_remove_multibody_joint(wm(world), handle as u64, jb(wake_up)).0 as jbyte
});

jni!(long characterControllerCreate() { ptr_or_fail(cc::character_controller_create()) });
jni!(void characterControllerDestroy(long controller) { cc::character_controller_destroy(m::<CCH>(controller)); });
jni!(void characterControllerSetUp(long controller, double x, double y, double z) { cc::character_controller_set_up(m::<CCH>(controller), v3(x,y,z)); });
jni!(void characterControllerSetOffsetAbsolute(long controller, double offset) { cc::character_controller_set_offset_absolute(m::<CCH>(controller), offset); });
jni!(void characterControllerSetOffsetRelative(long controller, double offset) { cc::character_controller_set_offset_relative(m::<CCH>(controller), offset); });
jni!(void characterControllerSetSlide(long controller, int slide) { cc::character_controller_set_slide(m::<CCH>(controller), jb(slide)); });
jni!(void characterControllerSetAutostep(long controller, int enabled, double max_height, double min_width, int include_dynamic_bodies) { cc::character_controller_set_autostep(m::<CCH>(controller), jb(enabled), max_height, min_width, jb(include_dynamic_bodies)); });
jni!(void characterControllerSetSnapToGround(long controller, int enabled, double distance) { cc::character_controller_set_snap_to_ground(m::<CCH>(controller), jb(enabled), distance); });
jni!(void characterControllerSetSlopeAngles(long controller, double max_climb_angle, double min_slide_angle) { cc::character_controller_set_slope_angles(m::<CCH>(controller), max_climb_angle, min_slide_angle); });
jni!(boolean characterControllerMoveShape(long world, long controller, double dt, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double qi, double qj, double qk, double qw, double dx, double dy, double dz, long out_movement) {
    let movement = cc::character_controller_move_shape(wcp(world), m::<CCH>(controller), dt, sd(shape_type,a,b,c,d), v3(tx,ty,tz), qt(qi,qj,qk,qw), v3(dx,dy,dz));
    if let Some(out) = unsafe { pm::<EffectiveCharacterMovement>(out_movement).as_mut() } { *out = movement; }
    movement.grounded.0 as jbyte
});
jni!(boolean characterControllerMoveShapeWithTerrain(long world, long controller, double dt, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double qi, double qj, double qk, double qw, double dx, double dy, double dz, long out_movement) {
    let movement = cc::character_controller_move_shape_with_terrain(wcp(world), m::<CCH>(controller), dt, sd(shape_type,a,b,c,d), v3(tx,ty,tz), qt(qi,qj,qk,qw), v3(dx,dy,dz));
    if let Some(out) = unsafe { pm::<EffectiveCharacterMovement>(out_movement).as_mut() } { *out = movement; }
    movement.grounded.0 as jbyte
});
jni!(int characterControllerCollisionCount(long controller) { cc::character_controller_collision_count(cp::<CCH>(controller)) as jint });
jni!(long characterControllerGetCollision(long controller, int index, long out_collision) {
    let collision = cc::character_controller_get_collision(cp::<CCH>(controller), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<CharacterCollision>(out_collision).as_mut() } { *out = collision; }
    handle_or_fail(collision.collider as u64)
});
jni!(boolean characterControllerSolveImpulses(long world, long controller, double dt, int shape_type, double a, double b, double c, double d, double character_mass) {
    cc::character_controller_solve_impulses(wm(world), m::<CCH>(controller), dt, sd(shape_type,a,b,c,d), character_mass).0 as jbyte
});

// ---- Character body (third body type) ----
jni!(long characterBodyCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz) {
    handle_or_fail(cb_::character_body_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz)) as u64)
});
jni!(boolean characterBodyMove(long world, int id, double dx, double dy, double dz, double dt, long out_movement) {
    let mv = cb_::character_body_move(wm(world), u32_from_jint(id), v3(dx,dy,dz), dt);
    if let Some(out) = unsafe { pm::<EffectiveCharacterMovement>(out_movement).as_mut() } { *out = mv; }
    mv.grounded.0 as jbyte
});
jni!(boolean characterBodyGetTranslation(long world, int id, long out) {
    cb_::character_body_get_translation(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean characterBodyDestroy(long world, int id) {
    cb_::character_body_destroy(wm(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean characterBodySetUp(long world, int id, double ux, double uy, double uz) {
    cb_::character_body_set_up(wm(world), u32_from_jint(id), v3(ux,uy,uz)).0 as jbyte
});
jni!(boolean characterBodySetOffsetAbsolute(long world, int id, double offset) {
    cb_::character_body_set_offset_absolute(wm(world), u32_from_jint(id), offset).0 as jbyte
});
jni!(boolean characterBodySetOffsetRelative(long world, int id, double offset) {
    cb_::character_body_set_offset_relative(wm(world), u32_from_jint(id), offset).0 as jbyte
});
jni!(boolean characterBodySetAutostep(long world, int id, int enabled, double max_height, double min_width, int include_dynamic_bodies) {
    cb_::character_body_set_autostep(wm(world), u32_from_jint(id), jb(enabled), max_height, min_width, jb(include_dynamic_bodies)).0 as jbyte
});
jni!(boolean characterBodySetSnapToGround(long world, int id, int enabled, double distance) {
    cb_::character_body_set_snap_to_ground(wm(world), u32_from_jint(id), jb(enabled), distance).0 as jbyte
});
jni!(boolean characterBodySetSlopeAngles(long world, int id, double max_climb_angle, double min_slide_angle) {
    cb_::character_body_set_slope_angles(wm(world), u32_from_jint(id), max_climb_angle, min_slide_angle).0 as jbyte
});
jni!(boolean characterBodySetSlide(long world, int id, int enabled) {
    cb_::character_body_set_slide(wm(world), u32_from_jint(id), jb(enabled)).0 as jbyte
});
jni!(boolean characterBodyIsGrounded(long world, int id) {
    cb_::character_body_is_grounded(wcp(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean characterBodyIsSlidingDownSlope(long world, int id) {
    cb_::character_body_is_sliding_down_slope(wcp(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean characterBodySetShape(long world, int id, int shape_type, double a, double b, double c, double d) {
    cb_::character_body_set_shape(wm(world), u32_from_jint(id), sd(shape_type,a,b,c,d)).0 as jbyte
});
jni!(boolean characterBodyIsOnGround(long world, int id) {
    cb_::character_body_is_on_ground(wcp(world), u32_from_jint(id)).0 as jbyte
});
jni!(int characterBodyCollisionCount(long world, int id) {
    cb_::character_body_collision_count(wcp(world), u32_from_jint(id)) as jint
});
jni!(long characterBodyGetCollision(long world, int id, int index, long out_collision) {
    let collision = cb_::character_body_get_collision(wcp(world), u32_from_jint(id), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<CharacterCollision>(out_collision).as_mut() } { *out = collision; }
    handle_or_fail(collision.collider as u64)
});
jni!(boolean characterBodySolveImpulses(long world, int id, double dt, double character_mass) {
    cb_::character_body_solve_impulses(wm(world), u32_from_jint(id), dt, character_mass).0 as jbyte
});
jni!(boolean characterBodySetApplyImpulsesToDynamicBodies(long world, int id, boolean enabled) {
    cb_::character_body_set_apply_impulses_to_dynamic_bodies(wm(world), u32_from_jint(id), Bool::from(enabled != 0)).0 as jbyte
});

jni!(long characterBodyMoveWithTerrain(long world, int id, double dx, double dy, double dz, double dt, long out_movement) {
    let m = cb_::character_body_move_with_terrain(wm(world), u32_from_jint(id), v3(dx,dy,dz), dt);
    if let Some(out) = unsafe { pm::<EffectiveCharacterMovement>(out_movement).as_mut() } { *out = m; }
    handle_or_fail(m.translation.y as u64)
});

// ---- Sensor trigger zone (fourth body type) ----
jni!(long sensorZoneCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz) {
    handle_or_fail(sz::sensor_zone_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz)) as u64)
});
jni!(boolean sensorZoneSetEnabled(long world, int id, int enabled) {
    sz::sensor_zone_set_enabled(wm(world), u32_from_jint(id), jb(enabled)).0 as jbyte
});
jni!(boolean sensorZoneSetShape(long world, int id, int shape_type, double a, double b, double c, double d) {
    sz::sensor_zone_set_shape(wm(world), u32_from_jint(id), sd(shape_type,a,b,c,d)).0 as jbyte
});
jni!(boolean sensorZonePoll(long world, int id) {
    sz::sensor_zone_poll(wm(world), u32_from_jint(id)).0 as jbyte
});
jni!(int sensorZoneContactCount(long world, int id) {
    sz::sensor_zone_contact_count(wcp(world), u32_from_jint(id)) as jint
});
jni!(int sensorZoneGetContacts(long world, int id, long out, int max_count) {
    sz::sensor_zone_get_contacts(wcp(world), u32_from_jint(id), pm::<CRaw>(out), u32_from_jint(max_count)) as jint
});
jni!(boolean sensorZoneIsTriggered(long world, int id) {
    sz::sensor_zone_is_triggered(wcp(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean sensorZoneSetEdge(long world, int id, int edge) {
    sz::sensor_zone_set_edge(wm(world), u32_from_jint(id), jb(edge)).0 as jbyte
});
jni!(boolean sensorZoneGetTranslation(long world, int id, long out) {
    sz::sensor_zone_get_translation(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean sensorZoneConsume(long world, int id) {
    sz::sensor_zone_consume(wm(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean sensorZoneClear(long world, int id) {
    sz::sensor_zone_clear(wm(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean sensorZoneSetTranslation(long world, int id, double tx, double ty, double tz) {
    sz::sensor_zone_set_translation(wm(world), u32_from_jint(id), v3(tx,ty,tz)).0 as jbyte
});
jni!(boolean sensorZoneDestroy(long world, int id) {
    sz::sensor_zone_destroy(wm(world), u32_from_jint(id)).0 as jbyte
});

// ---- Force Queue (shared-memory zero-copy force application) ----
jni!(int rigidBodyConsumeForceQueue(long world, long queue) {
    rigid_body_consume_force_queue(wm(world), pm::<ForceQueueHeader>(queue)) as jint
});

// ---- Ray-cast vehicle controller (fifth body type) ----
jni!(long vehicleControllerCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz) {
    handle_or_fail(vc::vehicle_controller_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz)) as u64)
});
jni!(boolean vehicleControllerSetShape(long world, int id, int shape_type, double a, double b, double c, double d) {
    vc::vehicle_controller_set_shape(wm(world), u32_from_jint(id), sd(shape_type,a,b,c,d)).0 as jbyte
});
jni!(int vehicleControllerAddWheel(long world, int id, double ccx, double ccy, double ccz, double dx, double dy, double dz, double axx, double axy, double axz, double rest, double radius, double stiff, double comp, double damp, double slip, double travel, double maxf, double side) {
    vc::vehicle_controller_add_wheel(wm(world), u32_from_jint(id), v3(ccx,ccy,ccz), v3(dx,dy,dz), v3(axx,axy,axz), rest, radius, stiff, comp, damp, slip, travel, maxf, side) as jint
});
jni!(boolean vehicleControllerSetEngineForce(long world, int id, int wheel, double force) {
    vc::vehicle_controller_set_engine_force(wm(world), u32_from_jint(id), u32_from_jint(wheel), force).0 as jbyte
});
jni!(boolean vehicleControllerSetBrake(long world, int id, int wheel, double brake) {
    vc::vehicle_controller_set_brake(wm(world), u32_from_jint(id), u32_from_jint(wheel), brake).0 as jbyte
});
jni!(boolean vehicleControllerSetSteering(long world, int id, int wheel, double steering) {
    vc::vehicle_controller_set_steering(wm(world), u32_from_jint(id), u32_from_jint(wheel), steering).0 as jbyte
});
jni!(boolean vehicleControllerUpdate(long world, int id, double dt) {
    vc::vehicle_controller_update(wm(world), u32_from_jint(id), dt).0 as jbyte
});
jni!(boolean vehicleControllerGetTranslation(long world, int id, long out) {
    vc::vehicle_controller_get_translation(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean vehicleControllerGetVelocity(long world, int id, long out) {
    vc::vehicle_controller_get_velocity(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean vehicleControllerWheelOnGround(long world, int id, int wheel) {
    vc::vehicle_controller_wheel_on_ground(wcp(world), u32_from_jint(id), u32_from_jint(wheel)).0 as jbyte
});
jni!(boolean vehicleControllerWheelContactNormal(long world, int id, int wheel, long out) {
    vc::vehicle_controller_wheel_contact_normal(wcp(world), u32_from_jint(id), u32_from_jint(wheel), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean vehicleControllerDestroy(long world, int id) {
    vc::vehicle_controller_destroy(wm(world), u32_from_jint(id)).0 as jbyte
});

// ---- PD/PID servo body (sixth body type) ----
jni!(long servoBodyCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double kp, double kd, double ki, int axes) {
    handle_or_fail(sv::servo_body_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz), kp, kd, ki, axes as u8) as u64)
});
jni!(boolean servoBodySetTargetPosition(long world, int id, double x, double y, double z) {
    sv::servo_body_set_target_position(wm(world), u32_from_jint(id), v3(x,y,z)).0 as jbyte
});
jni!(boolean servoBodySetTargetRotation(long world, int id, double i, double j, double k, double w) {
    sv::servo_body_set_target_rotation(wm(world), u32_from_jint(id), qt(i,j,k,w)).0 as jbyte
});
jni!(boolean servoBodySetTargetVelocity(long world, int id, double x, double y, double z) {
    sv::servo_body_set_target_velocity(wm(world), u32_from_jint(id), v3(x,y,z)).0 as jbyte
});
jni!(boolean servoBodySetTargetAngularVelocity(long world, int id, double x, double y, double z) {
    sv::servo_body_set_target_angular_velocity(wm(world), u32_from_jint(id), v3(x,y,z)).0 as jbyte
});
jni!(boolean servoBodyUpdate(long world, int id, double dt) {
    sv::servo_body_update(wm(world), u32_from_jint(id), dt).0 as jbyte
});
jni!(boolean servoBodyGetTranslation(long world, int id, long out) {
    sv::servo_body_get_translation(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean servoBodyGetVelocity(long world, int id, long out) {
    sv::servo_body_get_velocity(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(long servoBodyGetRigidBodyHandle(long world, int id) {
    handle_or_fail(sv::servo_body_get_rigid_body_handle(wcp(world), u32_from_jint(id)) as u64)
});
jni!(boolean servoBodyDestroy(long world, int id) {
    sv::servo_body_destroy(wm(world), u32_from_jint(id)).0 as jbyte
});

// ---- Fracture mesh bodies (fracturable composite rigid bodies) ----
// `fragments` is a `long` to an array of 96-byte FractureFragmentDesc entries
// (local_center@0, half_extents@24, initial_velocity@48, density@72,
// friction@80, restitution@88); `material` is a `long` to one 40-byte
// FractureMaterial buffer.
jni!(long fractureMeshBodyCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, long fragments, int fragment_count, long material, int connect_fragments) {
    let Some(material) = read_arg(p::<FractureMaterial>(material)) else { return -1 };
    handle_or_fail(fm::fracture_mesh_body_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz),
        p::<FractureFragmentDesc>(fragments), checked_u32_from_jint(fragment_count),
        material, jb(connect_fragments)) as u64)
});
jni!(boolean fractureMeshBodyTrigger(long world, int id) {
    fm::fracture_mesh_body_trigger(wm(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean fractureMeshBodySetTrigger(long world, int id, int mode, double threshold) {
    fm::fracture_mesh_body_set_trigger(wm(world), u32_from_jint(id), mode as u32, threshold).0 as jbyte
});
jni!(boolean fractureMeshBodySetTriggerStress(long world, int id, double threshold) {
    fm::fracture_mesh_body_set_trigger_stress(wm(world), u32_from_jint(id), threshold).0 as jbyte
});
jni!(boolean fractureMeshBodySetStress(long world, int id, double stress) {
    fm::fracture_mesh_body_set_stress(wm(world), u32_from_jint(id), stress).0 as jbyte
});
jni!(boolean fractureMeshBodyAddFatigueDamage(long world, int id, double damage) {
    fm::fracture_mesh_body_add_fatigue_damage(wm(world), u32_from_jint(id), damage).0 as jbyte
});
jni!(boolean fractureMeshBodyIsFractured(long world, int id) {
    fm::fracture_mesh_body_is_fractured(wm(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean fractureMeshBodyRemove(long world, int id) {
    fm::fracture_mesh_body_remove(wm(world), u32_from_jint(id)).0 as jbyte
});

// ---- Hair / fur systems ----
// `strands` is a `long` to an array of 96-byte HairStrandDesc entries
// (root_local@0, direction@24, segment_count@48, length@56, segment_radius@64,
// stiffness@72, damping@80, density@88).
jni!(long hairSystemCreate(long world, long attached_body, long strands, int strand_count) {
    handle_or_fail(hr::hair_system_create(wm(world), attached_body as RRaw,
        p::<hr::HairStrandDesc>(strands), checked_u32_from_jint(strand_count)) as u64)
});
jni!(boolean hairSystemBuild(long world, int id) {
    hr::hair_system_build(wm(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean hairSystemSetWind(long world, int id, double wx, double wy, double wz) {
    hr::hair_system_set_wind(wm(world), u32_from_jint(id), v3(wx,wy,wz)).0 as jbyte
});
jni!(boolean hairSystemSetGravityScale(long world, int id, double scale) {
    hr::hair_system_set_gravity_scale(wm(world), u32_from_jint(id), scale).0 as jbyte
});
jni!(int hairSystemStrandSoftBody(long world, int id, int strand_index) {
    hr::hair_system_strand_soft_body(wm(world), u32_from_jint(id), u32_from_jint(strand_index)) as jint
});
jni!(boolean hairSystemRemove(long world, int id) {
    hr::hair_system_remove(wm(world), u32_from_jint(id)).0 as jbyte
});

// ---- Rope knot / weaving systems ----
// `control_points` is a `long` to an array of 24-byte Vec3 entries.
jni!(long ropeKnotCreate(long world, int pattern, int strand_count, long control_points, int control_point_count, double radius, double stiffness, double self_friction, double density) {
    handle_or_fail(rk::rope_knot_create(wm(world), pattern as u32, checked_u32_from_jint(strand_count),
        p::<Vec3>(control_points), checked_u32_from_jint(control_point_count),
        radius, stiffness, self_friction, density) as u64)
});
jni!(boolean ropeKnotBuild(long world, int id, double sx, double sy, double sz, double ex, double ey, double ez) {
    rk::rope_knot_build(wm(world), u32_from_jint(id), v3(sx,sy,sz), v3(ex,ey,ez)).0 as jbyte
});
jni!(boolean ropeKnotSetWind(long world, int id, double wx, double wy, double wz) {
    rk::rope_knot_set_wind(wm(world), u32_from_jint(id), v3(wx,wy,wz)).0 as jbyte
});
jni!(int ropeKnotStrandSoftBody(long world, int id, int strand_index) {
    rk::rope_knot_strand_soft_body(wm(world), u32_from_jint(id), u32_from_jint(strand_index)) as jint
});
jni!(boolean ropeKnotRemove(long world, int id) {
    rk::rope_knot_remove(wm(world), u32_from_jint(id)).0 as jbyte
});

// ---- Tire model (Pacejka-style layer over the vehicle controller) ----
jni!(long tireModelCreate(long world, int vehicle_id, int wheel_count) {
    handle_or_fail(tm::tire_model_create(wm(world), u32_from_jint(vehicle_id), checked_u32_from_jint(wheel_count)) as u64)
});
jni!(boolean tireModelSetParams(long world, int id, int wheel_index, double peak_mu_long, double peak_mu_lat, double peak_slip_ratio, double peak_slip_angle, double load_sensitivity, double ellipse_factor) {
    tm::tire_model_set_params(wm(world), u32_from_jint(id), u32_from_jint(wheel_index),
        peak_mu_long, peak_mu_lat, peak_slip_ratio, peak_slip_angle, load_sensitivity, ellipse_factor).0 as jbyte
});
jni!(boolean tireModelUpdate(long world, int id, double dt) {
    tm::tire_model_update(wm(world), u32_from_jint(id), dt).0 as jbyte
});
jni!(boolean tireModelGetForces(long world, int id, int wheel_index, long out_fx, long out_fy) {
    tm::tire_model_get_forces(wm(world), u32_from_jint(id), u32_from_jint(wheel_index),
        pm::<f64>(out_fx), pm::<f64>(out_fy)).0 as jbyte
});
jni!(boolean tireModelRemove(long world, int id) {
    tm::tire_model_remove(wm(world), u32_from_jint(id)).0 as jbyte
});

jni!(void worldClearEvents(long world) { ev::world_clear_events(wm(world)); });
jni!(int worldCollisionEventCount(long world) { ev::world_collision_event_count(wcp(world)) as jint });
jni!(long worldGetCollisionEvent(long world, int index, long out_event) {
    let event = ev::world_get_collision_event(wcp(world), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<CER>(out_event).as_mut() } { *out = event; }
    handle_or_fail(event.collider1 as u64)
});
jni!(int worldGetCollisionEvents(long world, long out_events, int capacity) {
    ev::world_get_collision_events(wcp(world), pm::<CER>(out_events), u32_from_jint(capacity)) as jint
});
jni!(int worldContactForceEventCount(long world) { ev::world_contact_force_event_count(wcp(world)) as jint });
jni!(long worldGetContactForceEvent(long world, int index, long out_event) {
    let event = ev::world_get_contact_force_event(wcp(world), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<ContactForceEventRecord>(out_event).as_mut() } { *out = event; }
    handle_or_fail(event.collider1 as u64)
});
jni!(int worldGetContactForceEvents(long world, long out_events, int capacity) {
    ev::world_get_contact_force_events(wcp(world), pm::<ContactForceEventRecord>(out_events), u32_from_jint(capacity)) as jint
});
jni!(void worldClearContactPairFilterCallback(long world) { ev::world_clear_contact_pair_filter_callback(wm(world)); });
jni!(void worldClearIntersectionPairFilterCallback(long world) { ev::world_clear_intersection_pair_filter_callback(wm(world)); });

// =========================================================================
// Force law API — Coulomb friction, air drag, external force, Newton gravity
// =========================================================================
jni!(boolean worldSetCoulombFrictionLaw(long world, double static_coefficient, double dynamic_coefficient, double velocity_threshold, int enabled) {
    ev::world_set_coulomb_friction_law(wm(world), CoulombFrictionLaw {
        static_coefficient, dynamic_coefficient, velocity_threshold, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearCoulombFrictionLaw(long world) { ev::world_clear_coulomb_friction_law(wm(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetAirDragLaw(long world, double fluid_vx, double fluid_vy, double fluid_vz, double density, double viscosity, double char_len, double ref_area, double cd, double re_limit, int enabled) {
    ev::world_set_air_drag_law(wm(world), AirDragLaw {
        fluid_velocity: v3(fluid_vx, fluid_vy, fluid_vz), density, dynamic_viscosity: viscosity,
        characteristic_length: char_len, reference_area: ref_area, drag_coefficient: cd,
        reynolds_stokes_limit: re_limit, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearAirDragLaw(long world) { ev::world_clear_air_drag_law(wm(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetExternalForceLaw(long world, double buoyancy_gravity_x, double buoyancy_gravity_y, double buoyancy_gravity_z, double fluid_density, double displaced_volume, int buoyancy_enabled, double charge, double electric_x, double electric_y, double electric_z, double magnetic_x, double magnetic_y, double magnetic_z, int em_enabled, double spring_x, double spring_y, double spring_z, double spring_stiffness, double spring_damping, int elastic_enabled, double gravity_source_x, double gravity_source_y, double gravity_source_z, double gravitational_parameter, int gravity_enabled, int enabled) {
    ev::world_set_external_force_law(wm(world), ExternalForceLaw {
        buoyancy_gravity: v3(buoyancy_gravity_x, buoyancy_gravity_y, buoyancy_gravity_z),
        fluid_density, displaced_volume, buoyancy_enabled: jb(buoyancy_enabled),
        charge, electric_field: v3(electric_x, electric_y, electric_z),
        magnetic_field: v3(magnetic_x, magnetic_y, magnetic_z), electromagnetic_enabled: jb(em_enabled),
        spring_anchor: v3(spring_x, spring_y, spring_z), spring_stiffness, spring_damping,
        elastic_enabled: jb(elastic_enabled),
        gravity_source: v3(gravity_source_x, gravity_source_y, gravity_source_z),
        gravitational_parameter, gravity_enabled: jb(gravity_enabled),
        enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearExternalForceLaw(long world) { ev::world_clear_external_force_law(wm(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetNewtonGravityLaw(long world, double gravitational_constant, double min_distance, double max_distance, int enabled) {
    ev::world_set_newton_gravity_law(wm(world), NewtonGravityLaw {
        gravitational_constant, min_distance, max_distance, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearNewtonGravityLaw(long world) { ev::world_clear_newton_gravity_law(wm(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — solar-wind pressure / dynamical friction / MOND gravity
// (PHYSICS_EXPANSION_PLAN C1: mirrors world_set_solar_wind_pressure_law &
// friends from mps-core events.rs.  See crates/mps-core/src/rapier/events.rs.)
// =========================================================================
jni!(boolean worldSetSolarWindPressureLaw(long world, double proton_density, double v_sw_mps, double wind_dir_x, double wind_dir_y, double wind_dir_z, double effective_area_m2, int enabled) {
    ev::world_set_solar_wind_pressure_law(wm(world), SolarWindPressureLaw {
        proton_density, v_sw_mps, wind_direction: v3(wind_dir_x, wind_dir_y, wind_dir_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearSolarWindPressureLaw(long world) { ev::world_clear_solar_wind_pressure_law(wm(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetDynamicalFrictionLaw(long world, double background_density, double coulomb_log, int enabled) {
    ev::world_set_dynamical_friction_law(wm(world), DynamicalFrictionLaw {
        background_density_kg_m3: background_density, coulomb_log, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearDynamicalFrictionLaw(long world) { ev::world_clear_dynamical_friction_law(wm(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetMonDGravityLaw(long world, double newtonian_a, double mond_a_zero, double direction_x, double direction_y, double direction_z, int enabled) {
    ev::world_set_mond_gravity_law(wm(world), MonDGravityLaw {
        newtonian_a, mond_a_zero, direction: v3(direction_x, direction_y, direction_z),
        enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearMonDGravityLaw(long world) { ev::world_clear_mond_gravity_law(wm(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — Eddington-limited radiation pressure (PHYSICS_EXPANSION_PLAN C2)
// =========================================================================
jni!(boolean worldSetEddingtonRadiationPressureLaw(long world, double mass_kg, double opacity, double source_x, double source_y, double source_z, double effective_area_m2, int enabled) {
    ev::world_set_eddington_radiation_pressure_law(wm(world), EddingtonRadiationPressureLaw {
        mass_kg, opacity, source_position: v3(source_x, source_y, source_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearEddingtonRadiationPressureLaw(long world) { ev::world_clear_eddington_radiation_pressure_law(wm(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — X-ray disc bolometric irradiation (PHYSICS_EXPANSION_PLAN C3)
// =========================================================================
jni!(boolean worldSetXrayIrradiationLaw(long world, double k_t_eff_kev, double r_in_km, double spectral_hardening, double source_x, double source_y, double source_z, double effective_area_m2, int enabled) {
    ev::world_set_xray_irradiation_law(wm(world), XrayIrradiationLaw {
        k_t_eff_kev, r_in_km, spectral_hardening, source_position: v3(source_x, source_y, source_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearXrayIrradiationLaw(long world) { ev::world_clear_xray_irradiation_law(wm(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — Pulsar magnetic-dipole torque (PHYSICS_EXPANSION_PLAN C3)
// =========================================================================
jni!(boolean worldSetPulsarMagneticDipoleLaw(long world, double moment_of_inertia, double ns_radius_m, double period_ms, double period_derivative, double pulsar_x, double pulsar_y, double pulsar_z, double spin_x, double spin_y, double spin_z, double mu_x, double mu_y, double mu_z, int enabled) {
    ev::world_set_pulsar_magnetic_dipole_law(wm(world), PulsarMagneticDipoleLaw {
        moment_of_inertia, ns_radius_m, period_ms, period_derivative,
        pulsar_position: v3(pulsar_x, pulsar_y, pulsar_z),
        spin_axis: v3(spin_x, spin_y, spin_z),
        body_dipole_moment: v3(mu_x, mu_y, mu_z),
        enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearPulsarMagneticDipoleLaw(long world) { ev::world_clear_pulsar_magnetic_dipole_law(wm(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — Jeans-escape drag (PHYSICS_EXPANSION_PLAN C4)
// =========================================================================
jni!(boolean worldSetJeansEscapeLaw(long world, double n_exo, double temperature, double escape_parameter, double mass_kg, double dir_x, double dir_y, double dir_z, double effective_area_m2, int enabled) {
    ev::world_set_jeans_escape_law(wm(world), JeansEscapeLaw {
        n_exo, temperature, escape_parameter, mass_kg,
        escape_direction: v3(dir_x, dir_y, dir_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearJeansEscapeLaw(long world) { ev::world_clear_jeans_escape_law(wm(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Event ring buffer — lock-free dispatch
// =========================================================================
jni!(boolean worldInitCollisionEventRing(long world, int capacity) { ev::world_init_collision_event_ring(wm(world), u32_from_jint(capacity)).0 as jbyte });
jni!(boolean worldInitContactForceEventRing(long world, int capacity) { ev::world_init_contact_force_event_ring(wm(world), u32_from_jint(capacity)).0 as jbyte });
jni!(int worldDrainCollisionEventRing(long world, long out_events, int capacity) { ev::world_drain_collision_event_ring(wcp(world), pm::<CER>(out_events), u32_from_jint(capacity)) as jint });
jni!(int worldDrainContactForceEventRing(long world, long out_events, int capacity) { ev::world_drain_contact_force_event_ring(wcp(world), pm::<ContactForceEventRecord>(out_events), u32_from_jint(capacity)) as jint });
jni!(int worldCollisionEventRingLen(long world) { ev::world_collision_event_ring_len(wcp(world)) as jint });
jni!(int worldContactForceEventRingLen(long world) { ev::world_contact_force_event_ring_len(wcp(world)) as jint });
jni!(boolean worldSetEventDispatchMode(long world, int mode) { ev::world_set_event_dispatch_mode(wm(world), u32_from_jint(mode)).0 as jbyte });

// =========================================================================
// Aerodynamics — surface & voxel force applications
// =========================================================================
use mps_core::rapier::aerodynamics as aero_jni;
jni!(boolean aeroApplySurfaces(long world, long body, double wind_x, double wind_y, double wind_z, double density, long surfaces, int surface_count, int wake_up, long out_report) {
    aero_jni::aero_apply_surfaces(wm(world), body as RRaw, v3(wind_x, wind_y, wind_z), density,
        p::<AeroSurface>(surfaces), u32_from_jint(surface_count), jb(wake_up),
        pm::<AeroForceReport>(out_report)).0 as jbyte
});

// =========================================================================
// Fluid dynamics — AABB drag & buoyancy
// =========================================================================
use mps_core::rapier::fluid as fluid_jni;
jni!(boolean fluidApplyAabbForces(long world, long body, double center_x, double center_y, double center_z, double half_x, double half_y, double half_z, double density, double linear_drag, double quadratic_drag, double angular_drag, double flow_x, double flow_y, double flow_z, double gravity_x, double gravity_y, double gravity_z, double body_half_x, double body_half_y, double body_half_z, double body_volume, int wake_up, long out_report) {
    fluid_jni::fluid_apply_aabb_forces(wm(world), body as RRaw,
        FluidVolume { center: v3(center_x, center_y, center_z), half_extents: v3(half_x, half_y, half_z), density, linear_drag, quadratic_drag, angular_drag, flow_velocity: v3(flow_x, flow_y, flow_z), gravity: v3(gravity_x, gravity_y, gravity_z) },
        v3(body_half_x, body_half_y, body_half_z), body_volume, jb(wake_up),
        pm::<FluidForceReport>(out_report)).0 as jbyte
});

// =========================================================================
// Trajectory — projectile ballistics
// =========================================================================
use mps_core::rapier::trajectory as traj_jni;
jni!(boolean trajectoryApplyForcesToBody(long world, long body, double gravity_x, double gravity_y, double gravity_z, double flow_x, double flow_y, double flow_z, double mass, double ref_area, double density, double drag_coeff, double lift_coeff, double lift_x, double lift_y, double lift_z, int wake_up, long out_report) {
    traj_jni::trajectory_apply_forces_to_body(wm(world), body as RRaw,
        TrajectoryEnvironment { gravity: v3(gravity_x, gravity_y, gravity_z), flow_velocity: v3(flow_x, flow_y, flow_z), mass, reference_area: ref_area, density, drag_coefficient: drag_coeff, lift_coefficient: lift_coeff, lift_direction: v3(lift_x, lift_y, lift_z) },
        jb(wake_up), pm::<TrajectoryForceReport>(out_report)).0 as jbyte
});

// =========================================================================
// Molecular dynamics — Lennard-Jones & Coulomb potential calculators + forces
// =========================================================================
// `mol` alias is declared in the top-level `use mps_core::rapier::{...}` block.
jni!(double molecularLennardJonesPotential(double r, double epsilon, double sigma) { mol::molecular_lennard_jones_potential(r, epsilon, sigma) });
jni!(double molecularCoulombPotential(double r, double q1, double q2, double k, double eps) { mol::molecular_coulomb_potential(r, q1, q2, k, eps) });
jni!(double molecularVacuumCoulombConstant() { mol::molecular_vacuum_coulomb_constant() });

// Apply intermolecular forces between two rigid bodies in the world.
// `particle_a` / `particle_b` are `long` pointers to a `MolecularParticle`
// byte buffer (80 bytes, C layout: position@0, velocity@24, mass@48, charge@56,
// epsilon@64, sigma@72 — each Vec3 is 24 bytes). `out_report` is a `long`
// pointer to a 128-byte `MolecularPairReport` buffer (displacement@0, distance@24,
// lennard_jones_potential@32, coulomb_potential@40, total_potential@48,
// lennard_jones_force@56, coulomb_force@80, total_force@104). The caller fills
// the two particle buffers with Unsafe; the report buffer is written back.
jni!(boolean molecularApplyPairForces(long world, long body_a, long body_b, long particle_a, long particle_b, double coulomb_constant, double relative_permittivity, double cutoff_radius, double softening, int lennard_jones_enabled, int coulomb_enabled, int wake_up, long out_report) {
    let (Some(particle_a), Some(particle_b)) = (
        read_arg(p::<MolecularParticle>(particle_a)),
        read_arg(p::<MolecularParticle>(particle_b)),
    ) else { return 0 };
    mol::molecular_apply_pair_forces(
        wm(world), body_a as RRaw, body_b as RRaw,
        particle_a, particle_b,
        MolecularForceLaw { coulomb_constant, relative_permittivity, cutoff_radius, softening, lennard_jones_enabled: jb(lennard_jones_enabled), coulomb_enabled: jb(coulomb_enabled) },
        jb(wake_up), pm::<MolecularPairReport>(out_report)).0 as jbyte
});
jni!(boolean molecularApplyPairForcesFlag(long world, long body_a, long body_b, long particle_a, long particle_b, double coulomb_constant, double relative_permittivity, double cutoff_radius, double softening, int lennard_jones_enabled, int coulomb_enabled, int wake_up, long out_report) {
    let (Some(particle_a), Some(particle_b)) = (
        read_arg(p::<MolecularParticle>(particle_a)),
        read_arg(p::<MolecularParticle>(particle_b)),
    ) else { return 0 };
    mol::molecular_apply_pair_forces_flag(
        wm(world), body_a as RRaw, body_b as RRaw,
        particle_a, particle_b,
        MolecularForceLaw { coulomb_constant, relative_permittivity, cutoff_radius, softening, lennard_jones_enabled: jb(lennard_jones_enabled), coulomb_enabled: jb(coulomb_enabled) },
        jb(wake_up), pm::<MolecularPairReport>(out_report)) as jbyte
});

// =========================================================================
// Fracture mechanics — Griffith / S-N / Miner / stress intensity / fragments
// =========================================================================
// All `out_report` args are `long` pointers to C-layout report buffers written
// back to the caller (read with Unsafe). Report sizes/offsets (bytes):
//   StressIntensityReport 24: stress_intensity@0, critical@8(u8), safety_factor@16
//   GriffithReport        32: critical_stress@0, energy_release_rate@8, critical_er_rate@16, will_fracture@24(u8)
//   MinerDamageReport     24: damage@0, remaining_life_fraction@8, failed@16(u8)
//   SnCurveReport        16: cycles_to_failure@0, infinite_life@8(u8)
//   FractureEnergyReport 32: available_energy@0, surface_energy_required@8, fragment_kinetic_energy@16, will_fracture@24(u8)
//   FractureModeReport   24: mode@0(u32), driving_stress@8, mixed_mode_ratio@16
//   FractureReplaceReport 12: fragment_count@0(u32), joint_count@4(u32), removed_source@8(u8)
// `material` (fractureGriffithCriterion) is a `long` to a 40-byte FractureMaterial
//   buffer: youngs_modulus@0, poisson_ratio@8, fracture_toughness@16, surface_energy@24, density@32.
// `fragments` (worldReplaceBodyWithFractureFragments) is a `long` to an array of
//   96-byte FractureFragmentDesc buffers: local_center@0, half_extents@24, initial_velocity@48,
//   density@72, friction@80, restitution@88.
jni!(boolean fractureStressIntensityFactor(double stress, double crack_length, double geometry_factor, double fracture_toughness, long out_report) {
    fr::fracture_stress_intensity_factor(stress, crack_length, geometry_factor, fracture_toughness, pm::<StressIntensityReport>(out_report)).0 as jbyte
});
jni!(boolean fractureGriffithCriterion(double stress, double crack_length, long material, long out_report) {
    let Some(material) = read_arg(p::<FractureMaterial>(material)) else { return 0 };
    fr::fracture_griffith_criterion(stress, crack_length, material, pm::<GriffithReport>(out_report)).0 as jbyte
});
jni!(boolean fractureMinerDamage(long cycle_counts, int count, long cycles_to_failure, long out_report) {
    fr::fracture_miner_damage(p::<f64>(cycle_counts), p::<f64>(cycles_to_failure), checked_u32_from_jint(count), pm::<MinerDamageReport>(out_report)).0 as jbyte
});
jni!(boolean fractureSnCurveLife(double stress_amplitude, double coefficient, double exponent, double endurance_limit, long out_report) {
    fr::fracture_sn_curve_life(stress_amplitude, coefficient, exponent, endurance_limit, pm::<SnCurveReport>(out_report)).0 as jbyte
});
jni!(boolean fractureEnergyRelease(double strain_energy, double new_surface_area, double surface_energy, double kinetic_energy, long out_report) {
    fr::fracture_energy_release(strain_energy, new_surface_area, surface_energy, kinetic_energy, pm::<FractureEnergyReport>(out_report)).0 as jbyte
});
jni!(boolean fractureModeFromStress(double tensile_stress, double shear_stress, double compressive_stress, long out_report) {
    fr::fracture_mode_from_stress(tensile_stress, shear_stress, compressive_stress, pm::<FractureModeReport>(out_report)).0 as jbyte
});
jni!(boolean worldReplaceBodyWithFractureFragments(long world, long source_body, long fragments, int fragment_count, int connect_fragments, int remove_source, long out_body_handles, long out_joint_handles, int capacity, long out_report) {
    fr::world_replace_body_with_fracture_fragments(
        wm(world), source_body as RRaw, p::<FractureFragmentDesc>(fragments),
        checked_u32_from_jint(fragment_count), jb(connect_fragments), jb(remove_source),
        pm::<RRaw>(out_body_handles), pm::<JRaw>(out_joint_handles), checked_u32_from_jint(capacity),
        pm::<FractureReplaceReport>(out_report)).0 as jbyte
});

#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppCreate() { ptr_or_fail(ak::anvilkit_app_create()) });
#[cfg(feature = "anvilkit-bridge")]
jni!(void anvilKitAppDestroy(long app) { ak::anvilkit_app_destroy(m::<AKH>(app)); });
#[cfg(feature = "anvilkit-bridge")]
jni!(void anvilKitAppUpdate(long app) { ak::anvilkit_app_update(m::<AKH>(app)); });
#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppSpawnBody(long app, double tx, double ty, double tz, double qi, double qj, double qk, double qw, int status) {
    handle_or_fail(ak::anvilkit_app_spawn_body(m::<AKH>(app), v3(tx, ty, tz), qt(qi, qj, qk, qw), u32_from_jint(status)) as u64)
});
#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppSpawnBodyWithCollider(long app, double tx, double ty, double tz, double qi, double qj, double qk, double qw, int status, int shape_type, double a, double b, double c, double d) {
    handle_or_fail(ak::anvilkit_app_spawn_body_with_collider(m::<AKH>(app), v3(tx, ty, tz), qt(qi, qj, qk, qw), u32_from_jint(status), sd(shape_type, a, b, c, d)) as u64)
});
#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppSetTransform(long app, long entity_bits, double tx, double ty, double tz, double qi, double qj, double qk, double qw) {
    ak::anvilkit_app_set_transform(m::<AKH>(app), entity_bits as u64, v3(tx, ty, tz), qt(qi, qj, qk, qw)).0 as jbyte
});
// =========================================================================
// Material mechanics — Hooke / elastic moduli / yield / fracture / fatigue / beam
// =========================================================================
// All functions take `f64` inputs and a `long out` pointer to a caller-allocated
// `f64` slot; the computed value is written there and the result is `boolean`
// (false on invalid input or null out). `principal_stresses` writes 3 `f64` into
// a 24-byte buffer; `miners_damage` reads `count` `f64` from a `ratios` buffer.
jni!(boolean materialMechanicsHookesLawUniaxial(double stress, double youngs_modulus, long out) { mm::material_mechanics_hookes_law_uniaxial(stress, youngs_modulus, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsStressFromStrain(double youngs_modulus, double strain, long out) { mm::material_mechanics_stress_from_strain(youngs_modulus, strain, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsShearModulus(double youngs_modulus, double poisson_ratio, long out) { mm::material_mechanics_shear_modulus(youngs_modulus, poisson_ratio, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsBulkModulus(double youngs_modulus, double poisson_ratio, long out) { mm::material_mechanics_bulk_modulus(youngs_modulus, poisson_ratio, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsLameLambda(double youngs_modulus, double poisson_ratio, long out) { mm::material_mechanics_lame_lambda(youngs_modulus, poisson_ratio, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsVonMisesStress(double sx, double sy, double sz, double txy, double tyz, double tzx, long out) { mm::material_mechanics_von_mises_stress(sx, sy, sz, txy, tyz, tzx, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsVonMisesYieldCheck(double von_mises_stress, double yield_stress, long out) { mm::material_mechanics_von_mises_yield_check(von_mises_stress, yield_stress, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsTrescaShearStress(double sigma_1, double sigma_3, long out) { mm::material_mechanics_tresca_shear_stress(sigma_1, sigma_3, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsTrescaYieldCheck(double sigma_1, double sigma_3, double yield_stress, long out) { mm::material_mechanics_tresca_yield_check(sigma_1, sigma_3, yield_stress, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsKiCenterCrack(double stress, double crack_half_length, long out) { mm::material_mechanics_ki_center_crack(stress, crack_half_length, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsKiEdgeCrack(double stress, double crack_length, long out) { mm::material_mechanics_ki_edge_crack(stress, crack_length, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsFractureCheck(double stress_intensity, double fracture_toughness, long out) { mm::material_mechanics_fracture_check(stress_intensity, fracture_toughness, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsCriticalCrackLength(double stress, double fracture_toughness, long out) { mm::material_mechanics_critical_crack_length(stress, fracture_toughness, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsBasquinStressAmplitude(double cycles_to_failure, double fatigue_strength_coefficient, double fatigue_exponent, long out) { mm::material_mechanics_basquin_stress_amplitude(cycles_to_failure, fatigue_strength_coefficient, fatigue_exponent, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsBasquinCyclesToFailure(double stress_amplitude, double fatigue_strength_coefficient, double fatigue_exponent, long out) { mm::material_mechanics_basquin_cycles_to_failure(stress_amplitude, fatigue_strength_coefficient, fatigue_exponent, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsCoffinMansonStrainAmplitude(double cycles_to_failure, double ductility_coefficient, double ductility_exponent, long out) { mm::material_mechanics_coffin_manson_strain_amplitude(cycles_to_failure, ductility_coefficient, ductility_exponent, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsGoodmanCorrection(double stress_amplitude, double mean_stress, double ultimate_tensile, long out) { mm::material_mechanics_goodman_correction(stress_amplitude, mean_stress, ultimate_tensile, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsNortonCreepRate(double stress, double temperature, double a, double n, double activation_energy, double gas_constant, long out) { mm::material_mechanics_norton_creep_rate(stress, temperature, a, n, activation_energy, gas_constant, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsBeamBendingStress(double bending_moment, double distance_from_neutral_axis, double area_moment_of_inertia, long out) { mm::material_mechanics_beam_bending_stress(bending_moment, distance_from_neutral_axis, area_moment_of_inertia, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsBeamDeflectionCenterPointLoad(double load, double span, double youngs_modulus, double moment_of_inertia, long out) { mm::material_mechanics_beam_deflection_center_point_load(load, span, youngs_modulus, moment_of_inertia, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsEulerBucklingLoad(double youngs_modulus, double moment_of_inertia, double effective_length_factor, double column_length, long out) { mm::material_mechanics_euler_buckling_load(youngs_modulus, moment_of_inertia, effective_length_factor, column_length, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsSlendernessRatio(double effective_length_factor, double column_length, double radius_of_gyration, long out) { mm::material_mechanics_slenderness_ratio(effective_length_factor, column_length, radius_of_gyration, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsPrincipalStresses(double sx, double sy, double sz, double txy, double tyz, double tzx, long out) { mm::material_mechanics_principal_stresses(sx, sy, sz, txy, tyz, tzx, pm::<f64>(out)).0 as jbyte });
jni!(boolean materialMechanicsMinersDamage(long ratios, int count, long out) { mm::material_mechanics_miners_damage(p::<f64>(ratios), checked_u32_from_jint(count), pm::<f64>(out)).0 as jbyte });

// =========================================================================
// Thermodynamics — ideal gas law & polytropic processes
// =========================================================================
jni!(boolean thermodynamicsIdealGasPressure(double volume, double moles, double temperature, long out) { th::thermodynamics_ideal_gas_pressure(volume, moles, temperature, pm::<f64>(out)).0 as jbyte });
jni!(boolean thermodynamicsIdealGasVolume(double pressure, double moles, double temperature, long out) { th::thermodynamics_ideal_gas_volume(pressure, moles, temperature, pm::<f64>(out)).0 as jbyte });
jni!(boolean thermodynamicsIdealGasTemperature(double pressure, double volume, double moles, long out) { th::thermodynamics_ideal_gas_temperature(pressure, volume, moles, pm::<f64>(out)).0 as jbyte });
jni!(boolean thermodynamicsPolytropicPressure(double p1, double v1, double v2, double gamma, long out) { th::thermodynamics_polytropic_pressure(p1, v1, v2, gamma, pm::<f64>(out)).0 as jbyte });
jni!(boolean thermodynamicsPolytropicWork(double p1, double v1, double p2, double v2, double gamma, long out) { th::thermodynamics_polytropic_work(p1, v1, p2, v2, gamma, pm::<f64>(out)).0 as jbyte });
#[cfg(feature = "anvilkit-bridge")]
jni!(int anvilKitAppSyncToWorld(long app, long world) {
    ak::anvilkit_app_sync_to_world(m::<AKH>(app), wm(world)) as jint
});
#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppEntityToBody(long app, long entity_bits) {
    handle_or_fail(ak::anvilkit_app_entity_to_body(cp::<AKH>(app), entity_bits as u64) as u64)
});
#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppEntityToCollider(long app, long entity_bits) {
    handle_or_fail(ak::anvilkit_app_entity_to_collider(cp::<AKH>(app), entity_bits as u64) as u64)
});
#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyAeroSurfaces(long app, long world, long entity_bits, double wind_x, double wind_y, double wind_z, double air_density, long surfaces, int surface_count, int wake_up, long out_report) {
    ak::anvilkit_app_apply_aero_surfaces(m::<AKH>(app), wm(world), entity_bits as u64, v3(wind_x, wind_y, wind_z), air_density, p::<AeroSurface>(surfaces), u32_from_jint(surface_count), jb(wake_up), pm::<AeroForceReport>(out_report)).0 as jbyte
});
#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyAeroVoxelGrid(long app, long world, long entity_bits, double wind_x, double wind_y, double wind_z, double air_density, long voxels, int size_x, int size_y, int size_z, double voxel_size, double origin_x, double origin_y, double origin_z, double drag_coefficient, double lift_coefficient, int wake_up, long out_report) {
    ak::anvilkit_app_apply_aero_voxel_grid(m::<AKH>(app), wm(world), entity_bits as u64, v3(wind_x, wind_y, wind_z), air_density, p::<u8>(voxels), u32_from_jint(size_x), u32_from_jint(size_y), u32_from_jint(size_z), voxel_size, v3(origin_x, origin_y, origin_z), drag_coefficient, lift_coefficient, jb(wake_up), pm::<AeroForceReport>(out_report)).0 as jbyte
});
#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyFluidAabbForces(long app, long world, long entity_bits, double center_x, double center_y, double center_z, double half_x, double half_y, double half_z, double density, double linear_drag, double quadratic_drag, double angular_drag, double flow_x, double flow_y, double flow_z, double gravity_x, double gravity_y, double gravity_z, double body_half_x, double body_half_y, double body_half_z, double body_volume, int wake_up, long out_report) {
    ak::anvilkit_app_apply_fluid_aabb_forces(
        m::<AKH>(app),
        wm(world),
        entity_bits as u64,
        FluidVolume {
            center: v3(center_x, center_y, center_z),
            half_extents: v3(half_x, half_y, half_z),
            density,
            linear_drag,
            quadratic_drag,
            angular_drag,
            flow_velocity: v3(flow_x, flow_y, flow_z),
            gravity: v3(gravity_x, gravity_y, gravity_z),
        },
        v3(body_half_x, body_half_y, body_half_z),
        body_volume,
        jb(wake_up),
        pm::<FluidForceReport>(out_report)
    ).0 as jbyte
});
#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyTrajectoryForces(long app, long world, long entity_bits, double gravity_x, double gravity_y, double gravity_z, double flow_x, double flow_y, double flow_z, double mass, double reference_area, double density, double drag_coefficient, double lift_coefficient, double lift_x, double lift_y, double lift_z, int wake_up, long out_report) {
    ak::anvilkit_app_apply_trajectory_forces(
        m::<AKH>(app),
        wm(world),
        entity_bits as u64,
        TrajectoryEnvironment {
            gravity: v3(gravity_x, gravity_y, gravity_z),
            flow_velocity: v3(flow_x, flow_y, flow_z),
            mass,
            reference_area,
            density,
            drag_coefficient,
            lift_coefficient,
            lift_direction: v3(lift_x, lift_y, lift_z),
        },
        jb(wake_up),
        pm::<TrajectoryForceReport>(out_report)
    ).0 as jbyte
});

jni!(double spaceKeplerPeriod(double mu, double semi_major_axis) { sf::space_kepler_period(mu, semi_major_axis) });
jni!(double spaceKeplerSemiMajorAxis(double mu, double period) { sf::space_kepler_semi_major_axis(mu, period) });
jni!(boolean spaceHohmannTransfer(double mu, double radius1, double radius2, long out_transfer) {
    sf::space_hohmann_transfer(mu, radius1, radius2, pm::<HohmannTransfer>(out_transfer)).0 as jbyte
});
jni!(boolean spaceAtmosphericDragAcceleration(double vx, double vy, double vz, double avx, double avy, double avz, double density, double drag_coefficient, double area, double mass, long out_acceleration) {
    sf::space_atmospheric_drag_acceleration(v3(vx, vy, vz), v3(avx, avy, avz), density, drag_coefficient, area, mass, pm::<Vec3>(out_acceleration)).0 as jbyte
});
jni!(boolean spaceApplyAtmosphericDragToBody(long world, long body, double avx, double avy, double avz, double density, double drag_coefficient, double area, double mass, int wake_up, long out_acceleration) {
    sf::space_apply_atmospheric_drag_to_body(wm(world), body as RRaw, v3(avx, avy, avz), density, drag_coefficient, area, mass, jb(wake_up), pm::<Vec3>(out_acceleration)).0 as jbyte
});
jni!(boolean spaceTriadAttitude(double b1x, double b1y, double b1z, double b2x, double b2y, double b2z, double r1x, double r1y, double r1z, double r2x, double r2y, double r2z, long out_attitude) {
    sf::space_triad_attitude(v3(b1x, b1y, b1z), v3(b2x, b2y, b2z), v3(r1x, r1y, r1z), v3(r2x, r2y, r2z), pm::<Quat>(out_attitude)).0 as jbyte
});
jni!(boolean spaceQuaternionDerivative(double qi, double qj, double qk, double qw, double wx, double wy, double wz, long out_derivative) {
    sf::space_quaternion_derivative(qt(qi, qj, qk, qw), v3(wx, wy, wz), pm::<QuaternionDerivative>(out_derivative)).0 as jbyte
});
jni!(boolean spaceEkfPredictScalar(double state, double covariance, double nonlinear_delta, double jacobian, double process_noise, long out_prediction) {
    sf::space_ekf_predict_scalar(state, covariance, nonlinear_delta, jacobian, process_noise, pm::<ScalarKalman>(out_prediction)).0 as jbyte
});
jni!(double spaceEkfGainScalar(double covariance, double measurement_jacobian, double measurement_noise) {
    sf::space_ekf_gain_scalar(covariance, measurement_jacobian, measurement_noise)
});
jni!(boolean spaceEkfUpdateScalar(double predicted_state, double predicted_covariance, double measurement, double predicted_measurement, double kalman_gain, double measurement_jacobian, long out_update) {
    sf::space_ekf_update_scalar(predicted_state, predicted_covariance, measurement, predicted_measurement, kalman_gain, measurement_jacobian, pm::<ScalarKalman>(out_update)).0 as jbyte
});

jni!(long rtreeCreate() { ptr_or_fail(rt::rtree_create()) });
jni!(void rtreeDestroy(long tree) { rt::rtree_destroy(m::<RTH>(tree)); });
jni!(void rtreeClear(long tree) { rt::rtree_clear(m::<RTH>(tree)); });
jni!(int rtreeLen(long tree) { rt::rtree_len(cp::<RTH>(tree)) as jint });
jni!(boolean rtreeInsert(long tree, long id, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) { rt::rtree_insert(m::<RTH>(tree), id as u64, aa(min_x,min_y,min_z,max_x,max_y,max_z)).0 as jbyte });
jni!(boolean rtreeUpdate(long tree, long id, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) { rt::rtree_update(m::<RTH>(tree), id as u64, aa(min_x,min_y,min_z,max_x,max_y,max_z)).0 as jbyte });
jni!(boolean rtreeRemove(long tree, long id) { rt::rtree_remove(m::<RTH>(tree), id as u64).0 as jbyte });
jni!(void rtreeRebuild(long tree) { rt::rtree_rebuild(m::<RTH>(tree)); });
jni!(int rtreeQueryAabbCount(long tree, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) { rt::rtree_query_aabb_count(m::<RTH>(tree), aa(min_x,min_y,min_z,max_x,max_y,max_z)) as jint });
jni!(int rtreeQueryAabb(long tree, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, long out_ids, int capacity) { rt::rtree_query_aabb(m::<RTH>(tree), aa(min_x,min_y,min_z,max_x,max_y,max_z), pm::<u64>(out_ids), u32_from_jint(capacity)) as jint });

jni!(long crbTreeCreate() { ptr_or_fail(crt::crb_tree_create()) });
jni!(void crbTreeDestroy(long tree) { crt::crb_tree_destroy(m::<CRTH>(tree)); });
jni!(void crbTreeClear(long tree) { crt::crb_tree_clear(m::<CRTH>(tree)); });
jni!(int crbTreeLen(long tree) { crt::crb_tree_len(cp::<CRTH>(tree)) as jint });
jni!(boolean crbTreeInsert(long tree, long id, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) { crt::crb_tree_insert(m::<CRTH>(tree), id as u64, aa(min_x,min_y,min_z,max_x,max_y,max_z)).0 as jbyte });
jni!(boolean crbTreeUpdate(long tree, long id, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) { crt::crb_tree_update(m::<CRTH>(tree), id as u64, aa(min_x,min_y,min_z,max_x,max_y,max_z)).0 as jbyte });
jni!(boolean crbTreeRemove(long tree, long id) { crt::crb_tree_remove(m::<CRTH>(tree), id as u64).0 as jbyte });
jni!(int crbTreeQueryAabbCount(long tree, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) { crt::crb_tree_query_aabb_count(cp::<CRTH>(tree), aa(min_x,min_y,min_z,max_x,max_y,max_z)) as jint });
jni!(int crbTreeQueryAabb(long tree, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, long out_ids, int capacity) { crt::crb_tree_query_aabb(cp::<CRTH>(tree), aa(min_x,min_y,min_z,max_x,max_y,max_z), pm::<u64>(out_ids), u32_from_jint(capacity)) as jint });

// =========================================================================
// Zero-copy bridge functions — eliminate per-frame JNI allocation
// =========================================================================
use mps_core::rapier::bridge as br;

jni!(int bridgeBulkBodySnapshot(long world, long out_address, int capacity) {
    br::bulk_body_snapshot_to_direct_buffer(wcp(world), out_address, capacity) as jint
});

jni!(boolean bridgeVec3ToSlot(double x, double y, double z, long slot) {
    unsafe { br::write_vec3_to_slot(slot, v3(x, y, z)) }.into()
});

jni!(boolean bridgeQuatToSlot(double i, double j, double k, double w, long slot) {
    unsafe { br::write_quat_to_slot(slot, qt(i, j, k, w)) }.into()
});

jni!(int bridgeWriteF64Slice(long values, int value_count, long slot, int capacity) {
    if value_count < 0 {
        er::set_error(er::ERR_INVALID_ARGUMENT, "invalid value count");
        return 0;
    }
    if value_count == 0 {
        return unsafe { br::write_f64_slice(slot, &[], capacity) as jint };
    }
    if values == 0 {
        er::set_error(er::ERR_NULL_POINTER, "values is null");
        return 0;
    }
    let v = unsafe { std::slice::from_raw_parts(p::<f64>(values), value_count as usize) };
    unsafe { br::write_f64_slice(slot, v, capacity) as jint }
});

jni!(long bridgeVoxelColliderFromDirectBuffer(long world, long voxel_address, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    handle_or_fail(br::voxel_collider_from_direct_buffer(wm(world), voxel_address, size_x, size_y, size_z, voxel_size_x, voxel_size_y, voxel_size_z, origin_x, origin_y, origin_z, mode, dynamic_body != 0, small_voxel_limit, mesh_voxel_limit) as u64)
});

// =========================================================================
// Shared Arena — zero-JNI physics state read/write
// =========================================================================

jni!(boolean worldCreateSharedArena(long world, int max_bodies, int max_colliders, int max_events, int max_commands, long out_address, long out_size) {
    wo::world_create_shared_arena(wm(world), u32_from_jint(max_bodies), u32_from_jint(max_colliders), u32_from_jint(max_events), u32_from_jint(max_commands), pm::<u64>(out_address), pm::<u64>(out_size)).0 as jbyte
});
jni!(void worldDestroySharedArena(long world) { wo::world_destroy_shared_arena(wm(world)); });
jni!(long worldGetSharedArenaAddress(long world) { wo::world_get_shared_arena_address(wcp(world)) as jlong });
jni!(long worldGetSharedArenaSize(long world) { wo::world_get_shared_arena_size(wcp(world)) as jlong });
/// Returns the arena wrapped as a Java DirectByteBuffer.
///
/// This uses `NewDirectByteBuffer` — a standard JNI API since Java 1.4.
/// The returned ByteBuffer wraps the native arena memory directly, enabling
/// zero-JNI reads/writes from pure `java.nio.ByteBuffer` / `java.nio.DoubleBuffer`.
#[unsafe(export_name = "Java_org_polaris2023_mps_MPSNative_worldGetArenaDirectByteBuffer")]
#[allow(non_snake_case)]
pub extern "system" fn worldGetArenaDirectByteBuffer(
    env: JNIEnv,
    _class: jclass,
    world: jlong,
) -> ljni::sys::jobject {
    catch_unwind(AssertUnwindSafe(|| {
        let world = world as *mut WH;
        let addr = wo::world_get_shared_arena_address(world);
        let size = wo::world_get_shared_arena_size(world);
        if addr == 0 || size == 0 {
            return std::ptr::null_mut();
        }
        let env_raw: *mut JNIEnv = &raw const env as *mut _;
        let env = unsafe { &mut *env_raw };
        unsafe { env.new_direct_byte_buffer(addr as _, size as _) }
            .map(|bb| bb.as_raw())
            .unwrap_or(std::ptr::null_mut())
    }))
    .unwrap_or(std::ptr::null_mut())
}

// =========================================================================
// Space flight — apply-to-body functions
//
// NOTE: These accept `out_accel` as a native-memory output pointer (long).
// Callers allocate 3×f64 (=24 bytes) of native memory and pass the address.
// =========================================================================

jni!(boolean spaceApplyJ2ForceToBody(long world, long body, double mu, double equatorial_radius, double j2, double mass, int wake_up, long out_acceleration) {
    sf::space_apply_j2_force_to_body(wm(world), body as RRaw, mu, equatorial_radius, j2, mass, jb(wake_up), pm::<Vec3>(out_acceleration)).0 as jbyte
});

jni!(boolean spaceApplySolarRadiationPressureToBody(long world, long body, double sun_x, double sun_y, double sun_z, double solar_flux, double reflectivity, double area, double mass, int wake_up, long out_acceleration) {
    sf::space_apply_solar_radiation_pressure_to_body(wm(world), body as RRaw, v3(sun_x, sun_y, sun_z), solar_flux, reflectivity, area, mass, jb(wake_up), pm::<Vec3>(out_acceleration)).0 as jbyte
});

jni!(boolean spaceApplyGravityGradientTorqueToBody(long world, long body, double ix, double iy, double iz, double mu, int wake_up, long out_torque) {
    sf::space_apply_gravity_gradient_torque_to_body(wm(world), body as RRaw, v3(ix, iy, iz), mu, jb(wake_up), pm::<Vec3>(out_torque)).0 as jbyte
});

// =========================================================================
// Cosmos -- space rigid-body simulation (mps-cosmos)
//
// Unlike the `mps-core` world, `CosmosWorld` is a standalone
// physics world aimed at orbital simulation: it owns its `RigidBodySet`/`PhysicsPipeline` and only reuses
// the pure computation of `mps-formula`. Here a set of its core `pub` APIs is wrapped as JNI exports,
// so the Java side can run space-scenario drills.
//
// Handle conventions:
//   `long world`   -- `*mut CosmosWorld`
//   `long builder` -- `*mut RigidBodyBuilder` (returned by `cosmosSatelliteBuilder` /
//                     `cosmosFixedBodyBuilder`; **ownership transfers on insert**
//                     to `CosmosWorld`; if not inserted the caller releases it with
//                     `cosmosBuilderDestroy`)
//   `long body`    -- a single value packing `RigidBodyHandle` via `into_raw_parts()`:
//                     64 bits (high 32 = index, low 32 = generation). It is not
//                     split into two jints so that it lines up in the ABI with rapier's
//                     `RigidBodyHandleRaw` (the latter is also a single u64).
// =========================================================================
use mps_cosmos::gravity::CelestialSource;
use mps_cosmos::world::{
    CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult, StepSkipReason,
};
use mps_cosmos::{RigidBodyBuilder, RigidBodyHandle, Vector};

/// `RigidBodyHandle` <-> `jlong` packing. The high 32 bits hold the index, the low 32 hold
/// generation -- matching the order of `RigidBodyHandle::into_raw_parts()`.
///
/// **Result +1**: `(idx = 0, generation = 0)` is a legal handle for the first rigid body; packing it as 0 would collide
/// with the "failure" sentinel (the Java side writes `if (handle != 0)`), so a valid handle would be discarded as failure.
fn pack_handle(h: RigidBodyHandle) -> jlong {
    let (idx, generation) = h.into_raw_parts();
    (((idx as u64) << 32) | (generation as u64)).wrapping_add(1) as i64
}

fn unpack_handle(packed: jlong) -> RigidBodyHandle {
    let raw = (packed as u64).checked_sub(1).unwrap_or(u64::MAX);
    let idx = ((raw >> 32) & 0xFFFF_FFFF) as u32;
    let generation = (raw & 0xFFFF_FFFF) as u32;
    RigidBodyHandle::from_raw_parts(idx, generation)
}

/// Get `&'static CelestialBody` from a `CelestialBodyId` (integer 0..=9); an invalid id yields
/// `None`. Mirrors `mps_formula::celestial_data::celestial_body_id_from_u32`.
fn celestial_by_id(id: jint) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
    let id = u32::try_from(id).ok()?;
    mps_formula::celestial_data::celestial_body_id_from_u32(id)
        .map(mps_formula::celestial_data::get_celestial_body)
}

/// Take a mutable reference to the `RigidBodyBuilder` behind the raw pointer (for the builder's chained setters).
/// 0 (null) returns `None` (consistent with the catch_unwind fallback, avoiding a panic).
fn builder_mut(builder: jlong) -> Option<&'static mut RigidBodyBuilder> {
    if builder == 0 {
        return None;
    }
    unsafe { (builder as *mut RigidBodyBuilder).as_mut() }
}

// Build a dynamic rigid-body builder (mass in kg, initial position/velocity). Returns a `*mut` pointer
// to Java; it is later handed to `cosmosInsertBody` for insertion.
jni_space!(long cosmosSatelliteBuilder(double mass, double px, double py, double pz, double vx, double vy, double vz, double radius) {
    ptr_or_fail(Box::into_raw(Box::new(
        mps_cosmos::bodies::satellite_builder(mass, Vector::new(px, py, pz), Vector::new(vx, vy, vz), radius)
    )))
});
// Build a fixed (static) rigid-body builder -- suited to being the central body of an n-body gravity source.
jni_space!(long cosmosFixedBodyBuilder(double px, double py, double pz) {
    ptr_or_fail(Box::into_raw(Box::new(
        mps_cosmos::bodies::fixed_body_builder(Vector::new(px, py, pz))
    )))
});
// Chain-set common builder properties such as inertia/damping before handing it to `cosmosInsertBody`. Here
// the most commonly used ones are exposed: linear/angular damping, translation lock and `gravity_scale`.
jni_space!(void cosmosBuilderSetLinearDamping(long builder, double value) {
    if let Some(b) = builder_mut(builder) { b.linear_damping = value; }
});
jni_space!(void cosmosBuilderSetAngularDamping(long builder, double value) {
    if let Some(b) = builder_mut(builder) { b.angular_damping = value; }
});
jni_space!(void cosmosBuilderSetGravityScale(long builder, double value) {
    if let Some(b) = builder_mut(builder) { b.gravity_scale = value; }
});
// **Enable** translation lock (the dynamic body no longer translates, it can only rotate).
// `RigidBodyBuilder::lock_translations` is a chained API that consumes self, so it is rewritten
// **in place** here: `ptr::read` takes the value out, it is transformed, then `ptr::write` puts it back into the same memory,
// which is equivalent to a trailing `.lock_translations()` while the address in the caller's hand stays valid.
//
// The old form was `Box::from_raw` -> transform -> `Box::into_raw(Box::new(..))` with the new address
// dropped into `let _ =`: the old allocation was freed and the Java-side `long` became a dangling pointer -- any later
// `cosmosBuilderSet*` was a use-after-free, `cosmosWorldInsertBody` did a
// `Box::from_raw` on a wild pointer (which even "looks normal" when the allocator reuses the same address),
// and `cosmosBuilderDestroy` was a double free.
jni_space!(void cosmosBuilderLockTranslations(long builder) {
    if builder == 0 {
        return;
    }
    let raw = builder as *mut RigidBodyBuilder;
    // SAFETY: `raw` is non-null and points at a live builder allocated by
    // `cosmosSatelliteBuilder` / `cosmosFixedBodyBuilder`. `read` moves the value out
    // and `write` puts the transformed value back into the same allocation, so the
    // address handed to Java stays valid.
    unsafe {
        let owned = std::ptr::read(raw);
        std::ptr::write(raw, owned.lock_translations());
    }
});
// Explicitly release an **uninserted** builder. After inserting via `cosmosInsertBody` ownership has
// already transferred; do **not** call this function again (it would double-free).
jni_space!(void cosmosBuilderDestroy(long builder) {
    if builder != 0 { drop(unsafe { Box::from_raw(builder as *mut RigidBodyBuilder) }); }
});

// Create a `CosmosWorld`.
//
// Parameters:
// - `dt`: integration step (seconds), valid range `0 < dt <= 30`;
// - `solver_iterations`, `ccd_substeps`: rapier solver parameters;
// - `orbit_integration`: 0 = `RapierForce` (default), 1 = `Verlet`,
//   2 = `Yoshida4`, 3 = `Yoshida4Kahan`, 4 = `ForestRuth8`, 5 = `ForestRuth8Kahan`;
// - `verlet_substeps`: internal substep count of the Verlet path (>=1, only effective in `Verlet` mode);
// - `n_body_softening_sq`: n-body mutual-gravity softening term squared (m^2), 0 means no softening.
jni_space!(long cosmosWorldCreate(double dt, int solver_iterations, int ccd_substeps, int orbit_integration, int verlet_substeps, double n_body_softening_sq) {
    let orbit_integration = match u32_from_jint(orbit_integration) {
        1 => OrbitIntegration::Verlet,
        2 => OrbitIntegration::Yoshida4,
        3 => OrbitIntegration::Yoshida4Kahan,
        4 => OrbitIntegration::ForestRuth8,
        5 => OrbitIntegration::ForestRuth8Kahan,
        _ => OrbitIntegration::RapierForce,
    };
    let cfg = CosmosWorldConfig {
        gravity: Vector::ZERO,
        dt,
        solver_iterations: u32_from_jint(solver_iterations),
        ccd_substeps: u32_from_jint(ccd_substeps),
        n_body_softening_sq,
        central_body: None,
        orbit_integration,
        verlet_substeps: u32_from_jint(verlet_substeps).max(1),
        ..CosmosWorldConfig::default()
    };
    ptr_or_fail(Box::into_raw(Box::new(CosmosWorld::new(cfg))))
});
jni_space!(void cosmosWorldDestroy(long world) {
    if world != 0 { drop(unsafe { Box::from_raw(world as *mut CosmosWorld) }); }
});

// Set the sun position (reference for the light-pressure direction).
jni_space!(void cosmosWorldSetSunPosition(long world, double x, double y, double z) {
    if let Some(w) = unsafe { (world as *mut CosmosWorld).as_mut() } {
        w.set_sun_position(Vector::new(x, y, z));
    }
});

// Set the n-body central body (by integer id: 0=Sun,1=Mercury,2=Venus,3=Earth,4=Moon,
// 5=Mars,6=Jupiter,7=Saturn,8=Uranus,9=Neptune). `id < 0` clears the central body.
jni_space!(boolean cosmosWorldSetCentralBody(long world, int id) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return Bool::FALSE.0 as jbyte; };
    let body = if id < 0 { None } else { celestial_by_id(id) };
    w.set_central_body(body);
    Bool::TRUE.0 as jbyte
});

// Register a celestial gravity source. See `cosmosWorldSetCentralBody` for `celestial_id`;
// `max_sh_degree` caps the highest order of the spherical-harmonic expansion (bounded by `body.max_degree`).
// Returns the index of the source registered in the world (>=0 success; -1 bad argument).
jni_space!(int cosmosWorldAddCelestial(long world, int celestial_id, int max_sh_degree) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return -1; };
    let Some(body) = celestial_by_id(celestial_id) else { return -1; };
    let src = CelestialSource::new(body, u32_from_jint(max_sh_degree));
    w.add_celestial(src) as jint
});

// Register an already inserted rigid body as an n-body mutual-gravity point-mass source (given mass in kg).
jni_space!(boolean cosmosWorldAddNBody(long world, long body, double mass) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return Bool::FALSE.0 as jbyte; };
    w.add_n_body(unpack_handle(body), mass);
    Bool::TRUE.0 as jbyte
});

// One shot: insert the builder and register its mass as an n-body source. Builder ownership transfers
// (do not call `cosmosBuilderDestroy` after insertion). Returns the packed body handle (0 = failure).
jni_space!(long cosmosWorldInsertBodyAsGravitySource(long world, long builder, double mass) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return -1; };
    if builder == 0 { return -1; }
    let b = *unsafe { Box::from_raw(builder as *mut RigidBodyBuilder) };
    handle_or_fail(pack_handle(w.insert_body_as_gravity_source(b, mass)) as u64)
});

// Insert the builder and return the packed body handle (0 = failure). Builder ownership transfers.
jni_space!(long cosmosWorldInsertBody(long world, long builder) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return -1; };
    if builder == 0 { return -1; }
    let b = *unsafe { Box::from_raw(builder as *mut RigidBodyBuilder) };
    handle_or_fail(pack_handle(w.insert_body(b)) as u64)
});

// Set the environmental perturbation configuration of a rigid body (atmospheric drag + solar light pressure + solar-wind dynamic pressure +
// Chandrasekhar dynamical friction -- the 11-parameter extension is the new moonshoot4 interface: the solar-wind and
// dynamical-friction signature is backward compatible, and `..Default::default()` guarantees that zero means off).
// The old Kotlin side used the 9-arg `cosmosWorldSetPerturbation(legacy)`; the added extension parameters go through
// `cosmosWorldSetPerturbationExt` to switch on solar wind / dynamical friction and other extensions explicitly.
jni_space!(boolean cosmosWorldSetPerturbation(
    long world, long body,
    double drag_coefficient, double area, int enable_drag,
    double reflectivity, double optical_area, int enable_solar
) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return Bool::FALSE.0 as jbyte; };
    w.set_perturbation(unpack_handle(body), mps_cosmos::world::PerturbationConfig {
        drag_coefficient, area, enable_drag: enable_drag != 0,
        reflectivity, optical_area, enable_solar: enable_solar != 0,
        ..Default::default()
    });
    Bool::TRUE.0 as jbyte
});

// Extended form: switches on all 4 kinds of environmental perturbation force (see also cosmos_world_set_perturbation).
// The legacy version had only atmospheric drag and light pressure; this adds solar-wind dynamic pressure and Chandrasekhar dynamical friction).
jni_space!(boolean cosmosWorldSetPerturbationExt(
    long world, long body,
    double drag_coefficient, double area, int enable_drag,
    double reflectivity, double optical_area, int enable_solar,
    double solar_wind_proton_density, double solar_wind_speed,
    double solar_wind_area, int enable_solar_wind,
    double friction_background_density, double friction_coulomb_log,
    int enable_dynamical_friction
) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return Bool::FALSE.0 as jbyte; };
    w.set_perturbation(unpack_handle(body), mps_cosmos::world::PerturbationConfig {
        drag_coefficient, area, enable_drag: enable_drag != 0,
        reflectivity, optical_area, enable_solar: enable_solar != 0,
        solar_wind_proton_density, solar_wind_speed, solar_wind_area,
        enable_solar_wind: enable_solar_wind != 0,
        friction_background_density, friction_coulomb_log,
        enable_dynamical_friction: enable_dynamical_friction != 0,
        enable_eclipse: false,
        enable_tidal: false,
        love_number_k2: 0.299,
        tidal_q: 12.0,
        tidal_radius: 0.0,
    });
    Bool::TRUE.0 as jbyte
});

// Advance one step and return a `StepResult` encoded as an `int`:
// - `>0`: `Stepped(n)` -- the actually advanced seconds ×1000 (i.e. n_millisec);
// - `-1`: `Substepped` (completed via substeps; the exact substep count / substep dt does not fit in a single int,
//   use `cosmosWorldStepDetailed` for details);
// - `-2`: `Skipped(NonFinite)` (dt is NaN/Inf);
// - `-3`: `Skipped(NonPositive)` (dt <= 0);
// - `-4`: `Skipped(TooLarge)` (dt exceeds the hard cap of 30s).
//
// The "pack into a single int" design keeps the common Java-side `if (r > 0)` check simple.
jni_space!(int cosmosWorldStep(long world, double dt) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return -2; };
    match w.step(dt) {
        StepResult::Stepped(n) => ((n * 1000.0).round() as i64).max(1) as jint,
        StepResult::Substepped { .. } => -1,
        StepResult::Skipped(StepSkipReason::NonFinite) => -2,
        StepResult::Skipped(StepSkipReason::NonPositive) => -3,
        StepResult::Skipped(StepSkipReason::TooLarge) => -4,
    }
});

// `step_n`: advance `dt` `n` times in a loop; if any step is invalid the whole batch is rejected.
// Returns 0 = success; 1 = NonFinite; 2 = NonPositive; 3 = TooLarge.
jni_space!(int cosmosWorldStepN(long world, double dt, int n) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return 1; };
    match w.step_n(dt, u32_from_jint(n)) {
        Ok(()) => 0,
        Err(StepSkipReason::NonFinite) => 1,
        Err(StepSkipReason::NonPositive) => 2,
        Err(StepSkipReason::TooLarge) => 3,
    }
});

// Read the body's current position (3×f64). `out_translation` points to a 24-byte native buffer.
// Returns 1 = written; 0 = invalid handle or world is null.
jni_space!(int cosmosBodyTranslationOut(long world, long body, long out_translation) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return 0; };
    let Some(p) = w.body_translation(unpack_handle(body)) else { return -1; };
    if let Some(out) = unsafe { pm::<Vec3>(out_translation).as_mut() } {
        out.x = p.x; out.y = p.y; out.z = p.z;
    }
    1
});

// Read the body's current linear velocity (3×f64). Returns 1 = written; 0 = failure.
jni_space!(int cosmosBodyLinvelOut(long world, long body, long out_linvel) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return 0; };
    let Some(v) = w.body_linvel(unpack_handle(body)) else { return -1; };
    if let Some(out) = unsafe { pm::<Vec3>(out_linvel).as_mut() } {
        out.x = v.x; out.y = v.y; out.z = v.z;
    }
    1
});

// cosmos floating origin: manual recenter. Takes (px,py,pz) as the new origin and translates all rigid bodies and gravity sources
// together; `out_offset` receives `-(px,py,pz)`. Returns 1 = performed.
// Unlike the core `worldAutoRecenter`, a cosmos world holds only rigid bodies + celestial sources,
// so it can translate unconditionally (there are no soft bodies/fluids/granular bodies to move along).
jni_space!(int cosmosWorldRecenter(long world, double px, double py, double pz, long out_offset) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return 0; };
    let offset = w.recenter(Vector::new(px, py, pz));
    if let Some(out) = unsafe { pm::<Vec3>(out_offset).as_mut() } {
        out.x = offset.x; out.y = offset.y; out.z = offset.z;
    }
    1
});

// cosmos floating origin: auto recenter. Performed only when the pivot body is more than `threshold` metres from the origin.
// Returns 1 = performed (`out_offset` valid); 0 = not performed (`out_offset` untouched).
jni_space!(int cosmosWorldAutoRecenter(long world, long pivot, double threshold, long out_offset) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return 0; };
    let (executed, offset) = w.auto_recenter(unpack_handle(pivot), threshold);
    if !executed {
        return 0;
    }
    if let Some(out) = unsafe { pm::<Vec3>(out_offset).as_mut() } {
        out.x = offset.x; out.y = offset.y; out.z = offset.z;
    }
    1
});

// Read the body mass (kg). `NaN` means an invalid handle.
jni_space!(double cosmosBodyMass(long world, long body) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return f64::NAN; };
    w.body_mass(unpack_handle(body)).unwrap_or(f64::NAN)
});

// Current number of dynamic rigid bodies.
jni_space!(int cosmosWorldDynamicBodyCount(long world) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return 0; };
    w.dynamic_body_count() as jint
});

// Number of dynamic rigid bodies (for sizing cosmosWorldDynamicBodySnapshot: obtain N first,
// then allocate `long[N]` and `double[N * 7]` direct buffers on the Java side). Parallel to the mps-core
// `worldDynamicBodySnapshotCount` ABI (see PERFORMANCE_ANALYSIS.MD §11.1/§12.1,
// the M1 + L1 landing baseline).
jni_space!(int cosmosWorldDynamicBodySnapshotCount(long world) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return 0; };
    w.dynamic_body_count() as jint
});

// Bulk-snapshot dynamic body handles + poses (7 f64 per body: pos3 + quat4). See
// the `cosmos_world_dynamic_body_snapshot` docs of mps-cosmos.
//
// **Signature parallels mps-core `worldDynamicBodySnapshot`**: `long world, long
// out_handles, long out_values, int capacity` -- `out_handles` / `out_values`
// are allocated on the Java side with `Unsafe.allocateMemory` / `ByteBuffer.allocateDirect`
// as **native direct-memory pointers** (not jbyteArray / jdoubleArray). That gives:
//   - 0 JNI env copies, 1 contiguous native memcpy;
//   - 0 short-lived Java heap objects, 0 minor-GC pressure (the §11.2 / M2 requirement of PERFORMANCE_ANALYSIS.MD
//     is satisfied automatically by this shape);
//   - the Java side can map it to `MappedByteBuffer` or `MemorySegment` (Java 22+ FFM
//     path), sharing one code template with the mps-core path.
//
// Recommended Java-side usage (replaces N round trips of cosmosBodyTranslationOut):
//   int n = cosmosWorldDynamicBodySnapshotCount(world);
//   long handlesPtr = Unsafe.allocateMemory(n * 8L);
//   long valuesPtr  = Unsafe.allocateMemory(n * 7L * 8);
//   int written = cosmosWorldDynamicBodySnapshot(world, handlesPtr, valuesPtr, n);
//   // values[i*7..i*7+3] = pos, values[i*7+3..i*7+7] = quat(i,j,k,w)
//
// Returns 0 when the capacity is invalid / world is null; the failure reason is reported by abiLastErrorCode().
jni_space!(int cosmosWorldDynamicBodySnapshot(
        long world,
        long out_handles,
        long out_values,
        int capacity
    ) {
    mps_cosmos::ffi::cosmos_world_dynamic_body_snapshot(
        world as isize as *const CosmosWorld,
        out_handles as isize as *mut u64,
        out_values as isize as *mut f64,
        u32_from_jint(capacity),
    ) as jint
});

// =========================================================================
// Cosmos Radio -- interstellar radio propagation (attached to the CosmosWorld)
//
// Reflector body positions are provided by the cosmos world's own rigid bodies (f64, no Java copies); transceiver
// state and signals are submitted in bulk by Java through native memory buffers; propagation results are read back in bulk.
// Every `cosmosWorldStep` advances one radio round at its tail.
// =========================================================================

// Enable the radio sub-world (idempotent).
jni_space!(boolean cosmosWorldEnableRadio(long world) {
    mps_cosmos::ffi::cosmos_world_enable_radio(world as isize as *mut CosmosWorld) as jbyte
});

// Query whether it is enabled.
jni_space!(boolean cosmosWorldRadioEnabled(long world) {
    mps_cosmos::ffi::cosmos_world_radio_enabled(world as isize as *const CosmosWorld) as jbyte
});

// Set the radio wave speed (m/s). Java calls it once after building the cosmos world.
jni_space!(boolean cosmosWorldRadioSetWaveSpeed(long world, double speed) {
    mps_cosmos::ffi::cosmos_world_radio_set_wave_speed(world as isize as *mut CosmosWorld, speed) as jbyte
});

// Read back the current radio wave speed (m/s).
jni_space!(double cosmosWorldRadioWaveSpeed(long world) {
    mps_cosmos::ffi::cosmos_world_radio_wave_speed(world as isize as *const CosmosWorld)
});

// Register a reflecting body (planet/star): `body` is the packed rigid-body handle, `radius` in metres.
jni_space!(boolean cosmosWorldRadioAddReflector(long world, long body, double radius) {
    mps_cosmos::ffi::cosmos_world_radio_add_reflector(
        world as isize as *mut CosmosWorld,
        body as u64,
        radius,
    ) as jbyte
});

// Remove a reflecting body.
jni_space!(void cosmosWorldRadioRemoveReflector(long world, long body) {
    mps_cosmos::ffi::cosmos_world_radio_remove_reflector(
        world as isize as *mut CosmosWorld,
        body as u64,
    );
});

// Unregister a single transceiver node. `nodeId` is a numeric id (not a bit-pattern encoding) -- matching
// how the `id` slot is written in `cosmosWorldRadioSubmitNodes`.
// The C ABI returns `void` while the Java side declares `boolean`, so this always returns 1 meaning "handled".
jni_space!(boolean cosmosWorldRadioRemoveNode(long world, long nodeId) {
    mps_cosmos::ffi::cosmos_world_radio_unregister_node(
        world as isize as *mut CosmosWorld,
        nodeId as f64,
    );
    1
});

// Submit transceiver nodes in bulk: `values` points to `count * 18` f64s (native direct memory).
// Per-node layout (in f64 order):
// `id, px,py,pz, vx,vy,vz, dx,dy,dz, frequency, power, sensitivity,
// rx_gain, tx_gain, beam_angle, owner_body, rx_beam_angle`
// id/owner_body are encoded with `f64::from_bits(u64)` (Java uses `Double.longBitsToDouble`).
// Whole-table overwrite semantics: the submitted node set is the complete set of online transceivers for this frame.
jni_space!(int cosmosWorldRadioSubmitNodes(long world, long values, int count) {
    let w = unsafe { (world as isize as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return 0; };
    let ptr = values as isize as *const f64;
    let n = u32_from_jint(count) as usize;
    let nodes = if n > 0 && !ptr.is_null() {
        let slice = unsafe { std::slice::from_raw_parts(ptr, n * 18) };
        slice
            .as_chunks::<18>()
            .0
            .iter()
            .map(|v| mps_cosmos::radio::RadioNode {
                id: v[0] as u64,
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
                rx_beam_angle: mps_cosmos::radio::sanitize_beam_angle(v[17]),
                owner_body: (v[16] != 0.0).then_some(v[16] as u64),
            })
            .collect()
    } else {
        Vec::new()
    };
    w.radio_set_nodes(nodes);
    n as jint
});

// Submit active signals in bulk: `values` points to `count * 16` f64s (native direct memory).
// Per-signal layout:
// `id, birth_ms, ox,oy,oz, ovx,ovy,ovz, odx,ody,odz,
// frequency, energy, tx_gain, beam_angle, owner_body`
// id/owner_body use `f64::from_bits(u64)` encoding. Waves are built outside directly; there is no "transmitter".
jni_space!(int cosmosWorldRadioSubmitSignals(long world, long values, int count) {
    let w = unsafe { (world as isize as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return 0; };
    let ptr = values as isize as *const f64;
    let n = u32_from_jint(count) as usize;
    if n == 0 || ptr.is_null() {
        return 0;
    }
    let slice = unsafe { std::slice::from_raw_parts(ptr, n * 16) };
    let signals: Vec<mps_cosmos::radio::ActiveSignal> = slice
        .as_chunks::<16>()
        .0
        .iter()
        .map(|v| mps_cosmos::radio::ActiveSignal {
            id: v[0] as u64,
            birth_ms: v[1] as u64,
            origin: Vector::new(v[2], v[3], v[4]),
            origin_vel: Vector::new(v[5], v[6], v[7]),
            origin_dir: Vector::new(v[8], v[9], v[10]),
            frequency: v[11],
            energy: v[12],
            tx_gain: v[13],
            beam_angle: v[14],
            owner_body: (v[15] != 0.0).then_some(v[15] as u64),
            schedule: Vec::new(),
            cursor: 0,
        })
        .collect();
    w.radio_submit_signals(signals);
    n as jint
});

// Take this round's propagation results: `out` points to `capacity * 4` f64s; returns the actual count.
jni_space!(int cosmosWorldRadioTakeResults(long world, long out, int capacity) {
    mps_cosmos::ffi::cosmos_world_radio_take_results(
        world as isize as *mut CosmosWorld,
        out as isize as *mut f64,
        u32_from_jint(capacity),
    ) as jint
});

// Explicitly advance one radio propagation round (call it after the celestial step).
jni_space!(boolean cosmosWorldRadioStep(long world) {
    mps_cosmos::ffi::cosmos_world_radio_step(world as isize as *mut CosmosWorld) as jbyte
});

// =========================================================================
// Cosmos reference-frame graph / frame scopes
//
// Multi-scale coexistence: every body lives in a reference frame and the authoritative coordinates are the **small in-frame coordinates**;
// `translation` is only a cached view in the root frame. Frame ids are `u32` (starting at 1, 0 = failure).
// Status codes are the `COSMOS_FRAME_*` of `mps_cosmos::ffi` (0 = success).
// =========================================================================

// Create a root frame and return its frame id (>= 1; 0 = failure).
jni_space!(int cosmosFrameAddRoot(long world) {
    mps_cosmos::ffi::cosmos_frame_add_root(world as isize as *mut CosmosWorld) as jint
});

// Create a child frame under parent, with the origin offset (dx,dy,dz) metres from the parent frame; returns the child frame id.
jni_space!(int cosmosFrameAddChild(long world, int parent, double dx, double dy, double dz) {
    mps_cosmos::ffi::cosmos_frame_add_child(
        world as isize as *mut CosmosWorld, parent as u32, dx, dy, dz,
    ) as jint
});

// Create a **spinning** frame under parent (planet-fixed frame): angular velocity (wx,wy,wz) rad/s.
// Bodies living in such a frame pick up Coriolis + centrifugal terms.
jni_space!(int cosmosFrameAddChildSpinning(long world, int parent, double dx, double dy, double dz,
        double wx, double wy, double wz) {
    mps_cosmos::ffi::cosmos_frame_add_child_spinning(
        world as isize as *mut CosmosWorld, parent as u32, dx, dy, dz, wx, wy, wz,
    ) as jint
});

// Set the frame angular velocity (0 = stop spinning). Returns 0 = success, otherwise a COSMOS_FRAME_* code.
jni_space!(int cosmosFrameSetAngularVelocity(long world, int frame, double wx, double wy, double wz) {
    mps_cosmos::ffi::cosmos_frame_set_angular_velocity(
        world as isize as *mut CosmosWorld, frame as u32, wx, wy, wz,
    ) as jint
});

// Set the frame orientation relative to its parent frame (quaternion qi,qj,qk,qw).
jni_space!(int cosmosFrameSetRotation(long world, int frame, double qi, double qj, double qk, double qw) {
    mps_cosmos::ffi::cosmos_frame_set_rotation(
        world as isize as *mut CosmosWorld, frame as u32, qi, qj, qk, qw,
    ) as jint
});

// Read the frame angular velocity (3×f64). Returns 1 = written, 0 = frame not found.
jni_space!(int cosmosFrameAngularVelocityOut(long world, int frame, long out_xyz) {
    mps_cosmos::ffi::cosmos_frame_angular_velocity_out(
        world as isize as *const CosmosWorld, frame as u32, pm::<f64>(out_xyz),
    ) as jint
});

// ── Standard hierarchy ──────────────────────────────────────────────
// Universe 0 -> galaxy 1 -> star domain 2 -> multi-star barycenter 3 -> star 4 -> planet 5 -> moon 6.
// Create child frames by hierarchy level; returns COSMOS_FRAME_LEVEL_OUT_OF_ORDER when the child level is not strictly deeper.
jni_space!(int cosmosFrameAddChildLeveled(long world, int parent,
        double dx, double dy, double dz, int level) {
    mps_cosmos::ffi::cosmos_frame_add_child_leveled(
        world as isize as *mut CosmosWorld, parent as u32, dx, dy, dz, level as u32,
    ) as jint
});

// Multi-star barycenter: set the frame origin to the mass-weighted centroid of several mass points.
// members is a flat [x,y,z,mass, ...] (groups of 4 f64); the coordinates are expressed in the parent frame.
jni_space!(int cosmosFrameSetBarycenter(long world, int frame, long members, int member_count) {
    mps_cosmos::ffi::cosmos_frame_set_barycenter(
        world as isize as *mut CosmosWorld, frame as u32,
        pm::<f64>(members), checked_u32_from_jint(member_count),
    ) as jint
});

// Read the hierarchy level declared by the frame; -1 if undeclared, -2 if the frame does not exist.
jni_space!(int cosmosFrameLevel(long world, int frame) {
    mps_cosmos::ffi::cosmos_frame_level(world as isize as *const CosmosWorld, frame as u32) as jint
});

// The frame's **human-readable name** (galaxy name / star-domain name / ...). It enters no computation and only serves diagnostics and archives
// (see §7); the Java side uses `String` directly instead of hand-rolling UTF-8 byte arrays.
jni_e_c!(int cosmosFrameSetName(env _env, class _class, long world, int frame, String name) {
    // Java `null` = clear the name, synonymous with `NULL` / length 0 on the C side. `null` and
    // "conversion failed" must **not** be merged into one check: the former is a legal intent, the latter must report an error, otherwise malformed input would silently clear the name.
    if name.is_null() {
        return mps_cosmos::ffi::cosmos_frame_set_name(
            world as isize as *mut CosmosWorld, frame as u32, std::ptr::null(), 0,
        ) as jint;
    }
    let Some(text) = crate::helper::jstring_to_string(_env, name) else {
        er::set_error(er::ERR_INVALID_ARGUMENT, "frame name is not a valid Java string");
        return er::ERR_INVALID_ARGUMENT as jint;
    };
    mps_cosmos::ffi::cosmos_frame_set_name(
        world as isize as *mut CosmosWorld, frame as u32, text.as_ptr(), text.len() as u32,
    ) as jint
});

// Read the frame name: the two-phase form (ask the length, then fetch) is hidden on the Java side, which gets a `String` directly.
// No name or frame not found -> `null` (Java's null expresses "absent" naturally).
jni_e_c!(String cosmosFrameName(env _env, class _class, long world, int frame) {
    let world = world as isize as *const CosmosWorld;
    let len = mps_cosmos::ffi::cosmos_frame_name_len(world, frame as u32);
    if len <= 0 {
        return std::ptr::null_mut();
    }
    let mut buf = vec![0u8; len as usize];
    let written = mps_cosmos::ffi::cosmos_frame_name_out(
        world, frame as u32, buf.as_mut_ptr(), len as u32,
    );
    if written != len {
        return std::ptr::null_mut();
    }
    match std::str::from_utf8(&buf) {
        Ok(text) => _env.new_string(text)
            .map(|value| value.as_raw())
            .unwrap_or(std::ptr::null_mut()),
        Err(_) => std::ptr::null_mut(),
    }
});

// Comet capture / escape: reparent a framed body across frames (position via NCA, velocity rebased).
// Returns 0 = success, otherwise a COSMOS_FRAME_* code (failure changes no state).
jni_space!(int cosmosBodyReparentFrame(long world, long body, int new_frame) {
    mps_cosmos::ffi::cosmos_body_reparent_frame(
        world as isize as *mut CosmosWorld, body as u64, new_frame as u32,
    ) as jint
});

// ── Star-domain i64/i128 uniform lattice ────────────────────────────
// The index is `i128` and the ABI/JNI always uses **48 bytes** (3 components × 16 bytes big-endian two's complement):
// the Java side can read it directly with `new BigInteger(byte[16])`, no custom decoding needed.
jni_e_c!(int cosmosFrameAddSector(env _env, class _class, long world, int galaxy, int edge_exp,
        byte_array index_bytes) {
    let Some(bytes) = jbytearray_to_array(&_env, index_bytes) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_frame_add_sector(
        world as isize as *mut CosmosWorld, galaxy as u32, edge_exp as u32, bytes.as_ptr(),
    ) as jint
});

// Read the star-domain index (writes 48 bytes into the byte[] behind out_index_bytes) + the edge exponent.
// Returns 1 = it is a star-domain frame, 0 = it is not. `out_edge_exp` is an 8-byte buffer that receives a `u32`.
jni_e_c!(int cosmosFrameSectorOut(env _env, class _class, long world, int frame,
        byte_array out_index_bytes, long out_edge_exp) {
    let mut buf = vec![0u8; mps_cosmos::sector::SECTOR_INDEX_BYTES];
    let rc = mps_cosmos::ffi::cosmos_frame_sector_out(
        world as isize as *const CosmosWorld, frame as u32,
        buf.as_mut_ptr(), pm::<u32>(out_edge_exp),
    );
    if rc == 1 {
        let _ = jbytearray_set(&_env, out_index_bytes, &buf);
    }
    rc as jint
});

// Galaxy coordinates -> star-domain index (writes 48 bytes). Returns 1 = found, 0 = no partition / invalid coordinates / out of range.
jni_e_c!(int cosmosWorldSectorOf(env _env, class _class, long world,
        double x, double y, double z, byte_array out_index_bytes) {
    let mut buf = vec![0u8; mps_cosmos::sector::SECTOR_INDEX_BYTES];
    let rc = mps_cosmos::ffi::cosmos_world_sector_of(
        world as isize as *const CosmosWorld, x, y, z, buf.as_mut_ptr(),
    );
    if rc == 1 {
        let _ = jbytearray_set(&_env, out_index_bytes, &buf);
    }
    rc as jint
});

// Exact radius of a star-domain index (2^52), written as 16 bytes of big-endian two's complement.
jni_e_c!(int cosmosSectorMaxIndexOut(env _env, class _class, byte_array out_index_bytes) {
    let mut buf = [0u8; mps_cosmos::sector::SECTOR_COMPONENT_BYTES];
    let rc = mps_cosmos::ffi::cosmos_sector_max_index_out(buf.as_mut_ptr());
    if rc == 1 {
        let _ = jbytearray_set(&_env, out_index_bytes, &buf);
    }
    rc as jint
});

// Byte count per index component (16) and of the full index (48).
jni_space!(int cosmosSectorComponentBytes() {
    mps_cosmos::ffi::cosmos_sector_component_bytes() as jint
});
jni_space!(int cosmosSectorIndexBytes() {
    mps_cosmos::ffi::cosmos_sector_index_bytes() as jint
});

// ── Universe domain: BigInt lattice + lifecycle ─────────────────────
// The index is `num_bigint::BigInt` (unbounded) and crosses the language boundary as **96 bytes** (3 × 32 bytes big-endian
// two's complement). The Java side reads it directly with `new BigInteger(byte[32])`.
jni_e_c!(int cosmosFrameAddDomain(env _env, class _class, long world, int universe,
        int edge_exp, byte_array index_bytes) {
    let Some(bytes) = jbytearray_to_array(&_env, index_bytes) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_frame_add_domain(
        world as isize as *mut CosmosWorld, universe as u32, edge_exp as u32, bytes.as_ptr(),
    ) as jint
});

// Read the universe-domain index (writes 96 bytes) + the edge exponent. Returns 1 = it is a domain frame.
jni_e_c!(int cosmosFrameDomainOut(env _env, class _class, long world, int frame,
        byte_array out_index_bytes, long out_edge_exp) {
    let mut buf = vec![0u8; mps_cosmos::domain::DOMAIN_INDEX_BYTES];
    let rc = mps_cosmos::ffi::cosmos_frame_domain_out(
        world as isize as *const CosmosWorld, frame as u32,
        buf.as_mut_ptr(), pm::<u32>(out_edge_exp),
    );
    if rc == 1 {
        let _ = jbytearray_set(&_env, out_index_bytes, &buf);
    }
    rc as jint
});

// World coordinates -> universe-domain index (writes 96 bytes). Returns 1 = found.
jni_e_c!(int cosmosWorldDomainOf(env _env, class _class, long world,
        double x, double y, double z, byte_array out_index_bytes) {
    let mut buf = vec![0u8; mps_cosmos::domain::DOMAIN_INDEX_BYTES];
    let rc = mps_cosmos::ffi::cosmos_world_domain_of(
        world as isize as *const CosmosWorld, x, y, z, buf.as_mut_ptr(),
    );
    if rc == 1 {
        let _ = jbytearray_set(&_env, out_index_bytes, &buf);
    }
    rc as jint
});

jni_space!(int cosmosDomainComponentBytes() {
    mps_cosmos::ffi::cosmos_domain_component_bytes() as jint
});
jni_space!(int cosmosDomainIndexBytes() {
    mps_cosmos::ffi::cosmos_domain_index_bytes() as jint
});
jni_space!(int cosmosDomainDefaultEdgeExp() {
    mps_cosmos::ffi::cosmos_domain_default_edge_exp() as jint
});

// Lifecycle: register / unload / load / query.
jni_space!(int cosmosDomainRegister(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_register(world as isize as *mut CosmosWorld, frame as u32) as jint
});
jni_space!(int cosmosDomainUnload(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_unload(world as isize as *mut CosmosWorld, frame as u32) as jint
});
jni_space!(int cosmosDomainLoad(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_load(world as isize as *mut CosmosWorld, frame as u32) as jint
});
jni_space!(int cosmosDomainIsLoaded(long world, int frame) {
    mps_cosmos::ffi::cosmos_domain_is_loaded(world as isize as *const CosmosWorld, frame as u32) as jint
});
jni_space!(int cosmosDomainLoadedCount(long world) {
    mps_cosmos::ffi::cosmos_domain_loaded_count(world as isize as *const CosmosWorld) as jint
});
jni_space!(int cosmosDomainUnloadedCount(long world) {
    mps_cosmos::ffi::cosmos_domain_unloaded_count(world as isize as *const CosmosWorld) as jint
});

// File archive (see §7): path is an **absolute file path** (UTF-8 byte string).
// Relative paths are rejected (1013): a relative path drifts with the host working directory, so unloading the same domain twice could
// land in different files. Missing directories are created automatically and writes are atomic.
jni_e_c!(int cosmosDomainArchive(env _env, class _class, long world, int frame, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_domain_archive(
        world as isize as *mut CosmosWorld, frame as u32, bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});
// World-level snapshot: save / cold start. path is an **absolute path** (UTF-8 byte string).
jni_e_c!(int cosmosWorldSave(env _env, class _class, long world, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_world_save(
        world as isize as *const CosmosWorld, bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});
jni_e_c!(int cosmosWorldLoad(env _env, class _class, long world, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_world_load(
        world as isize as *mut CosmosWorld, bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});
jni_e_c!(int cosmosDomainRestore(env _env, class _class, long world, int frame, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_domain_restore(
        world as isize as *mut CosmosWorld, frame as u32, bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});

// Universe timestamp: the simulation time axis shared by the whole world.
jni_space!(long cosmosWorldTime(long world) {
    mps_cosmos::ffi::cosmos_world_time(world as isize as *const CosmosWorld)
});
jni_space!(int cosmosWorldSetTime(long world, long micros) {
    mps_cosmos::ffi::cosmos_world_set_time(world as isize as *mut CosmosWorld, micros) as jint
});

// Preset celestial catalogue: nearby stars and exoplanets.
//
// The four entries return **how many were built/registered**; failure returns an `ERR_*` (codes >= 100 cannot be confused with counts,
// since the maximum count is the catalogue length 30 / the planet count 11). The `galaxy` argument of `cosmosWorldBuildNearbyStars`
// being 0 means "there is none, build a Milky Way skeleton yourself".
jni_space!(int cosmosWorldBuildNearbyStars(long world, long galaxy) {
    mps_cosmos::ffi::cosmos_world_build_nearby_stars(
        world as isize as *mut CosmosWorld,
        galaxy as u64,
    ) as jint
});
jni_space!(int cosmosWorldRegisterStellarGravity(long world, int n) {
    mps_cosmos::ffi::cosmos_world_register_stellar_gravity(
        world as isize as *mut CosmosWorld,
        n as u32,
    ) as jint
});
// Look up a frame by name (returns the frame number, 0 = not found). The name is passed as byte[], consistent with the existing string entries.
jni_e_c!(int cosmosFrameByName(env _env, class _class, long world, byte_array name) {
    let Some(bytes) = jbytearray_to_array(&_env, name) else {
        return 0;
    };
    mps_cosmos::ffi::cosmos_frame_by_name(
        world as isize as *const CosmosWorld,
        bytes.as_ptr(),
        bytes.len() as u32,
    ) as jint
});
jni_space!(int cosmosWorldCelestialCount(long world) {
    mps_cosmos::ffi::cosmos_world_celestial_count(world as isize as *const CosmosWorld) as jint
});
jni_space!(int cosmosWorldBuildExoplanets(long world) {
    mps_cosmos::ffi::cosmos_world_build_exoplanets(world as isize as *mut CosmosWorld) as jint
});
jni_space!(int cosmosWorldRegisterExoplanetGravity(long world) {
    mps_cosmos::ffi::cosmos_world_register_exoplanet_gravity(
        world as isize as *mut CosmosWorld,
    ) as jint
});
// Write the position of a celestial gravity source in the **root frame** into `out` (3 doubles, xyz). Returns 0 = success.
jni_e_c!(int cosmosWorldCelestialRootPosition(env _env, class _class, long world, int index,
        double_array out) {
    // 3 f64s on the stack, avoiding reliance on the direct address of a Java array.
    let mut buf = [0.0f64; 3];
    let rc = mps_cosmos::ffi::cosmos_world_celestial_root_position(
        world as isize as *const CosmosWorld,
        index as u32,
        buf.as_mut_ptr(),
    );
    if rc == 0 {
        crate::helper::jdoublearray_set(&_env, out, &buf);
    }
    rc as jint
});

// Restore from an archive + catch up to the world's present. out_steps / out_gap are optional output buffers (pass 0 to skip writing).
jni_e_c!(int cosmosDomainRestoreCatchUp(env _env, class _class, long world, int frame,
        byte_array path, long out_steps, long out_gap) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_domain_restore_catch_up(
        world as isize as *mut CosmosWorld, frame as u32, bytes.as_ptr(), bytes.len() as u32,
        pm::<u32>(out_steps), pm::<i64>(out_gap),
    ) as jint
});

// Register a rigid body under frame, with the in-frame coordinates supplied directly by the caller (the correct entry point for multi-scale scenes).
jni_space!(int cosmosBodyAssignFrameLocal(long world, long body, int frame, double lx, double ly, double lz) {
    mps_cosmos::ffi::cosmos_body_assign_frame_local(
        world as isize as *mut CosmosWorld, body as u64, frame as u32, lx, ly, lz,
    ) as jint
});

// Detach a rigid body's frame scope. Returns 1 = detached, 0 = it had none.
jni_space!(int cosmosBodyDetachFrame(long world, long body) {
    mps_cosmos::ffi::cosmos_body_detach_frame(world as isize as *mut CosmosWorld, body as u64) as jint
});

// Read the body's in-frame position (3×f64). Returns 1 = in-frame coordinates, 0 = root-frame coordinates (the body carries no frame).
jni_space!(int cosmosBodyFrameLocalOut(long world, long body, long out_xyz) {
    mps_cosmos::ffi::cosmos_body_frame_local_out(
        world as isize as *const CosmosWorld, body as u64, pm::<f64>(out_xyz),
    ) as jint
});

// Frame id the body belongs to (starting at 1); returns 0 when it carries no frame.
jni_space!(int cosmosBodyFrameId(long world, long body) {
    mps_cosmos::ffi::cosmos_body_frame_id(world as isize as *const CosmosWorld, body as u64) as jint
});

// Number of framed rigid bodies.
jni_space!(int cosmosWorldFramedBodyCount(long world) {
    mps_cosmos::ffi::cosmos_world_framed_body_count(world as isize as *const CosmosWorld) as jint
});

// Number of frames (including the root frame).
jni_space!(int cosmosWorldFrameCount(long world) {
    mps_cosmos::ffi::cosmos_world_frame_count(world as isize as *const CosmosWorld) as jint
});

// Displacement between two bodies (computed in the nearest common ancestor). Returns 0 = success, otherwise a COSMOS_FRAME_* code.
jni_space!(int cosmosSeparationBetweenBodies(long world, long a, long b, long out_xyz) {
    mps_cosmos::ffi::cosmos_separation_between_bodies(
        world as isize as *const CosmosWorld, a as u64, b as u64, pm::<f64>(out_xyz),
    ) as jint
});

// ── Frame-state export / replay ─────────────────────────────────────
// How many slots one scope entry occupies (12) and how many one attach entry occupies (8).
jni_space!(int cosmosFrameScopeSlots() {
    mps_cosmos::ffi::cosmos_frame_scope_slots() as jint
});
jni_space!(int cosmosFrameAttachSlots() {
    mps_cosmos::ffi::cosmos_frame_attach_slots() as jint
});

// Export the frame state as the two slot segments of a v3 recording. Capacity query: pass out = 0 -> returns
// (scope entry count << 16 | attach entry count). Either segment alone can be exported (pass 0 for the other).
jni_space!(int cosmosWorldExportFrameSlots(long world, long out_scopes, int out_scope_items,
        long out_attaches, int out_attach_items) {
    mps_cosmos::ffi::cosmos_world_export_frame_slots(
        world as isize as *const CosmosWorld,
        pm::<f64>(out_scopes), out_scope_items as u32,
        pm::<f64>(out_attaches), out_attach_items as u32,
    ) as jint
});

// How many f64 slots one universe-domain entry occupies (the v5 segment of §7).
jni_space!(int cosmosFrameDomainSlots() {
    mps_cosmos::ffi::cosmos_frame_domain_slots() as jint
});

// Export the **universe-domain segment** of the frame scopes (v5). out = 0 -> query only, returns the entry count.
// Not exporting this segment means the recorded frames lose domain membership -- dynamics stay bit-identical, so nothing goes red.
jni_space!(int cosmosWorldExportFrameDomains(long world, long out_domains, int out_items) {
    mps_cosmos::ffi::cosmos_world_export_frame_domains(
        world as isize as *const CosmosWorld,
        pm::<f64>(out_domains), out_items as u32,
    ) as jint
});

// Restore frame scopes from the two slot segments (resume after loading). Returns 0 = success.
// The semantics are "set to the recorded values": existing frames are overwritten (including orientation/angular velocity), missing ones are rebuilt from the topology.
// Restore a frame's universe-domain membership from a bare domain segment (the patch for the v5 shortcut path, see §7).
// Not calling it raises no error -- the replayed world merely loses domain membership; dynamics stay bit-identical.
// **Full path**: decode and apply a whole recording blob (including the domain segment and cross-frame reparenting).
// This is the only entry that gets all the information at once -- the bare-slot path needs three composed calls to be equivalent.
jni_space!(int cosmosWorldRestoreRecording(long world, long blob, int items) {
    mps_cosmos::ffi::cosmos_world_restore_recording(
        world as isize as *mut CosmosWorld,
        pm::<f64>(blob), items as u32,
    ) as jint
});

// Number of frames in a recording blob (0 = too short/corrupt). Pairs with cosmosWorldRestoreRecording.
jni_space!(int cosmosRecordingFrameCount(long blob, int items) {
    mps_cosmos::ffi::cosmos_recording_frame_count(
        pm::<f64>(blob), items as u32,
    ) as jint
});
jni_space!(int cosmosWorldRestoreFrameDomains(long world, long domains, int items) {
    mps_cosmos::ffi::cosmos_world_restore_frame_domains(
        world as isize as *mut CosmosWorld,
        pm::<f64>(domains), items as u32,
    ) as jint
});
jni_space!(int cosmosWorldRestoreFrameSlots(long world, long scopes, int scope_items,
        long attaches, int attach_items) {
    mps_cosmos::ffi::cosmos_world_restore_frame_slots(
        world as isize as *mut CosmosWorld,
        pm::<f64>(scopes), scope_items as u32,
        pm::<f64>(attaches), attach_items as u32,
    ) as jint
});

// =========================================================================
// Cosmos Shared Arena — zero-JNI physics state read/write
//
// Parallel to mps-core's `world*SharedArena`: it exposes the cosmos world's shared-memory arena
// to Java so it can use a native-order `ByteBuffer` for command-ring writes + zero-copy body-slot
// read-back. It calls `mps_cosmos::ffi::cosmos_world_*` underneath (matching the C ABI of
// `crates/mps-cosmos/include/cosmos.h`). The layout contract lives in the `mps_cosmos::arena` constants
// (HEADER_SIZE / BODY_SLOT_STRIDE / CMD_SLOT_STRIDE / OFF_*).
//
// Handle conventions match the cosmos world: `long world` = `*mut CosmosWorld` (returned by
// `cosmosWorldCreate`). `out_address` / `out_size` are 8-byte native pointers allocated on the Java side with
// `Unsafe.allocateMemory` or `ByteBuffer.allocateDirect`
// and receive the arena base address / total byte size.
// =========================================================================

// Create the shared arena. Passing 0 (null) for `out_address` / `out_size` skips that output.
// Returns 1 = created; 0 = already exists / invalid capacity / world is null (the reason is in
// `abiLastErrorCode`).
jni_space!(boolean cosmosWorldCreateSharedArena(long world, int max_bodies, int max_commands, long out_address, long out_size) {
    mps_cosmos::ffi::cosmos_world_create_shared_arena(
        world as isize as *mut CosmosWorld,
        u32_from_jint(max_bodies),
        u32_from_jint(max_commands),
        pm::<u64>(out_address),
        pm::<u64>(out_size),
    ) as jbyte
});
// Destroy the shared arena (if any). A null world is a no-op. Before destroying it, Java must have released the
// `ByteBuffer` mapped onto the arena, otherwise this is a use-after-free.
jni_space!(void cosmosWorldDestroySharedArena(long world) {
    mps_cosmos::ffi::cosmos_world_destroy_shared_arena(world as isize as *mut CosmosWorld);
});
// Get the arena base address (returns 0 without an arena). The address source for Java to map a `ByteBuffer`.
jni_space!(long cosmosWorldGetSharedArenaAddress(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_address(world as isize as *const CosmosWorld) as jlong
});
// Get the total arena byte size (returns 0 without an arena). The capacity source for Java to map a `ByteBuffer`.
jni_space!(long cosmosWorldGetSharedArenaSize(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_size(world as isize as *const CosmosWorld) as jlong
});

/// Returns the cosmos arena wrapped as a Java DirectByteBuffer.
///
/// Parallel to the core `worldGetArenaDirectByteBuffer`, but pointing only at the cosmos world's arena.
/// Uses the standard JNI `NewDirectByteBuffer`: the returned `ByteBuffer` wraps the native arena
/// memory directly, so the Java side can do JNI-free reads/writes with `ByteBuffer` / `DoubleBuffer`.
#[unsafe(export_name = "Java_org_polaris2023_mps_MPSNative_cosmosWorldGetArenaDirectByteBuffer")]
#[allow(non_snake_case)]
pub extern "system" fn cosmosWorldGetArenaDirectByteBuffer(
    env: JNIEnv,
    _class: jclass,
    world: jlong,
) -> ljni::sys::jobject {
    catch_unwind(AssertUnwindSafe(|| {
        let world = world as isize as *mut CosmosWorld;
        let addr = mps_cosmos::ffi::cosmos_world_get_shared_arena_address(world);
        let size = mps_cosmos::ffi::cosmos_world_get_shared_arena_size(world);
        if addr == 0 || size == 0 {
            return std::ptr::null_mut();
        }
        let env_raw: *mut JNIEnv = &raw const env as *mut _;
        let env = unsafe { &mut *env_raw };
        unsafe { env.new_direct_byte_buffer(addr as _, size as _) }
            .map(|bb| bb.as_raw())
            .unwrap_or(std::ptr::null_mut())
    }))
    .unwrap_or(std::ptr::null_mut())
}

// ── Phase 5e: soft-body JNI gateway (exposes 15 soft_body_* FFIs to Java/FFM) ─────
// Maps one-to-one onto the mps-core FFIs of Phase 5a/5b/5d/5f. The FFM side links these
// `Java_org_polaris2023_mps_MPSNative_*` symbols directly through the Java 25 Linker, so this
// file is the gateway shared by JNI + FFM. Id-returning calls keep the `u32::MAX` sentinel (after conversion to jlong the Java
// side compares == 0xFFFFFFFFL); boolean calls return `Bool` via `.0 as jbyte` (0/1).

// Phase 5a: generic soft-body construction (any topology: particles / springs / XPBD distance constraints / tetrahedra)
jni!(long softBodyCreate(long world, double gravity_x, double gravity_y, double gravity_z) {
    id_or_fail(sb::soft_body_create(wm(world), v3(gravity_x, gravity_y, gravity_z)))
});
jni!(long softBodyClone(long world, int id) { id_or_fail(sb::soft_body_clone(wm(world), id as u32)) });
jni!(long softBodyAddParticle(long world, int id, double x, double y, double z, double mass, int pinned) {
    // 0 is a legal particle index; failure uses u32::MAX -> -1
    id_or_fail(sb::soft_body_add_particle(wm(world), id as u32, x, y, z, mass, jb(pinned)))
});
jni!(boolean softBodyAddSpring(long world, int id, int a, int b, double stiffness, double damping) { sb::soft_body_add_spring(wm(world), id as u32, a as u32, b as u32, stiffness, damping).0 as jbyte });
jni!(boolean softBodyAddDistanceConstraint(long world, int id, int a, int b, double compliance) { sb::soft_body_add_distance_constraint(wm(world), id as u32, a as u32, b as u32, compliance).0 as jbyte });
jni!(boolean softBodyAddTetrahedron(long world, int id, int a, int b, int c, int d) { sb::soft_body_add_tetrahedron(wm(world), id as u32, a as u32, b as u32, c as u32, d as u32).0 as jbyte });
// Phase 21: adaptive tetrahedron subdivision (1 -> 4 barycentric split)
jni!(int softBodySubdivideTetrahedra(long world, int id, double maxEdgeLen) { sb::soft_body_subdivide_tetrahedra(wm(world), id as u32, maxEdgeLen) as jint });
jni!(boolean softBodyAddTriangle(long world, int id, int a, int b, int c) { sb::soft_body_add_triangle(wm(world), id as u32, a as u32, b as u32, c as u32).0 as jbyte });
jni!(boolean softBodyAddBending(long world, int id, int p, int q) { sb::soft_body_add_bending(wm(world), id as u32, p as u32, q as u32).0 as jbyte });
jni!(boolean softBodyConfigureSolver(long world, int id, int solver_mode, int iterations, double compliance) { sb::soft_body_configure_solver(wm(world), id as u32, solver_mode as u32, iterations as u32, compliance).0 as jbyte });
jni!(long softBodyBuildTetraMesh(long world, double gravity_x, double gravity_y, double gravity_z, long particles, int particles_len, long tets, int tets_len, double particle_mass, double compliance, int iterations) { id_or_fail(sb::soft_body_build_tetra_mesh(wm(world), v3(gravity_x, gravity_y, gravity_z), p::<Vec3>(particles), particles_len as u32, p::<u32>(tets), tets_len as u32, particle_mass, compliance, iterations as u32)) });

// Phase 33: rope / hair soft-body builders
jni!(long softBodyBuildRope(long world, double start_x, double start_y, double start_z, double end_x, double end_y, double end_z, int n, double particle_mass, double compliance, int iterations, int pin_start, int pin_end, int closed, int bending) { id_or_fail(sb::soft_body_build_rope(wm(world), start_x, start_y, start_z, end_x, end_y, end_z, n as u32, particle_mass, compliance, iterations as u32, pin_start as u8, pin_end as u8, closed as u8, bending as u8)) });

// Phase 34: grid / block soft-body builders
jni!(long softBodyBuildGrid(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int nx, int ny, int nz, double particle_mass, double compliance, int iterations, int pin_boundary) { id_or_fail(sb::soft_body_build_grid(wm(world), min_x, min_y, min_z, max_x, max_y, max_z, nx as u32, ny as u32, nz as u32, particle_mass, compliance, iterations as u32, pin_boundary as u8)) });

// Phase 4 + 5d: voxel-grid soft-body construction + destruction interlock
jni!(long softBodyVoxelBuild(long world, long voxels, int voxels_len, int size_x, int size_y, int size_z, double voxel_size, double origin_x, double origin_y, double origin_z, double particle_mass, double stiffness, double damping, int pin_boundary) {
    // 0 is a legal id; failure uses u32::MAX -> -1
    id_or_fail(sb::soft_body_voxel_build(wm(world), voxels as *const u8, u32_from_jint(voxels_len), u32_from_jint(size_x), u32_from_jint(size_y), u32_from_jint(size_z), voxel_size, v3(origin_x, origin_y, origin_z), particle_mass, stiffness, damping, jb(pin_boundary)))
});
jni!(boolean softBodyVoxelDig(long world, int id, int cell_x, int cell_y, int cell_z) { sb::soft_body_voxel_dig(wm(world), id as u32, cell_x as u32, cell_y as u32, cell_z as u32).0 as jbyte });

// Phase 5b: query / read-back / lifecycle
jni!(boolean softBodySetGravity(long world, int id, double gravity_x, double gravity_y, double gravity_z) { sb::soft_body_set_gravity(wm(world), id as u32, v3(gravity_x, gravity_y, gravity_z)).0 as jbyte });
jni!(long softBodyCount(long world) { sb::soft_body_count(wcp(world)) as jlong });
jni!(long softBodyParticleCount(long world, int id) { sb::soft_body_particle_count(wcp(world), id as u32) as jlong });
jni!(boolean softBodyGetParticle(long world, int id, int index, long out_pos, long out_vel) { sb::soft_body_get_particle(wcp(world), id as u32, index as u32, pm::<Vec3>(out_pos), pm::<Vec3>(out_vel)).0 as jbyte });
jni!(boolean softBodyRemoveParticle(long world, int id, int index) { sb::soft_body_remove_particle(wm(world), id as u32, index as u32).0 as jbyte });
jni!(boolean softBodyApplyParticleImpulse(long world, int id, int index, double fx, double fy, double fz) { sb::soft_body_apply_particle_impulse(wm(world), id as u32, index as u32, fx, fy, fz).0 as jbyte });
jni!(boolean softBodyReadAabb(long world, int id, long out_min, long out_max, long out_centroid) { sb::soft_body_read_aabb(wcp(world), id as u32, pm::<Vec3>(out_min), pm::<Vec3>(out_max), pm::<Vec3>(out_centroid)).0 as jbyte });
jni!(boolean softBodySetParticleVelocity(long world, int id, int index, double vx, double vy, double vz) { sb::soft_body_set_particle_velocity(wm(world), id as u32, index as u32, vx, vy, vz).0 as jbyte });
jni!(boolean softBodyDestroy(long world, int id) { sb::soft_body_destroy(wm(world), id as u32).0 as jbyte });
jni!(int softBodyStateSize(long world, int id) { sb::soft_body_state_size(wcp(world), id as u32) as jint });
jni!(boolean softBodySaveState(long world, int id, long out, int out_capacity) { sb::soft_body_save_state(wcp(world), id as u32, pm::<u8>(out), out_capacity as u32).0 as jbyte });
jni!(boolean softBodyRestoreState(long world, int id, long data, int data_len) { sb::soft_body_restore_state(wm(world), id as u32, pm::<u8>(data), data_len as u32).0 as jbyte });

// Phase 5i: topology read-back (for rendering) -- bulk read-back of particle positions/inverse masses + edges + tetrahedra.
jni!(int softBodyReadParticles(long world, int id, long out_pos, long out_inv_mass, int capacity) { sb::soft_body_read_particles(wcp(world), id as u32, pm::<Vec3>(out_pos), pm::<f64>(out_inv_mass), capacity as u32) as jint });
jni!(int softBodyReadEdges(long world, int id, long out_edges, int capacity) { sb::soft_body_read_edges(wcp(world), id as u32, pm::<u32>(out_edges), capacity as u32) as jint });
jni!(int softBodyReadTetrahedra(long world, int id, long out_tets, int capacity) { sb::soft_body_read_tetrahedra(wcp(world), id as u32, pm::<u32>(out_tets), capacity as u32) as jint });
jni!(int softBodyReadTriangles(long world, int id, long out_tris, int capacity) { sb::soft_body_read_triangles(wcp(world), id as u32, pm::<u32>(out_tris), capacity as u32) as jint });
jni!(int softBodyReadSurfaceMesh(long world, int id, long out_verts, int vert_cap, long out_tris, int tri_cap) {
    sb::soft_body_read_surface_mesh(wcp(world), id as u32, pm::<f64>(out_verts), vert_cap as u32, pm::<u32>(out_tris), tri_cap as u32) as jint
});
jni!(int softBodyReadSurfaceTriangleCount(long world, int id) {
    sb::soft_body_read_surface_triangle_count(wcp(world), id as u32) as jint
});
jni!(int softBodyStepMassSpring(long world, int id, double dt) {
    sb::soft_body_step_mass_spring(wm(world), id as u32, dt) as jint
});
jni!(int softBodyStepImplicit(long world, int id, double dt) {
    sb::soft_body_step_implicit(wm(world), id as u32, dt) as jint
});
jni!(int softBodyReadStress(long world, int id, long out_strain, int capacity) { sb::soft_body_read_stress(wcp(world), id as u32, pm::<f64>(out_strain), capacity as u32) as jint });
jni!(int softBodyScaleRestLength(long world, int id, double factor) { sb::soft_body_scale_rest_length(wm(world), id as u32, factor) as jint });
jni!(int softBodyReadNormals(long world, int id, long out_normals, int capacity) { sb::soft_body_read_normals(wcp(world), id as u32, pm::<f64>(out_normals), capacity as u32) as jint });
jni!(int softBodyReadContactForce(long world, int id, long out_fx, long out_fy, long out_fz, int capacity) { sb::soft_body_read_contact_force(wcp(world), id as u32, pm::<f64>(out_fx), pm::<f64>(out_fy), pm::<f64>(out_fz), capacity as u32) as jint });
jni!(int softBodySetSubsteps(long world, int id, int n) { sb::soft_body_set_substeps(wm(world), id as u32, n as u32) as jint });

// ── Phase 7: wind field / air drag + sleep + diagnostics ────────────
jni!(boolean softBodyApplyWind(long world, int id, double ax, double ay, double az, double drag) { sb::soft_body_apply_wind(wm(world), id as u32, Vec3 { x: ax, y: ay, z: az }, drag).0 as jbyte });
jni!(boolean softBodyClearWind(long world, int id) { sb::soft_body_clear_wind(wm(world), id as u32).0 as jbyte });
// Phase 28: clear/disabling variants for the *set_* material toggles
jni!(boolean softBodyClearPressure(long world, int id) { sb::soft_body_clear_pressure(wm(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearSelfCollision(long world, int id) { sb::soft_body_clear_self_collision(wm(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearCrossCollision(long world, int id) { sb::soft_body_clear_cross_collision(wm(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearVolumeConservation(long world, int id) { sb::soft_body_clear_volume_conservation(wm(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearCohesion(long world, int id) { sb::soft_body_clear_cohesion(wm(world), id as u32).0 as jbyte });
jni!(boolean softBodySleep(long world, int id) { sb::soft_body_sleep(wm(world), id as u32).0 as jbyte });
jni!(boolean softBodyWake(long world, int id) { sb::soft_body_wake(wm(world), id as u32).0 as jbyte });
jni!(boolean softBodyIsSleeping(long world, int id) { sb::soft_body_is_sleeping(wcp(world), id as u32).0 as jbyte });
jni!(double softBodyKineticEnergy(long world, int id) { sb::soft_body_kinetic_energy(wcp(world), id as u32) });
jni!(double softBodyTotalVolume(long world, int id) { sb::soft_body_total_volume(wcp(world), id as u32) });
// Phase 8: anchor any soft-body particle to a rigid body + unbind
jni!(boolean softBodyAttachParticle(long world, int id, int particle, long body, double ax, double ay, double az) { sb::soft_body_attach_particle(wm(world), id as u32, particle as u32, body as u64, Vec3 { x: ax, y: ay, z: az }).0 as jbyte });
jni!(boolean softBodyDetachParticle(long world, int id, int particle) { sb::soft_body_detach_particle(wm(world), id as u32, particle as u32).0 as jbyte });
// Phase 9: tear threshold (strain threshold; >0 enables, <=0/disabled turns it off)
jni!(boolean softBodySetTearStrain(long world, int id, double strainToBreak, int enabled) { sb::soft_body_set_tear_strain(wm(world), id as u32, strainToBreak, enabled as u8).0 as jbyte });
// Phase 27: fracture-mechanics tear criterion - axial stress threshold
jni!(boolean softBodySetTearStress(long world, int id, double stressToBreak, int enabled) { sb::soft_body_set_tear_stress(wm(world), id as u32, stressToBreak, enabled as u8).0 as jbyte });
// Phase 27: fracture-mechanics tear criterion - strain energy / fracture toughness threshold
jni!(boolean softBodySetTearEnergy(long world, int id, double energyToBreak, int enabled) { sb::soft_body_set_tear_energy(wm(world), id as u32, energyToBreak, enabled as u8).0 as jbyte });
// Phase 27: body-level orthotropic stiffness axes
jni!(boolean softBodySetAnisotropy(long world, int id, double x, double y, double z, int enabled) { sb::soft_body_set_anisotropy(wm(world), id as u32, x, y, z, enabled as u8).0 as jbyte });
// Phase 27: viscoelastic (rate-dependent) constitutive law
jni!(boolean softBodySetViscoelastic(long world, int id, double rateCoefficient, int enabled) { sb::soft_body_set_viscoelastic(wm(world), id as u32, rateCoefficient, enabled as u8).0 as jbyte });
// Phase 27: uniform temperature field (thermal expansion + temperature-dependent modulus)
jni!(boolean softBodySetThermal(long world, int id, double temp, double ambient, double expansion, double stiffnessTempCoeff, int enabled) { sb::soft_body_set_thermal(wm(world), id as u32, temp, ambient, expansion, stiffnessTempCoeff, enabled as u8).0 as jbyte });
// Phase 10: plasticity (permanent deformation, plasticine / memory foam)
jni!(boolean softBodySetPlasticity(long world, int id, double yieldStrain, double creep, int enabled) { sb::soft_body_set_plasticity(wm(world), id as u32, yieldStrain, creep, enabled as u8).0 as jbyte });
// Phase 28: manual-trigger behavior FFI + spring-force readback
jni!(boolean softBodyApplyPlasticity(long world, int id) { sb::soft_body_apply_plasticity(wm(world), id as u32).0 as jbyte });
jni!(boolean softBodyTearNow(long world, int id) { sb::soft_body_tear_now(wm(world), id as u32).0 as jbyte });
jni!(int softBodyReadSpringForces(long world, int id, long out_forces, int capacity) { sb::soft_body_read_spring_forces(wcp(world), id as u32, pm::<Vec3>(out_forces), capacity as u32) as jint });
// Phase 11: inflation / pressure (a closed triangle mesh inflated along its normals)
jni!(boolean softBodySetPressure(long world, int id, double pressure) { sb::soft_body_set_pressure(wm(world), id as u32, pressure).0 as jbyte });
// Phase 12: soft-body self-collision: spatial-hash broad phase + per-iteration position projection
jni!(boolean softBodySetSelfCollision(long world, int id, double radius, double stiffness) { sb::soft_body_set_self_collision(wm(world), id as u32, radius, stiffness).0 as jbyte });
// Phase 13: change a single spring stiffness at runtime (Hookean k)
jni!(boolean softBodySetSpringStiffness(long world, int id, int index, double stiffness) { sb::soft_body_set_spring_stiffness(wm(world), id as u32, index as u32, stiffness).0 as jbyte });
// Phase 13: change a single XPBD distance-constraint compliance at runtime (compliance α)
jni!(boolean softBodySetDistanceConstraintCompliance(long world, int id, int index, double compliance) { sb::soft_body_set_distance_constraint_compliance(wm(world), id as u32, index as u32, compliance).0 as jbyte });
// Phase 19: anisotropic compliance (compression side)
jni!(boolean softBodySetDistanceConstraintCompression(long world, int id, int index, double compression) { sb::soft_body_set_distance_constraint_compression(wm(world), id as u32, index as u32, compression).0 as jbyte });
// Phase 14: soft-soft collision (soft-soft / cross-body): a world-level spatial hash + per-soft-body-pair projection
jni!(boolean softBodySetCrossCollision(long world, int id, double radius, double stiffness) { sb::soft_body_set_cross_collision(wm(world), id as u32, radius, stiffness).0 as jbyte });
// Phase 20: soft-soft contact friction (self-collision / cross-body)
jni!(boolean softBodySetSelfCollisionFriction(long world, int id, double mu) { sb::soft_body_set_self_collision_friction(wm(world), id as u32, mu).0 as jbyte });
jni!(boolean softBodySetCrossCollisionFriction(long world, int id, double mu) { sb::soft_body_set_cross_collision_friction(wm(world), id as u32, mu).0 as jbyte });
// Phase 16: volume-conservation constraint (separate compliance)
jni!(boolean softBodySetVolumeConservation(long world, int id, double compliance) { sb::soft_body_set_volume_conservation(wm(world), id as u32, compliance).0 as jbyte });
jni!(boolean softBodySetCorotated(long world, int id, double stiffness) { sb::soft_body_set_corotated(wm(world), id as u32, stiffness).0 as jbyte });
jni!(boolean softBodySetNeoHookean(long world, int id, double stiffness) { sb::soft_body_set_neo_hookean(wm(world), id as u32, stiffness).0 as jbyte });
jni!(boolean softBodyClearNeoHookean(long world, int id) { sb::soft_body_clear_neo_hookean(wm(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearCorotated(long world, int id) { sb::soft_body_clear_corotated(wm(world), id as u32).0 as jbyte });
// Phase 17: cohesion between soft bodies (tearable adhesion)
jni!(boolean softBodySetCohesion(long world, int id, double radius, double stiffness, double breakDistance) { sb::soft_body_set_cohesion(wm(world), id as u32, radius, stiffness, breakDistance).0 as jbyte });
// Phase 18: global internal damping
jni!(boolean softBodySetDamping(long world, int id, double d) { sb::soft_body_set_damping(wm(world), id as u32, d).0 as jbyte });
// Phase 31: active strain / muscle contraction (per-edge effective rest length = rest*(1-activation))
jni!(boolean softBodySetActivation(long world, int id, double gamma) { sb::soft_body_set_activation(wm(world), id as u32, gamma).0 as jbyte });
jni!(boolean softBodySetSpringActivation(long world, int id, int index, double activation) { sb::soft_body_set_spring_activation(wm(world), id as u32, index as u32, activation).0 as jbyte });
jni!(boolean softBodySetDistanceConstraintActivation(long world, int id, int index, double activation) { sb::soft_body_set_distance_constraint_activation(wm(world), id as u32, index as u32, activation).0 as jbyte });
// Phase 32: muscle fibre direction (direction of anisotropic active contraction)
jni!(boolean softBodySetFibreDirection(long world, int id, int index, double dx, double dy, double dz) { sb::soft_body_set_fibre_direction(wm(world), id as u32, index as u32, dx, dy, dz).0 as jbyte });
jni!(boolean softBodySetSpringFibreDirection(long world, int id, int index, double dx, double dy, double dz) { sb::soft_body_set_spring_fibre_direction(wm(world), id as u32, index as u32, dx, dy, dz).0 as jbyte });
// Phase 5f: soft-body/rigid-body collision (proxy collider bridge)
jni!(boolean softBodyEnableCollision(long world, int id, double particle_radius, int enabled) { sb::soft_body_enable_collision(wm(world), id as u32, particle_radius, jb(enabled)).0 as jbyte });
// Phase 5f: soft-body skeleton binding + per-vertex skin weights (fills in the previously missing JNI binding)
jni!(int softBodyBindSkeleton(long world, int id, int boneCount, long bones) {
    sb::soft_body_bind_skeleton(wm(world), id as u32, checked_u32_from_jint(boneCount), bones as *const u64) as jint
});
jni!(boolean softBodySetVertexWeights(long world, int id, int particleIndex, long boneIndices, long weights) {
    sb::soft_body_set_vertex_weights(wm(world), id as u32, particleIndex as u32, boneIndices as *const u32, weights as *const f64).0 as jbyte
});
// Phase 5f: soft chain (soft_chain) JNI binding
jni!(long softChainCreate(long world, int nodeCount, double spacing, double nodeMass, double nodeRadius, long anchor, double ax, double ay, double az, double stiffness, double damping) {
    handle_or_fail(sb::soft_chain_create(wm(world), checked_u32_from_jint(nodeCount), spacing, nodeMass, nodeRadius, anchor as RRaw, v3(ax, ay, az), stiffness, damping) as u64)
});
jni!(int softChainNodeHandles(long world, long outHandles, int capacity) {
    sb::soft_chain_node_handles(wcp(world), outHandles as *mut RRaw, capacity as u32) as jint
});
// Cloth body (cloth.rs): rectangular grid + three spring families (structural/shear/bend); one call builds the whole cloth.
// Later operations such as wind / tearing / particle read-back reuse the softBody* bindings above (returning the same SoftBodyId).
jni!(long softClothCreate(long world, int cols, int rows, double spacing, double origin_x, double origin_y, double origin_z, double ux, double uy, double uz, double vx, double vy, double vz, double particle_mass, double stiffness, double damping, double shear_ratio, double bend_ratio, int pin_mode) {
    handle_or_fail(cl::soft_cloth_create(
        wm(world),
        cl::ClothDesc {
            cols: cols as u32,
            rows: rows as u32,
            spacing,
            origin: v3(origin_x, origin_y, origin_z),
            u_axis: v3(ux, uy, uz),
            v_axis: v3(vx, vy, vz),
            particle_mass,
            stiffness,
            damping,
            shear_ratio,
            bend_ratio,
            pin_mode: pin_mode as u32,
        },
    ) as u64)
});
// Rope body (rope.rs): a point-mass chain laid out along the start->end line + XPBD distance constraints; when unilateral is non-zero
// the compression-side compliance is set to 1e9 (a cable: resists tension, not compression). Anchoring / winching / read-back reuse
// softBodyAttachParticle / softBodyScaleRestLength / softBodyReadParticles.
jni!(long softRopeCreate(long world, int segments, double sx, double sy, double sz, double ex, double ey, double ez, double particle_mass, double stretch_compliance, double slack, int iterations, int unilateral, int pin_mode) {
    handle_or_fail(rp::soft_rope_create(
        wm(world),
        rp::RopeDesc {
            segments: segments as u32,
            start: v3(sx, sy, sz),
            end: v3(ex, ey, ez),
            particle_mass,
            stretch_compliance,
            slack,
            iterations: iterations as u32,
            unilateral: jb(unilateral),
            pin_mode: pin_mode as u32,
        },
    ) as u64)
});
// ── Soft-body pipeline (soft_pipeline.rs) ──────────────────────────────────────
// The pipeline runs inside `world_step`; these entries configure it, read back what the
// last step gathered and did, expose the SoA view and the packed edge stream, and manage
// the per-body persistent force registries. Struct outputs and buffers are native
// addresses passed as `long`, exactly like the soft-body read-back above; the two
// `long`-returning registry entries use the same `-1` failure contract as the handles.
jni!(boolean softPipelineSetPushPop(long world, int enabled) {
    sp::soft_pipeline_set_push_pop(wm(world), jb(enabled)).0 as jbyte
});
jni!(boolean softPipelineSetStrainLimit(long world, double limit, double omega, int iterations) {
    sp::soft_pipeline_set_strain_limit(wm(world), limit, omega, iterations as u32).0 as jbyte
});
jni!(boolean softPipelineClearStrainLimit(long world) {
    sp::soft_pipeline_clear_strain_limit(wm(world)).0 as jbyte
});
jni!(boolean softPipelineSetCancel(long world, int mode, double rate_per_s, int kinds, double min_resistance, double blocked_speed, double residual, double max_cancel_per_step) {
    sp::soft_pipeline_set_cancel(
        wm(world),
        mode as u32,
        rate_per_s,
        kinds as u32,
        min_resistance,
        blocked_speed,
        residual,
        max_cancel_per_step,
    )
    .0 as jbyte
});
jni!(boolean softPipelineClearCancel(long world) {
    sp::soft_pipeline_clear_cancel(wm(world)).0 as jbyte
});
jni!(boolean softPipelineGetConfig(long world, long out) {
    sp::soft_pipeline_get_config(wcp(world), pm::<sp::SoftPipelineConfigReport>(out)).0 as jbyte
});
jni!(boolean softPipelineSetGpuMode(long world, int mode) {
    sp::soft_pipeline_set_gpu_mode(wm(world), mode as u32).0 as jbyte
});
jni!(int softPipelineGetGpuMode(long world) {
    sp::soft_pipeline_get_gpu_mode(wcp(world)) as jint
});
jni!(boolean softPipelineSetGpuThreshold(long world, int min_edges) {
    sp::soft_pipeline_set_gpu_threshold(wm(world), min_edges as u32).0 as jbyte
});
jni!(boolean softPipelineDisableGpu(long world) {
    sp::soft_pipeline_disable_gpu(wm(world)).0 as jbyte
});
jni!(void softPipelineDisableGpuGlobally() {
    sp::soft_pipeline_disable_gpu_globally();
});
jni!(boolean softPipelineGpuGloballyDisabled() {
    sp::soft_pipeline_gpu_globally_disabled().0 as jbyte
});
jni!(boolean softPipelineApplyEnv(long world) {
    sp::soft_pipeline_apply_env(wm(world)).0 as jbyte
});
jni!(boolean softPipelineSetBudget(long world, int max_particles, int max_edges) {
    sp::soft_pipeline_set_budget(wm(world), max_particles as u32, max_edges as u32).0 as jbyte
});
jni!(boolean softPipelineGetBudget(long world, long out) {
    sp::soft_pipeline_get_budget(wcp(world), pm::<sp::SoftPipelineBudgetReport>(out)).0 as jbyte
});
jni!(int softPipelineLaneWidth() {
    sp::soft_pipeline_lane_width() as jint
});
jni!(boolean softPipelineSimdAvailable() {
    sp::soft_pipeline_simd_available().0 as jbyte
});
jni!(boolean softPipelineGetStats(long world, long out) {
    sp::soft_pipeline_get_stats(wcp(world), pm::<sp::SoftPipelineStats>(out)).0 as jbyte
});
jni!(boolean softPipelineGetBackend(long world, long out) {
    sp::soft_pipeline_get_backend(wcp(world), pm::<sp::SoftPipelineBackendReport>(out)).0 as jbyte
});
jni!(boolean softPipelineGetGpuDetails(long world, long out) {
    sp::soft_pipeline_get_gpu_details(wcp(world), pm::<sp::SoftPipelineGpuDetails>(out)).0 as jbyte
});
jni!(int softPipelineCopyGpuName(long world, long buf, int capacity) {
    sp::soft_pipeline_copy_gpu_name(
        wcp(world),
        pm::<std::os::raw::c_char>(buf),
        capacity as u32,
    ) as jint
});
jni!(int softPipelineCopyGpuDriver(long world, long buf, int capacity) {
    sp::soft_pipeline_copy_gpu_driver(
        wcp(world),
        pm::<std::os::raw::c_char>(buf),
        capacity as u32,
    ) as jint
});
jni!(int softPipelineCopyCpuReason(long world, long buf, int capacity) {
    sp::soft_pipeline_copy_cpu_reason(
        wcp(world),
        pm::<std::os::raw::c_char>(buf),
        capacity as u32,
    ) as jint
});
jni!(boolean softPipelineBodyRange(long world, int id, long out_first, long out_count) {
    sp::soft_pipeline_body_range(
        wcp(world),
        id as u32,
        pm::<u32>(out_first),
        pm::<u32>(out_count),
    )
    .0 as jbyte
});
jni!(int softPipelineReadSoaVector(long world, int attribute, long out_xyz, int capacity) {
    sp::soft_pipeline_read_soa_vector(
        wcp(world),
        attribute as u32,
        pm::<f64>(out_xyz),
        capacity as u32,
    ) as jint
});
jni!(int softPipelineReadSoaScalar(long world, int attribute, long out, int capacity) {
    sp::soft_pipeline_read_soa_scalar(
        wcp(world),
        attribute as u32,
        pm::<f64>(out),
        capacity as u32,
    ) as jint
});
jni!(int softPipelineReadEdges(long world, long out_a, long out_b, long out_rest, int capacity) {
    sp::soft_pipeline_read_edges(
        wcp(world),
        pm::<u32>(out_a),
        pm::<u32>(out_b),
        pm::<f64>(out_rest),
        capacity as u32,
    ) as jint
});
jni!(long softPipelineForceAdd(long world, int id, int kind, int persistent, int first, int count, double fx, double fy, double fz) {
    sp::soft_pipeline_force_add(
        wm(world),
        id as u32,
        kind as u32,
        jb(persistent),
        first as u32,
        count as u32,
        v3(fx, fy, fz),
    ) as jlong
});
jni!(long softPipelineForceAddBody(long world, int id, int kind, int persistent, double fx, double fy, double fz) {
    sp::soft_pipeline_force_add_body(
        wm(world),
        id as u32,
        kind as u32,
        jb(persistent),
        v3(fx, fy, fz),
    ) as jlong
});
jni!(boolean softPipelineForceRemove(long world, int id, int kind, long entry) {
    sp::soft_pipeline_force_remove(wm(world), id as u32, kind as u32, entry as u64).0 as jbyte
});
jni!(boolean softPipelineForceClearKind(long world, int id, int kind) {
    sp::soft_pipeline_force_clear_kind(wm(world), id as u32, kind as u32).0 as jbyte
});
jni!(boolean softPipelineForceClear(long world, int id) {
    sp::soft_pipeline_force_clear(wm(world), id as u32).0 as jbyte
});
jni!(int softPipelineForceCount(long world, int id) {
    sp::soft_pipeline_force_count(wcp(world), id as u32) as jint
});
jni!(boolean softPipelineForceTotal(long world, int id, long out) {
    sp::soft_pipeline_force_total(wcp(world), id as u32, pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean softPipelineForceEntry(long world, int id, int kind, int index, long out) {
    sp::soft_pipeline_force_entry(
        wcp(world),
        id as u32,
        kind as u32,
        index as u32,
        pm::<sp::SoftPipelineForceEntry>(out),
    )
    .0 as jbyte
});
jni!(int softPipelineDrainTransient(long world) {
    sp::soft_pipeline_drain_transient(wm(world)) as jint
});
jni!(int softPipelineRegistryCount(long world) {
    sp::soft_pipeline_registry_count(wcp(world)) as jint
});

// Balloon body (balloon.rs): closed UV sphere shell + the Phase 11 pressure model (applied in the XPBD predict step).
// Inflation/deflation reuse softBodySetPressure; wind / anchoring / read-back reuse the softBody* series.
jni!(long softBalloonCreate(long world, int rings, int segments, double cx, double cy, double cz, double radius, double particle_mass, double edge_compliance, double pressure, int iterations) {
    id_or_fail(bl::soft_balloon_create(
        wm(world),
        bl::BalloonDesc {
            rings: rings as u32,
            segments: segments as u32,
            center: v3(cx, cy, cz),
            radius,
            particle_mass,
            edge_compliance,
            pressure,
            iterations: iterations as u32,
        },
    ))
});
// Granular body (granular.rs): a DEM particle cloud (radial spring-damper repulsion + Coulomb friction).
// world_step advances every granular body automatically; softGranularStep is the optional manual substep hook.
jni!(long softGranularCreate(long world, double gx, double gy, double gz, double particle_radius, double normal_stiffness, double normal_damping, double friction, double tangential_damping) {
    id_or_fail(gr::granular_create(wm(world), v3(gx, gy, gz), particle_radius, normal_stiffness, normal_damping, friction, tangential_damping))
});
jni!(long softGranularAddParticle(long world, int id, double x, double y, double z, double vx, double vy, double vz, double mass, double radius) {
    id_or_fail(gr::granular_add_particle(wm(world), id as u32, x, y, z, vx, vy, vz, mass, radius))
});
jni!(long softGranularParticleCount(long world, int id) {
    gr::granular_particle_count(wcp(world), id as u32) as jlong
});
jni!(int softGranularReadParticles(long world, int id, long out_pos, long out_vel, int capacity) {
    gr::granular_read_particles(wcp(world), id as u32, pm::<Vec3>(out_pos), pm::<Vec3>(out_vel), capacity as u32) as jint
});
jni!(boolean softGranularStep(long world, int id, double dt) {
    gr::granular_step(wm(world), id as u32, dt).0 as jbyte
});
// Phase 37: voxel digging -> grain generation interlock (dig_grain_body = u32::MAX unlinks).
jni!(boolean softGranularLinkVoxelDig(long world, int dig_grain_body, double grain_mass, double grain_radius) {
    gr::granular_link_voxel_dig(wm(world), dig_grain_body as u32, grain_mass, grain_radius).0 as jbyte
});
jni!(boolean softGranularGetVoxelDigLink(long world, long out_body, long out_mass, long out_radius) {
    gr::granular_get_voxel_dig_link(wcp(world), pm::<u32>(out_body), pm::<f64>(out_mass), pm::<f64>(out_radius)).0 as jbyte
});
// Phase 38: granular <-> rigid-body collision coupling (one gravity_scale=0 proxy sphere per particle).
jni!(boolean softGranularEnableCollision(long world, int id, double particle_radius, int enabled) {
    gr::granular_enable_collision(wm(world), id as u32, particle_radius, jb(enabled)).0 as jbyte
});

// Articulation body (articulation.rs): a chain of spherical rigid bodies + multibody revolute implicit spring-servo joints.
// Link handles interoperate with the existing rigid_body_*/force FFIs; changing the target at runtime relocates the spring rest.
jni!(long softArticulationCreate(long world, double bx, double by, double bz, double dx, double dy, double dz, double ax, double ay, double az, int link_count, double link_radius, double link_mass, long target_angles, int targets_len, double stiffness) {
    id_or_fail(ar::articulation_body_create(
        wm(world),
        v3(bx, by, bz),
        v3(dx, dy, dz),
        v3(ax, ay, az),
        checked_u32_from_jint(link_count),
        link_radius,
        link_mass,
        p::<f64>(target_angles),
        targets_len as u32,
        stiffness,
        0.0,
    ))
});
jni!(long softArticulationLinkHandle(long world, int id, int link_index) {
    handle_or_fail(ar::articulation_body_link_handle(wcp(world), id as u32, link_index as u32) as u64)
});
jni!(long softArticulationLinkCount(long world, int id) {
    ar::articulation_body_link_count(wcp(world), id as u32) as jlong
});
jni!(boolean softArticulationSetJointTarget(long world, int id, int joint_index, double target_angle) {
    ar::articulation_body_set_joint_target(wm(world), id as u32, joint_index as u32, target_angle).0 as jbyte
});

// Capture one frame (usually called after worldStep). Succeeds silently when not recording.
jni!(int debugRecordingCapture(long world) {
    mps_core::rapier::debug_recording::debug_recording_capture(wm(world)) as jint
});

// Drop the retained recording (frees memory). Always returns ERR_OK.
jni!(int debugRecordingDrop(long world) {
    mps_core::rapier::debug_recording::debug_recording_drop(wm(world)) as jint
});

// Enable (or disable) the v2 event segment: later captures append this step's collision start/end and
// contact-force events (5 f64 slots per event) at the frame tail, and the frame magic becomes MPSDR02. It must be called
// after start and before capture; older viewers identify v1 frames by magic, so neither misreads the other.
// Returns `ERR_OK`(0) on success; non-zero is an error code (see `abiLastErrorCode`).
jni!(int debugRecordingEnableEvents(long world, int enable) {
    mps_core::rapier::debug_recording::debug_recording_enable_events(
        wm(world),
        if enable != 0 { Bool::TRUE } else { Bool::FALSE },
    ) as jint
});

// Clear this frame's pending frame-scope entries (v3). Call it first in every step -- without clearing, entries
// would accumulate across steps (frame state changes every step, so accumulating stitches history into one frame).
jni!(int debugRecordingClearFrameScopes(long world) {
    mps_core::rapier::debug_recording::debug_recording_clear_frame_scopes(wm(world)) as jint
});

// Append one frame-scope entry to the next frame (v3).
// Layout: scope_id+1, parent_id+1, origin(3), quat ijKw(4), omega(3) = 12 f64 slots.
// Frames that called it carry the MPSDR03 magic and a scope segment; frames that did not stay v1/v2 (zero format change).
jni!(int debugRecordingPushFrameScope(long world, int scope_id, int parent_id,
        double ox, double oy, double oz,
        double qi, double qj, double qk, double qw,
        double wx, double wy, double wz) {
    mps_core::rapier::debug_recording::debug_recording_push_frame_scope(
        wm(world), scope_id as u32, parent_id as u32,
        ox, oy, oz, qi, qj, qk, qw, wx, wy, wz,
    ) as jint
});

// Append one framed-body attachment to the next frame (v3): handle + frame_id+1 + in-frame position(3) + in-frame velocity(3)
// = 8 f64 slots. The coordinates in this segment are the **authoritative in-frame values**, not the cached root-frame view of translation --
// the latter cannot even hold 7e6 at 1e26 m.
jni!(int debugRecordingPushFrameAttach(long world, long handle, int frame_id,
        double lx, double ly, double lz,
        double vx, double vy, double vz) {
    mps_core::rapier::debug_recording::debug_recording_push_frame_attach(
        wm(world), handle as u64, frame_id as u32, lx, ly, lz, vx, vy, vz,
    ) as jint
});

// Number of framed-body attachments pending for this frame (diagnostics).
jni!(int debugRecordingFrameAttachCount(long world) {
    mps_core::rapier::debug_recording::debug_recording_frame_attach_count(wm(world)) as jint
});

// Attach **star-domain sector** metadata to an already pushed scope (v4).
// scope_id must be exactly what pushFrameScope received (including its +1 encoding).
jni!(int debugRecordingPushFrameSector(long world, int scope_id, int edge_exp,
        double x, double y, double z) {
    mps_core::rapier::debug_recording::debug_recording_push_frame_sector(
        wm(world), scope_id as u32, edge_exp as u32, x, y, z,
    ) as jint
});

// Attach **universe-domain** metadata to an already pushed scope (v5, see §7).
// index is 96 bytes of big-endian two's complement (3 × 32), the same shape as the cosmosFrameDomainOut output.
// Not pushing this segment -> the recorded frames lose domain membership (dynamics stay bit-identical, so nothing goes red).
jni_e_c!(int debugRecordingPushFrameDomain(env _env, class _class, long world, int frame_id,
        int edge_exp, byte_array index) {
    match jbytearray_to_array(&_env, index) {
        // null = the frame is a domain but has no index (the domain containing the origin): the C side accepts null.
        None => mps_core::rapier::debug_recording::debug_recording_push_frame_domain(
            wm(world), frame_id as u32, edge_exp as u32, std::ptr::null(),
        ) as jint,
        Some(bytes) => {
            if bytes.len() != 96 {
                er::set_error(er::ERR_INVALID_ARGUMENT, "domain index must be 96 bytes");
                return er::ERR_INVALID_ARGUMENT as jint;
            }
            mps_core::rapier::debug_recording::debug_recording_push_frame_domain(
                wm(world), frame_id as u32, edge_exp as u32, bytes.as_ptr(),
            ) as jint
        }
    }
});

// How many slots one universe-domain entry occupies (27).
jni!(int debugRecordingDomainSlots() {
    mps_core::rapier::debug_recording::debug_recording_domain_slots() as jint
});

// How many slots one framed-body attachment entry occupies (8).
jni!(int debugRecordingAttachSlots() {
    mps_core::rapier::debug_recording::debug_recording_attach_slots() as jint
});

// Number of frame-scope entries pending for this frame (diagnostics).
jni!(int debugRecordingFrameScopeCount(long world) {
    mps_core::rapier::debug_recording::debug_recording_frame_scope_count(wm(world)) as jint
});

// How many f64 slots one frame-scope entry occupies (hosts size the export buffer with it).
jni!(int debugRecordingScopeSlots() {
    mps_core::rapier::debug_recording::debug_recording_scope_slots() as jint
});

// Export the whole recording (two-phase: call with out=0 first to get the total f64 slot count, then allocate a buffer and call again).
// blob: [frame_count, dropped, per frame (magic, count, dt, per body handle+13 lanes)].
// Returns the number of slots written / 0 (buffer too small or no recording).
jni!(int debugRecordingExport(long world, long out, int out_len) {
    mps_core::rapier::debug_recording::debug_recording_export(
        wm(world),
        pm::<f64>(out),
        checked_u32_from_jint(out_len),
    ) as jint
});

// Read one frame (0 = oldest retained frame). Layout [count, dt, per body handle+13 lanes].
// Returns the slot count / 0 (out of range or buffer too small).
jni!(int debugRecordingFrame(long world, int frame_index, long out, int out_len) {
    mps_core::rapier::debug_recording::debug_recording_frame(
        wm(world),
        checked_u32_from_jint(frame_index),
        pm::<f64>(out),
        checked_u32_from_jint(out_len),
    ) as jint
});

// Start recording. max_frames = ring capacity (1..=MAX_OUTPUT_CAPACITY); overflow overwrites the oldest frame.
// Returns `ERR_OK`(0) on success; non-zero is an error code (see `abiLastErrorCode`).
jni!(int debugRecordingStart(long world, int max_frames) {
    mps_core::rapier::debug_recording::debug_recording_start(wm(world), checked_u32_from_jint(max_frames)) as jint
});

// Stop recording and return the number of retained frames (0 = not recording, error code ERR_UNSUPPORTED).
jni!(int debugRecordingStop(long world) {
    mps_core::rapier::debug_recording::debug_recording_stop(wm(world)) as jint
});

// Register a hail cloud (horizontal disc footprint; intensity = expected impacts per second per square metre of reference area).
jni!(int disasterAddHail(long world, double cx, double cy, double cz, double radius, double intensity, double hail_radius, long out_id) {
    dis::disaster_add_hail(
        wm(world),
        v3(cx, cy, cz),
        radius,
        intensity,
        hail_radius,
        pm::<u32>(out_id),
    ) as jint
});

// Register a tornado (vertical axis through base).
jni!(int disasterAddTornado(long world, double bx, double by, double bz, double max_wind, double core_radius, double top_height, double tx, double ty, double tz, double spin, double updraft_fraction, long out_id) {
    dis::disaster_add_tornado(
        wm(world),
        v3(bx, by, bz),
        max_wind,
        core_radius,
        top_height,
        v3(tx, ty, tz),
        spin,
        updraft_fraction,
        pm::<u32>(out_id),
    ) as jint
});

// Register a typhoon (same model as a hurricane; `spin` = -1 means clockwise in the southern hemisphere).
// Passing 0 for inflow / exponent / ref_height uses the defaults (0.15 / 0.11 / 10 m).
// `out_id` receives the stable source id; returns 0 = ERR_OK.
jni!(int disasterAddTyphoon(long world, double cx, double cy, double cz, double max_wind, double radius_max_wind, double tx, double ty, double tz, double spin, double inflow, double exponent, double ref_height, long out_id) {
    dis::disaster_add_typhoon(
        wm(world),
        v3(cx, cy, cz),
        max_wind,
        radius_max_wind,
        v3(tx, ty, tz),
        spin,
        inflow,
        exponent,
        ref_height,
        pm::<u32>(out_id),
    ) as jint
});

// Advance all disaster sources (storm-centre translation, hail RNG grid walk); call it every frame before apply.
jni!(int disasterAdvance(long world, double dt) {
    dis::disaster_advance(wm(world), dt) as jint
});

// Apply wind drag + hail impacts. Passing 0 for air_density uses the ISA sea-level default of 1.225 kg/m³.
// The counters have "this call" semantics.
jni!(int disasterApplyForces(long world, double air_density, double drag_coefficient, double reference_area, double dt, int wake_up, long out_body_count, long out_impact_count) {
    dis::disaster_apply_forces(
        wm(world),
        air_density,
        drag_coefficient,
        reference_area,
        dt,
        jb(wake_up),
        pm::<u32>(out_body_count),
        pm::<u32>(out_impact_count),
    ) as jint
});

jni!(int disasterClear(long world) {
    dis::disaster_clear(wm(world)) as jint
});

jni!(int disasterRemove(long world, int id) {
    dis::disaster_remove(wm(world), id_from_jint(id)) as jint
});

// Sample the cyclonic pressure drop (Pa) into `out_drop`.
jni!(int disasterSamplePressureDrop(long world, double px, double py, double pz, double air_density, long out_drop) {
    dis::disaster_sample_pressure_drop(wm(world), v3(px, py, pz), air_density, pm::<f64>(out_drop)) as jint
});

// Sample the composite wind field (typhoon + tornado summed) into `out_wind` (3 f64s).
jni!(int disasterSampleWind(long world, double px, double py, double pz, long out_wind) {
    dis::disaster_sample_wind(wm(world), v3(px, py, pz), pm::<Vec3>(out_wind)) as jint
});

// `seeds` is a `long` to an array of 24-byte Vec3 entries (x@0, y@8, z@16) in
// the body's local space; `edge_shrink` is a fraction in [0.0, 0.5) removed
// from each side of every fragment's half-extents (0.0 keeps exact cells).
jni!(long fractureMeshBodyCreateWithVoronoi(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, long seeds, int seed_count, long material, int connect_fragments, double edge_shrink) {
    let Some(material) = read_arg(p::<FractureMaterial>(material)) else { return -1 };
    fm::fracture_mesh_body_create_with_voronoi(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz),
        v3(min_x,min_y,min_z), v3(max_x,max_y,max_z),
        p::<Vec3>(seeds), checked_u32_from_jint(seed_count),
        material, jb(connect_fragments), edge_shrink) as jlong
});

jni!(boolean fractureMeshBodyEnableImpactDamage(long world, int id, double scale, double threshold) {
    fm::fracture_mesh_body_enable_impact_damage(wm(world), id_from_jint(id), scale, threshold).0 as jbyte
});

jni!(boolean fractureMeshBodyGetImpactDamage(long world, int id, long out_damage) {
    fm::fracture_mesh_body_get_impact_damage(wm(world), id_from_jint(id), pm::<f64>(out_damage)).0 as jbyte
});

// `granular_id == u32::MAX` unlinks the debris routing; the remaining
// parameters are ignored in that case.
jni!(boolean fractureMeshBodyLinkGranularDebris(long world, int id, int granular_id, double size_threshold, double grain_mass, double grain_radius) {
    fm::fracture_mesh_body_link_granular_debris(wm(world), id_from_jint(id), granular_id as u32, size_threshold, grain_mass, grain_radius).0 as jbyte
});

// Register a volcano. Passing 0 for lava_temperature uses the basalt default of 1473.15 K; ejecta_rate is
// volcanic bombs per second (0 disables ejection); max_updraft may be 0 (lava lake: no wind, full heat exposure).
jni!(int volcanoAdd(long world, double vx, double vy, double vz, double plume_radius, double plume_height, double max_updraft, double lava_temperature, double ejecta_rate, long out_id) {
    vol::volcano_add(
        wm(world),
        v3(vx, vy, vz),
        plume_radius,
        plume_height,
        max_updraft,
        lava_temperature,
        ejecta_rate,
        pm::<u32>(out_id),
    ) as jint
});

jni!(int volcanoAdvance(long world, double dt) {
    vol::volcano_advance(wm(world), dt) as jint
});

// Apply plume drag + volcanic bombs + heating/melting. melt_point (K), melt_rate (fraction lost per second
// at twice the superheat), heat_exchange_rate (1/s). Fully melted rigid bodies are disabled in place and written
// into `out_melted` (at most capacity packed handles). The counters have "this call" semantics.
jni!(int volcanoApply(long world, double dt, double melt_point, double melt_rate, double heat_exchange_rate, int wake_up, long out_bomb_count, long out_melted, int melted_capacity, long out_melted_count) {
    vol::volcano_apply(
        wm(world),
        dt,
        melt_point,
        melt_rate,
        heat_exchange_rate,
        jb(wake_up),
        pm::<u32>(out_bomb_count),
        pm::<u64>(out_melted),
        checked_u32_from_jint(melted_capacity),
        pm::<u32>(out_melted_count),
    ) as jint
});

// Query a rigid body's temperature (K). Bodies that were never tracked return ERR_NOT_FOUND (3).
jni!(int volcanoBodyTemperature(long world, long body, long out_temp) {
    vol::volcano_body_temperature(wm(world), body as RRaw, pm::<f64>(out_temp)) as jint
});

// Remove all volcano sources and reset the per-body thermal/melt state (already melted bodies stay disabled).
jni!(int volcanoClear(long world) {
    vol::volcano_clear(wm(world)) as jint
});

jni!(int volcanoRemove(long world, int id) {
    vol::volcano_remove(wm(world), id_from_jint(id)) as jint
});

// Sample the plume flow field (m/s) into `out_flow` (3 f64s).
jni!(int volcanoSampleFlow(long world, double px, double py, double pz, long out_flow) {
    vol::volcano_sample_flow(wm(world), v3(px, py, pz), pm::<Vec3>(out_flow)) as jint
});

// Sample the plume exposure temperature (K, never below ambient) into `out_temp`.
jni!(int volcanoSampleTemperature(long world, double px, double py, double pz, long out_temp) {
    vol::volcano_sample_temperature(wm(world), v3(px, py, pz), pm::<f64>(out_temp)) as jint
});

// Script-override a rigid body's temperature (K); creates the thermal state if absent.
jni!(int volcanoSetBodyTemperature(long world, long body, double temperature) {
    vol::volcano_set_body_temperature(wm(world), body as RRaw, temperature) as jint
});

// Compound-baker: deterministically bake a voxel grid into a list of min/max boxes (6 f64 per box,
// world coordinates). Two-phase: out=0 queries the box count, then allocate a buffer and fetch the boxes. The Java side caches the box list per chunk
// coordinate and, on chunk reload, rebuilds from the cache with colliderBuilderCreateCompoundBoxes --
// zero voxel re-upload, zero re-bake.
// Returns the box count / 0 (invalid arguments or buffer too small; error code in abiLastErrorCode).
jni!(int voxelBakeBoxes(long voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, long out_boxes, int out_count) {
    vx::voxel_bake_boxes(
        p::<u8>(voxels),
        checked_u32_from_jint(size_x),
        checked_u32_from_jint(size_y),
        checked_u32_from_jint(size_z),
        voxel_size_x, voxel_size_y, voxel_size_z,
        v3(origin_x, origin_y, origin_z),
        pm::<f64>(out_boxes),
        checked_u32_from_jint(out_count),
    ) as jint
});

// are consumed/freed on the Rust side; keep no-op to avoid double free.
#[unsafe(export_name = "Java_org_polaris2023_mps_collision_rapier_RapierConnect_RustMemoryFree")]
#[allow(non_snake_case)]
pub extern "system" fn RustMemoryFree(_env: JNIEnv, _class: jclass, _handle: jlong) {}
