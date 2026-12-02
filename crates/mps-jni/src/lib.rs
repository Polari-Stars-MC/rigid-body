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
    soft_body as sb, spaceflight as sf, thermo as th, tire_model as tm, vehicle as vc,
    volcano as vol, voxel as vx, world as wo,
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

/// Java 面的失败契约：**句柄/指针一律返回 -1 表示失败**（0 是合法句柄）。
///
/// 内部（mps-core / mps-cosmos）历史上用 0 当失败，这里统一翻成 -1，
/// 免得"第一个插入的刚体句柄打包成 0"这种撞哨兵问题再出现。
fn handle_or_fail(value: u64) -> jlong {
    if value == 0 { -1 } else { value as jlong }
}

/// 同 [`handle_or_fail`]，给 `*mut T` 用。
fn ptr_or_fail<T>(value: *mut T) -> jlong {
    if value.is_null() { -1 } else { to_jlong(value) }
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
    // Java 面失败契约统一 -1（0 是合法句柄/索引）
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
    // 形状同 `jni!`：轨道物理和刚体物理合并后走同一个 Java 类，
    // 导出前缀统一是 `Java_org_polaris2023_mps_MPSNative_`。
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

//世界管理
jni!(long worldCreate(double gravity_x, double gravity_y, double gravity_z) { to_jlong(wo::world_create(v3(gravity_x, gravity_y, gravity_z))) });
jni!(long worldCreateWithCollisionMode(double gravity_x, double gravity_y, double gravity_z, int mode) { to_jlong(mps_core::rapier::collision_mode::world_create_with_collision_mode(v3(gravity_x, gravity_y, gravity_z), mode as u32)) });
jni!(boolean worldSetDefaultCollisionMode(long world, int mode) { mps_core::rapier::collision_mode::world_set_default_collision_mode(wm(world), mode as u32).0 as jbyte });
jni!(int worldGetDefaultCollisionMode(long world) { mps_core::rapier::collision_mode::world_get_default_collision_mode(wcp(world)) as jint });
jni!(long worldInsertDefaultCollider(long world, long body, long simple_builder, long compound_builder) { mps_core::rapier::collision_mode::world_insert_default_collider(wm(world), body as u64, cp::<CBH>(simple_builder), cp::<CBH>(compound_builder)) as jlong });
jni!(void worldDestroy(long world) { wo::world_destroy(wm(world)); });
jni!(void worldStep(long world, double delta_seconds) { wo::world_step(wm(world), delta_seconds); });
jni!(boolean worldApplyRuntimeSettings(long world, int solver_iterations, int ccd_substeps, int collision_events, int contact_force_events, int enable_ccd, int enable_sleeping) { wo::world_apply_runtime_settings(wm(world), solver_iterations as u32, ccd_substeps as u32, collision_events as u32, contact_force_events as u32, enable_ccd as u32, enable_sleeping as u32).0 as jbyte });

// 浮动原点自动重定位（ §2）：pivot 刚体离世界原点超过 `threshold`
// 米时，把全体刚体位姿平移 `-pivot`（速度/重力不动）。
// 返回 1 = 已执行，`out_offset`（3×f64 native 缓冲，24 字节）收到实际平移量；
// 0 = 未执行。返回 0 时错误细节在 `abiLastErrorCode`：阈值非法
// （ERR_INVALID_ARGUMENT）、pivot 句柄已死（ERR_NOT_FOUND）、或世界含
// 软体/流体/颗粒/录制中（ERR_UNSUPPORTED，不做半平移）。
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

jni!(void worldSetGravity(long world, double x, double y, double z) { wo::world_set_gravity(m::<WH>(world), v3(x, y, z)); });

jni_e_c!(double_array worldGetGravity(env _env, class _class, long world) { vec3_to_j_double_array(_env, wo::world_get_gravity(cp::<WH>(world))) });
jni!(void worldGetGravityOut(long world, long out_gravity) { wo::world_get_gravity_out(cp::<WH>(world), pm::<Vec3>(out_gravity)); });
jni!(int worldGetRigidBodySetSize(long world) { wo::world_get_rigid_body_set_size(cp::<WH>(world)) });
jni!(int worldGetColliderSetSize(long world) { wo::world_get_collider_set_size(cp::<WH>(world)) });

jni!(int worldDynamicBodySnapshotCount(long world) { wo::world_dynamic_body_snapshot_count(cp::<WH>(world)) as jint });
jni!(int worldDynamicBodySnapshot(long world, long out_handles, long out_values, int capacity) { wo::world_dynamic_body_snapshot(cp::<WH>(world),pm::<RRaw>(out_handles),pm::<f64>(out_values),u32_from_jint(capacity)) as jint });
jni!(boolean worldSetIntegrationParameters(long world, double dt, int solver_iterations, int ccd_substeps) { wo::world_set_integration_parameters(m::<WH>(world), dt, u32_from_jint(solver_iterations), u32_from_jint(ccd_substeps)).0 as jbyte });
jni!(int worldGetIntegrationParameters(long world, long out_values, int capacity) { wo::world_get_integration_parameters(cp::<WH>(world), pm::<f64>(out_values), u32_from_jint(capacity)) as jint });
jni!(int worldBodySnapshotCount(long world) { wo::world_body_snapshot_count(cp::<WH>(world)) as jint });
jni!(int worldBodySnapshot(long world, long out_handles, long out_values, int capacity) { wo::world_body_snapshot(cp::<WH>(world), pm::<RRaw>(out_handles), pm::<f64>(out_values), u32_from_jint(capacity)) as jint });
jni!(int worldUpdateBodyPoses(long world, long handles, long values, int count, int wake_up) { wo::world_update_body_poses(m::<WH>(world), p::<RRaw>(handles), p::<f64>(values), u32_from_jint(count), jb(wake_up)) as jint });
jni!(int worldUpdateBodyVelocities(long world, long handles, long values, int count, int wake_up) { wo::world_update_body_velocities(m::<WH>(world), p::<RRaw>(handles), p::<f64>(values), u32_from_jint(count), jb(wake_up)) as jint });

#[cfg(feature = "relative-force")]
jni!(boolean worldSetRelativeForceEnabled(long world, long handle, int enabled, double lx, double ly, double lz) { wo::world_set_relative_force_enabled(m::<WH>(world), handle as RRaw, jb(enabled), v3(lx, ly, lz)).0 as jbyte });
#[cfg(feature = "relative-force")]
jni!(boolean worldGetRelativeForceEnabled(long world, long handle) { wo::world_get_relative_force_enabled(cp::<WH>(world), handle as RRaw).0 as jbyte });
#[cfg(feature = "relative-force")]
jni_e_c!(double_array worldGetRelativeForceLocalPoint(env _env, class _class, long world, long handle) { vec3_to_j_double_array(_env, wo::world_get_relative_force_local_point(cp::<WH>(world), handle as RRaw)) });
#[cfg(feature = "relative-force")]
jni!(boolean worldSetRelativeForceLocalPoint(long world, long handle, double lx, double ly, double lz) { wo::world_set_relative_force_local_point(m::<WH>(world), handle as RRaw, v3(lx, ly, lz)).0 as jbyte });
#[cfg(feature = "relative-force")]
jni!(boolean worldRemoveRelativeForce(long world, long handle) { wo::world_remove_relative_force(m::<WH>(world), handle as RRaw).0 as jbyte });

//世界插入
jni!(long worldInsertRigidBody(long world, long memory_handle) { handle_or_fail(rb::world_insert_rigid_body(m::<WH>(world), m::<RB>(memory_handle)) as u64) });
jni!(boolean worldRemoveRigidBody(long world, long handle, int remove_attached_colliders) { rb::world_remove_rigid_body(m::<WH>(world), handle as RRaw, jb(remove_attached_colliders)).0 as jbyte });
jni!(long worldCopyRigidBody(long world, long handle) { handle_or_fail(rb::world_copy_rigid_body(m::<WH>(world), handle as RRaw) as u64) });
jni!(void rigidBodyDestroyRaw(long rigid_body) { rb::rigid_body_destroy_raw(m::<RB>(rigid_body)); });
jni!(long worldInsertCollider(long world, long memory_handle) { handle_or_fail(col::world_insert_collider(m::<WH>(world), m::<CB>(memory_handle)) as u64) });
jni!(long worldInsertColliderWithParent(long world, long memory_handle, long parent) { handle_or_fail(col::world_insert_collider_with_parent(m::<WH>(world), m::<CB>(memory_handle), parent as RRaw) as u64) });
jni!(boolean worldRemoveCollider(long world, long handle, int wake_up) { col::world_remove_collider(m::<WH>(world), handle as CRaw, jb(wake_up)).0 as jbyte });
jni!(long worldCopyCollider(long world, long handle)  { handle_or_fail(col::world_copy_collider(m::<WH>(world), handle as CRaw) as u64) });
jni!(void colliderDestroyRaw(long collider) { col::collider_destroy_raw(m::<CB>(collider)); });

jni!(long colliderBuilderCreate(int shape_type, double a, double b, double c) { ptr_or_fail(col::collider_builder_create(self::shape_type(shape_type), v3(a, b, c))) });
jni!(long colliderBuilderCreateHalfSpace(double nx, double ny, double nz) { ptr_or_fail(col::collider_builder_create_halfspace(v3(nx, ny, nz))) });
jni_e_c!(long colliderBuilderCreateHeightmap(env _env, class _class, long data, int data_x, int data_y, double scale_x, double scale_y, double scale_z) { ptr_or_fail(col::collider_builder_create_heightmap(p::<f64>(data), u32_from_jint(data_x), u32_from_jint(data_y), Vec3 { x: scale_x, y: scale_y, z: scale_z })) });
// 地形区块快照 → 碰撞体构建器（不挂刚体）。snapshot 是 Java 侧 Unsafe 保留内存指针，length 实际字节数。
// 材质表不再跟着区块走：Java 在数据包加载后把全局表的共享内存指针塞进来（reload 会再调一次）。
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
    let Some(values) = jbytearray_to_array(&_env, voxels) else {
        return -1;
    };
    ptr_or_fail(vx::collider_builder_create_voxels(values.as_ptr(), u32_from_jint(size_x), u32_from_jint(size_y), u32_from_jint(size_z), voxel_size_x, voxel_size_y, voxel_size_z, v3(origin_x, origin_y, origin_z), VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: jb(dynamic_body), small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) }))
});
jni_e_c!(long colliderBuilderCreateVoxelBytesAuto(env _env, class _class, byte_array voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int dynamic_body) {
    let Some(values) = jbytearray_to_array(&_env, voxels) else {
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

// 就地体素编辑：对已插入的 voxel collider 几何原地更新，handle 不变。
// 单格翻转最贴 Minecraft 挖/放一格；批量覆盖用于 chunk 重载。
// 这两个函数要求 collider 是由 collider_builder_create_voxel* 创建的（world
// 内部保留了源网格），否则返回 false 并报 ERR_UNSUPPORTED。
jni!(boolean colliderVoxelEdit(long world, long handle, int x, int y, int z, int solid) {
    vx::collider_voxel_edit(m::<WH>(world), handle as CRaw, x as i64, y as i64, z as i64, solid).0 as jbyte
});
jni_e_c!(boolean colliderSetVoxels(env _env, class _class, long world, long handle, byte_array voxels, int size_x, int size_y, int size_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, double origin_x, double origin_y, double origin_z, int mode, int dynamic_body, int small_voxel_limit, int mesh_voxel_limit) {
    let Some(values) = jbytearray_to_array(&_env, voxels) else {
        return 0;
    };
    vx::collider_set_voxels(
        m::<WH>(world),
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

// 射线拾取：对单个 voxel collider 投射射线，反查命中的体素 (ix,iy,iz)。
// out_block 是调用方分配的 56 字节缓冲地址（VoxelCoord C 布局）。
jni!(boolean colliderVoxelRayPick(long world, long collider, double ox, double oy, double oz, double dx, double dy, double dz, double max_toi, int solid, long out_block) {
    vx::collider_voxel_ray_pick(
        m::<WH>(world),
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
        m::<WH>(world),
        collider as CRaw,
        v3(px, py, pz),
        out_block as *mut vx::VoxelCoord,
    ).0 as jbyte
});

// 读取单个体素格子是否实心（collider_voxel_edit 的读对偶）。
// out_solid 是调用方分配、能被 Java `boolean` 写入的 1 字节地址。
jni!(boolean colliderVoxelGet(long world, long collider, int x, int y, int z, long out_solid) {
    vx::collider_voxel_read_cell(
        m::<WH>(world),
        collider as CRaw,
        x as i64, y as i64, z as i64,
        out_solid as *mut u8,
    ).0 as jbyte
});

jni!(void colliderBuilderDestroy(long builder) { col::collider_builder_destroy(m::<CBH>(builder)); });

jni_e_c!(double_array colliderGetTranslation(env _env, class _class, long world, long handle) { vec3_to_j_double_array(_env, col::collider_get_translation(cp::<WH>(world), handle as CRaw)) });
jni_e_c!(double_array colliderGetRotation(env _env, class _class, long world, long handle) { quat_to_j_double_array(_env, col::collider_get_rotation(cp::<WH>(world), handle as CRaw)) });
jni!(void colliderGetTranslationOut(long world, long handle, long out_translation) { col::collider_get_translation_out(cp::<WH>(world), handle as CRaw, pm::<Vec3>(out_translation)); });
jni!(void colliderGetRotationOut(long world, long handle, long out_rotation) { col::collider_get_rotation_out(cp::<WH>(world), handle as CRaw, pm::<Quat>(out_rotation)); });
jni!(long colliderGetShapeSize(long world, long handle) { to_jint(col::collider_get_shape_count(cp::<WH>(world), handle as CRaw)) });

jni!(boolean colliderSetPose(long world, long handle, double x, double y, double z, double qi, double qj, double qk, double qw) { col::collider_set_pose(m::<WH>(world), handle as CRaw, v3(x, y, z), qt(qi, qj, qk, qw)).0 as jbyte });
jni!(boolean colliderSetTranslation(long world, long handle, double x, double y, double z) { col::collider_set_translation(m::<WH>(world), handle as CRaw, v3(x, y, z)).0 as jbyte });
jni!(boolean colliderSetRotation(long world, long handle, double qi, double qj, double qk, double qw) { col::collider_set_rotation(m::<WH>(world), handle as CRaw, qt(qi, qj, qk, qw)).0 as jbyte });
jni!(boolean colliderSetSensor(long world, long handle, int sensor) { col::collider_set_sensor(m::<WH>(world), handle as CRaw, jb(sensor)).0 as jbyte });
jni!(boolean colliderSetFriction(long world, long handle, double friction) { col::collider_set_friction(m::<WH>(world), handle as CRaw, friction).0 as jbyte });
jni!(boolean colliderSetFrictionCombineRule(long world, long handle, int rule) { col::collider_set_friction_combine_rule(m::<WH>(world), handle as CRaw, u32_from_jint(rule)).0 as jbyte });
jni!(boolean colliderSetRestitution(long world, long handle, double restitution) { col::collider_set_restitution(m::<WH>(world), handle as CRaw, restitution).0 as jbyte });
jni!(boolean colliderSetRestitutionCombineRule(long world, long handle, int rule) { col::collider_set_restitution_combine_rule(m::<WH>(world), handle as CRaw, u32_from_jint(rule)).0 as jbyte });
jni!(boolean colliderSetCollisionGroups(long world, long handle, int memberships, int filter) { col::collider_set_collision_groups(m::<WH>(world), handle as CRaw, grp(memberships, filter)).0 as jbyte });
jni!(boolean colliderSetSolverGroups(long world, long handle, int memberships, int filter) { col::collider_set_solver_groups(m::<WH>(world), handle as CRaw, grp(memberships, filter)).0 as jbyte });
jni!(boolean colliderSetActiveEvents(long world, long handle, int bits) { col::collider_set_active_events(m::<WH>(world), handle as CRaw, bits as u32).0 as jbyte });
jni!(boolean colliderSetActiveHooks(long world, long handle, int bits) { col::collider_set_active_hooks(m::<WH>(world), handle as CRaw, bits as u32).0 as jbyte });
jni!(boolean colliderSetContactForceEventThreshold(long world, long handle, double threshold) { col::collider_set_contact_force_event_threshold(m::<WH>(world), handle as CRaw, threshold).0 as jbyte });
jni!(double colliderGetDensity(long world, long handle) { col::collider_get_density(cp::<WH>(world), handle as CRaw) });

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

jni!(int rigidBodyGetStatus(long world, long handle) { rb::rigid_body_get_status(cp::<WH>(world), handle as RRaw) as jint });
jni!(boolean rigidBodySetStatus(long world, long handle, int status, int wake_up) { rb::rigid_body_set_status(m::<WH>(world), handle as RRaw, body_status(status), jb(wake_up)).0 as jbyte });

jni_e_c!(double_array rigidBodyGetTranslation(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_translation(cp::<WH>(world), body as RRaw)) });
jni_e_c!(double_array rigidBodyGetRotation(env _env, class _class, long world, long body) { quat_to_j_double_array(_env, rb::rigid_body_get_rotation(cp::<WH>(world), body as RRaw)) });
jni!(void rigidBodyGetTranslationOut(long world, long body, long out_translation) { rb::rigid_body_get_translation_out(cp::<WH>(world), body as RRaw, pm::<Vec3>(out_translation)); });
jni!(void rigidBodyGetRotationOut(long world, long body, long out_rotation) { rb::rigid_body_get_rotation_out(cp::<WH>(world), body as RRaw, pm::<Quat>(out_rotation)); });
jni!(boolean rigidBodySetPose(long world, long body, double x, double y, double z, double qi, double qj, double qk, double qw, int wake_up) { rb::rigid_body_set_pose(m::<WH>(world), body as RRaw, v3(x, y, z), qt(qi, qj, qk, qw), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodySetTranslation(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_set_translation(m::<WH>(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodySetNextKinematicPosition(long world, long body, double x, double y, double z) { rb::rigid_body_set_next_kinematic_position(m::<WH>(world), body as RRaw, v3(x, y, z)).0 as jbyte });
jni!(boolean rigidBodySetRotation(long world, long body, double qi, double qj, double qk, double qw, int wake_up) { rb::rigid_body_set_rotation(m::<WH>(world), body as RRaw, qt(qi, qj, qk, qw), jb(wake_up)).0 as jbyte });
jni!(double rigidBodyGetMass(long world, long body) { rb::rigid_body_get_mass(m::<WH>(world), body as RRaw) });
jni_e_c!(double_array rigidBodyGetForce(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_force(cp::<WH>(world), body as RRaw)) });
jni_e_c!(double_array rigidBodyGetLinvel(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_linvel(cp::<WH>(world), body as RRaw)) });
jni!(void rigidBodyGetLinvelOut(long world, long body, long out_linvel) { rb::rigid_body_get_linvel_out(cp::<WH>(world), body as RRaw, pm::<Vec3>(out_linvel)); });
jni!(boolean rigidBodySetLinvel(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_set_linvel(m::<WH>(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni_e_c!(double_array rigidBodyGetAngvel(env _env, class _class, long world, long body) { vec3_to_j_double_array(_env, rb::rigid_body_get_angvel(cp::<WH>(world), body as RRaw)) });
jni!(void rigidBodyGetAngvelOut(long world, long body, long out_angvel) { rb::rigid_body_get_angvel_out(cp::<WH>(world), body as RRaw, pm::<Vec3>(out_angvel)); });
jni!(boolean rigidBodySetAngvel(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_set_angvel(m::<WH>(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyAddForce(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_add_force(m::<WH>(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyAddForceAtPoint(long world, long body, double x, double y, double z, double px, double py, double pz, int wake_up) { rb::rigid_body_add_force_at_point(m::<WH>(world), body as RRaw, v3(x, y, z), v3(px, py, pz), jb(wake_up)).0 as jbyte });
#[cfg(feature = "relative-force")]
jni!(boolean rigidBodyAddForceAtLocalPoint(long world, long body, double x, double y, double z, double lx, double ly, double lz, int wake_up) { rb::rigid_body_add_force_at_local_point(m::<WH>(world), body as RRaw, v3(x, y, z), v3(lx, ly, lz), jb(wake_up)).0 as jbyte });
#[cfg(feature = "relative-force")]
jni!(boolean rigidBodyAddTorqueAtLocalPoint(long world, long body, double x, double y, double z, double lx, double ly, double lz, int wake_up) { rb::rigid_body_add_torque_at_local_point(m::<WH>(world), body as RRaw, v3(x, y, z), v3(lx, ly, lz), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyResetForce(long world, long body, int wake_up) { rb::rigid_body_reset_force(m::<WH>(world), body as RRaw, jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyAddTorque(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_add_torque(m::<WH>(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyResetTorque(long world, long body, int wake_up) { rb::rigid_body_reset_torque(m::<WH>(world), body as RRaw, jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyApplyImpulse(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_apply_impulse(m::<WH>(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyApplyTorqueImpulse(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_apply_torque_impulse(m::<WH>(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
jni!(boolean rigidBodyEnableCcd(long world, long body, int enabled) { rb::rigid_body_enable_ccd(m::<WH>(world), body as RRaw, jb(enabled)).0 as jbyte });
jni!(boolean rigidBodySleep(long world, long body) { rb::rigid_body_sleep(m::<WH>(world), body as RRaw).0 as jbyte });
jni!(boolean rigidBodyWakeUp(long world, long body, int strong) { rb::rigid_body_wake_up(m::<WH>(world), body as RRaw, jb(strong)).0 as jbyte });
jni!(boolean rigidBodyIsSleeping(long world, long body) { rb::rigid_body_is_sleeping(cp::<WH>(world), body as RRaw).0 as jbyte });
jni!(boolean rigidBodySetSleep(long world, long body) { rb::rigid_body_sleep(m::<WH>(world), body as RRaw).0 as jbyte });
jni!(boolean rigidBodySetWakeUp(long world, long body, int strong) { rb::rigid_body_wake_up(m::<WH>(world), body as RRaw, jb(strong)).0 as jbyte });
jni!(boolean rigidBodyGetIsSleeping(long world, long body) { rb::rigid_body_is_sleeping(cp::<WH>(world), body as RRaw).0 as jbyte });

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
    let world_ptr = cp::<WH>(world);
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
    qu::query_cast_rays(cp::<WH>(world), p::<f64>(rays), u32_from_jint(ray_count), max_toi, jb(solid), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<RayHit>(out_hits), u32_from_jint(capacity)) as jint
});

jni!(long queryProjectPoint(long world, double x, double y, double z, double max_dist, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_projection) {
    let mut collider: CRaw = 0;
    let projection = qu::query_project_point(cp::<WH>(world), v3(x, y, z), max_dist, jb(solid), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), &mut collider as *mut CRaw);
    if let Some(out) = unsafe { pm::<PointProjection>(out_projection).as_mut() } { *out = projection; }
    handle_or_fail(collider as u64)
});
// Phase 5h: query *_out 变体补齐 JNI (直接绑定 query_cast_ray_out / query_project_point_out / query_cast_shape_out)
jni!(long queryCastRayOut(long world, double ox, double oy, double oz, double dx, double dy, double dz, double max_toi, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let world_ptr = cp::<WH>(world);
    if world_ptr.is_null() { er::set_error(er::ERR_NULL_POINTER, "world is null"); return -1; }
    let filter_desc = query_filter_args!(flags, memberships, filter, use_groups, exclude_collider, use_exclude_collider, exclude_rigid_body, use_exclude_rigid_body);
    let hit = qu::query_cast_ray_out(world_ptr, v3(ox, oy, oz), v3(dx, dy, dz), max_toi, jb(solid), filter_desc, pm::<RayHit>(out_hit));
    handle_or_fail(hit as u64)
});
jni!(long queryProjectPointOut(long world, double x, double y, double z, double max_dist, int solid, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_collider, long out_projection) {
    let world_ptr = cp::<WH>(world);
    if world_ptr.is_null() { er::set_error(er::ERR_NULL_POINTER, "world is null"); return -1; }
    let filter_desc = query_filter_args!(flags, memberships, filter, use_groups, exclude_collider, use_exclude_collider, exclude_rigid_body, use_exclude_rigid_body);
    let collider = qu::query_project_point_out(world_ptr, v3(x, y, z), max_dist, jb(solid), filter_desc, pm::<CRaw>(out_collider), pm::<PointProjection>(out_projection));
    handle_or_fail(collider as u64)
});
jni!(long queryCastShapeOut(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double qi, double qj, double qk, double qw, double vx, double vy, double vz, double max_toi, double target_distance, int stop_at_penetration, int compute_impact_geometry_on_penetration, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let hit = qu::query_cast_shape_out(cp::<WH>(world), sd(shape_type, a, b, c, d), v3(tx,ty,tz), qt(qi,qj,qk,qw), v3(vx,vy,vz), ShapeCastOptionsDesc { max_time_of_impact: max_toi, target_distance, stop_at_penetration: jb(stop_at_penetration), compute_impact_geometry_on_penetration: jb(compute_impact_geometry_on_penetration) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<ShapeCastHit>(out_hit));
    handle_or_fail(hit as u64)
});

jni!(int queryIntersectPointCount(long world, double x, double y, double z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_point_count(cp::<WH>(world), v3(x, y, z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectAabbCount(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_aabb_count(cp::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectObb(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    qu::query_intersect_obb(cp::<WH>(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectSphere(long world, double cx, double cy, double cz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    qu::query_intersect_sphere(cp::<WH>(world), Sphere { center: v3(cx,cy,cz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Phase 5g: query_intersect 相交族补齐 JNI (sphere_all / *_count / *_count_all / *_counts / aabb / obb / rigid_bodies)
jni!(int queryIntersectSphereAll(long world, double cx, double cy, double cz, double radius, long out_handles, int capacity) {
    qu::query_intersect_sphere_all(cp::<WH>(world), Sphere { center: v3(cx,cy,cz), radius }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectSphereCount(long world, double cx, double cy, double cz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_sphere_count(cp::<WH>(world), Sphere { center: v3(cx,cy,cz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectSphereCountAll(long world, double cx, double cy, double cz, double radius) {
    qu::query_intersect_sphere_count_all(cp::<WH>(world), Sphere { center: v3(cx,cy,cz), radius }) as jint
});
jni!(int queryIntersectSphereCounts(long world, long spheres, int queryCount, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_counts, int capacity) {
    qu::query_intersect_sphere_counts(cp::<WH>(world), p::<Sphere>(spheres), u32_from_jint(queryCount), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<u32>(out_counts), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectAabb(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    qu::query_intersect_aabb(cp::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectAabbCountAll(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) {
    qu::query_intersect_aabb_count_all(cp::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z)) as jint
});
jni!(int queryIntersectAabbCounts(long world, long aabbs, int queryCount, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_counts, int capacity) {
    qu::query_intersect_aabb_counts(cp::<WH>(world), p::<AabbDesc>(aabbs), u32_from_jint(queryCount), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<u32>(out_counts), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectAabbRigidBodyCountAll(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) {
    qu::query_intersect_aabb_rigid_body_count_all(cp::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z)) as jint
});
jni!(int queryIntersectAabbRigidBodiesAll(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, long out_handles, int capacity) {
    qu::query_intersect_aabb_rigid_bodies_all(cp::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), pm::<RRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Phase 5j: compat aabb_rigid_body 非 _all 变体补齐 JNI
jni!(int queryIntersectAabbRigidBodyCount(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    com::query_intersect_aabb_rigid_body_count(cp::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectAabbRigidBodies(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    com::query_intersect_aabb_rigid_bodies(cp::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<RRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectObbCount(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    qu::query_intersect_obb_count(cp::<WH>(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectObbCountAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw) {
    qu::query_intersect_obb_count_all(cp::<WH>(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }) as jint
});
jni!(int queryIntersectObbCounts(long world, long obbs, int queryCount, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_counts, int capacity) {
    qu::query_intersect_obb_counts(cp::<WH>(world), p::<Obb>(obbs), u32_from_jint(queryCount), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<u32>(out_counts), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectObbAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, long out_handles, int capacity) {
    qu::query_intersect_obb_all(cp::<WH>(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

// Phase 5i: bounds/neural 几何相交族 JNI 补齐 (capsule/ssv/ellipsoid/prism/cylinder/spherical_shell/neural_bounds)
// Capsule
jni!(int queryIntersectCapsuleCount(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_capsule_count(cp::<WH>(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectCapsuleCountAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius) {
    bo::query_intersect_capsule_count_all(cp::<WH>(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }) as jint
});
jni!(int queryIntersectCapsule(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_capsule(cp::<WH>(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectCapsuleAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, long out_handles, int capacity) {
    bo::query_intersect_capsule_all(cp::<WH>(world), Capsule { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Ssv
jni!(int queryIntersectSsvCount(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_ssv_count(cp::<WH>(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectSsvCountAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius) {
    bo::query_intersect_ssv_count_all(cp::<WH>(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }) as jint
});
jni!(int queryIntersectSsv(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_ssv(cp::<WH>(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectSsvAll(long world, double ax, double ay, double az, double bx, double by, double bz, double radius, long out_handles, int capacity) {
    bo::query_intersect_ssv_all(cp::<WH>(world), Ssv { a: v3(ax,ay,az), b: v3(bx,by,bz), radius }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Ellipsoid
jni!(int queryIntersectEllipsoidCount(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_ellipsoid_count(cp::<WH>(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: u32_from_jint(segments) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectEllipsoidCountAll(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments) {
    bo::query_intersect_ellipsoid_count_all(cp::<WH>(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: u32_from_jint(segments) }) as jint
});
jni!(int queryIntersectEllipsoid(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_ellipsoid(cp::<WH>(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: u32_from_jint(segments) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectEllipsoidAll(long world, double cx, double cy, double cz, double rx, double ry, double rz, double qi, double qj, double qk, double qw, int segments, long out_handles, int capacity) {
    bo::query_intersect_ellipsoid_all(cp::<WH>(world), Ellipsoid { center: v3(cx,cy,cz), radii: v3(rx,ry,rz), rotation: qt(qi,qj,qk,qw), segments: u32_from_jint(segments) }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Prism
jni!(int queryIntersectPrismCount(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_prism_count(cp::<WH>(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectPrismCountAll(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw) {
    bo::query_intersect_prism_count_all(cp::<WH>(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }) as jint
});
jni!(int queryIntersectPrism(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_prism(cp::<WH>(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectPrismAll(long world, double cx, double cy, double cz, double radius, double half_height, int sides, double qi, double qj, double qk, double qw, long out_handles, int capacity) {
    bo::query_intersect_prism_all(cp::<WH>(world), Prism { center: v3(cx,cy,cz), radius, half_height, sides: u32_from_jint(sides), rotation: qt(qi,qj,qk,qw) }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// Cylinder
jni!(int queryIntersectCylinderCount(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_cylinder_count(cp::<WH>(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectCylinderCountAll(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw) {
    bo::query_intersect_cylinder_count_all(cp::<WH>(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }) as jint
});
jni!(int queryIntersectCylinder(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_cylinder(cp::<WH>(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectCylinderAll(long world, double cx, double cy, double cz, double radius, double half_height, double qi, double qj, double qk, double qw, long out_handles, int capacity) {
    bo::query_intersect_cylinder_all(cp::<WH>(world), Cylinder { center: v3(cx,cy,cz), radius, half_height, rotation: qt(qi,qj,qk,qw) }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// SphericalShell
jni!(int queryIntersectSphericalShellCount(long world, double cx, double cy, double cz, double inner_radius, double outer_radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    bo::query_intersect_spherical_shell_count(cp::<WH>(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectSphericalShellCountAll(long world, double cx, double cy, double cz, double inner_radius, double outer_radius) {
    bo::query_intersect_spherical_shell_count_all(cp::<WH>(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }) as jint
});
jni!(int queryIntersectSphericalShell(long world, double cx, double cy, double cz, double inner_radius, double outer_radius, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    bo::query_intersect_spherical_shell(cp::<WH>(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectSphericalShellAll(long world, double cx, double cy, double cz, double inner_radius, double outer_radius, long out_handles, int capacity) {
    bo::query_intersect_spherical_shell_all(cp::<WH>(world), SphericalShell { center: v3(cx,cy,cz), inner_radius, outer_radius }, pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
// NeuralBounds
jni!(int queryIntersectNeuralBoundsCount(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    neu::query_intersect_neural_bounds_count(cp::<WH>(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: u32_from_jint(sample_resolution), hidden_width: u32_from_jint(hidden_width), hidden_layers: u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), u32_from_jint(weight_count), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});
jni!(int queryIntersectNeuralBoundsCountAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count) {
    neu::query_intersect_neural_bounds_count_all(cp::<WH>(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: u32_from_jint(sample_resolution), hidden_width: u32_from_jint(hidden_width), hidden_layers: u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), u32_from_jint(weight_count)) as jint
});
jni!(int queryIntersectNeuralBounds(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    neu::query_intersect_neural_bounds(cp::<WH>(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: u32_from_jint(sample_resolution), hidden_width: u32_from_jint(hidden_width), hidden_layers: u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), u32_from_jint(weight_count), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});
jni!(int queryIntersectNeuralBoundsAll(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int sample_resolution, int hidden_width, int hidden_layers, int activation, double output_scale, double padding, long weights, int weight_count, long out_handles, int capacity) {
    neu::query_intersect_neural_bounds_all(cp::<WH>(world), NeuralBoundsDesc { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw), sample_resolution: u32_from_jint(sample_resolution), hidden_width: u32_from_jint(hidden_width), hidden_layers: u32_from_jint(hidden_layers), activation: neural_activation(activation), output_scale, padding }, p::<f64>(weights), u32_from_jint(weight_count), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectVoxelAabb(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    vx::query_intersect_voxel_aabb(cp::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectVoxelAabbCount(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    vx::query_intersect_voxel_aabb_count(cp::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(int queryIntersectVoxelObb(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_handles, int capacity) {
    vx::query_intersect_voxel_obb(cp::<WH>(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body), pm::<CRaw>(out_handles), u32_from_jint(capacity)) as jint
});

jni!(int queryIntersectVoxelObbCount(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body) {
    vx::query_intersect_voxel_obb_count(cp::<WH>(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, query_filter_args!(flags,memberships,filter,use_groups,exclude_collider,use_exclude_collider,exclude_rigid_body,use_exclude_rigid_body)) as jint
});

jni!(long queryCastShape(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double qi, double qj, double qk, double qw, double vx, double vy, double vz, double max_toi, double target_distance, int stop_at_penetration, int compute_impact_geometry_on_penetration, int flags, int memberships, int filter, int use_groups, long exclude_collider, int use_exclude_collider, long exclude_rigid_body, int use_exclude_rigid_body, long out_hit) {
    let hit = qu::query_cast_shape(
        cp::<WH>(world),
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
    handle_or_fail(com::world_insert_dynamic_cuboids(m::<WH>(world), v3(x,y,z), qt(qi,qj,qk,qw), v3(lvx,lvy,lvz), p::<f64>(cuboids), u32_from_jint(cuboid_count), density, friction, restitution, grp(collision_memberships, collision_filter), grp(solver_memberships, solver_filter)) as u64)
});
jni!(long worldInsertStaticTrimesh(long world, long vertices_xyz, int vertex_xyz_len, long indices, int index_len, double friction, double restitution) {
    handle_or_fail(com::world_insert_static_trimesh(m::<WH>(world), p::<f64>(vertices_xyz), u32_from_jint(vertex_xyz_len), p::<u32>(indices), u32_from_jint(index_len), friction, restitution) as u64)
});
jni!(boolean worldRegisterTerrainGravityPolyhedron(long world, long vertices_xyz, int n_vertices, long face_indices, int n_faces, double density) {
    ev::world_register_terrain_gravity_polyhedron(m::<WH>(world), p::<f64>(vertices_xyz), u32_from_jint(n_vertices), p::<u32>(face_indices), u32_from_jint(n_faces), density).0 as jbyte
});
jni!(boolean worldRegisterTerrainGravityDem(long world, long dem, int nx, int ny, double resolution, double reference_radius, double surface_density) {
    ev::world_register_terrain_gravity_dem(m::<WH>(world), p::<f64>(dem), u32_from_jint(nx), u32_from_jint(ny), resolution, reference_radius, surface_density).0 as jbyte
});
jni!(boolean worldRegisterTerrainGravityMascon(long world) {
    ev::world_register_terrain_gravity_mascon(m::<WH>(world)).0 as jbyte
});
jni!(boolean worldUnregisterTerrainGravity(long world) {
    ev::world_unregister_terrain_gravity(m::<WH>(world)).0 as jbyte
});
jni!(long worldInsertStaticVoxelAabb(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int small_voxel_limit, int mesh_voxel_limit, double friction, double restitution) {
    handle_or_fail(vx::world_insert_static_voxel_aabb(m::<WH>(world), aa(min_x,min_y,min_z,max_x,max_y,max_z), voxel_size_x, voxel_size_y, voxel_size_z, VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: Bool::FALSE, small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) }, friction, restitution) as u64)
});
jni!(long worldInsertDynamicVoxelObb(long world, double cx, double cy, double cz, double hx, double hy, double hz, double qi, double qj, double qk, double qw, double voxel_size_x, double voxel_size_y, double voxel_size_z, int mode, int small_voxel_limit, int mesh_voxel_limit, double density, double friction, double restitution) {
    handle_or_fail(vx::world_insert_dynamic_voxel_obb(m::<WH>(world), Obb { center: v3(cx,cy,cz), half_extents: v3(hx,hy,hz), rotation: qt(qi,qj,qk,qw) }, voxel_size_x, voxel_size_y, voxel_size_z, VoxelColliderOptions { mode: voxel_mode(mode), dynamic_body: Bool::TRUE, small_voxel_limit: u32_from_jint(small_voxel_limit), mesh_voxel_limit: u32_from_jint(mesh_voxel_limit) }, density, friction, restitution) as u64)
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
jni!(long worldInsertImpulseJoint(long world, long body1, long body2, long builder, int wake_up) { handle_or_fail(jo::world_insert_impulse_joint(m::<WH>(world), body1 as RRaw, body2 as RRaw, m::<JBH>(builder), jb(wake_up)) as u64) });
jni!(boolean worldRemoveImpulseJoint(long world, long handle, int wake_up) { jo::world_remove_impulse_joint(m::<WH>(world), handle as JRaw, jb(wake_up)).0 as jbyte });
// impulse joint 的力/力矩伺服（C ABI `world_joint_set_motor`）。multibody 那套另有
// `worldMultibodyJointSetMotor`；两边签名不同，不能互相替代——Java 侧分别声明。
jni!(boolean worldJointSetMotor(long world, long handle, int axis, double target, double stiffness, double damping, double max_force) {
    jo::world_joint_set_motor(m::<WH>(world), handle as JRaw, axis as u32, target, stiffness, damping, max_force).0 as jbyte
});

// ---- multibody joint（解运动方程那套）----
jni!(long worldInsertMultibodyJoint(long world, long body1, long body2, long builder, int wake_up) {
    handle_or_fail(jo::world_insert_multibody_joint(m::<WH>(world), body1 as RRaw, body2 as RRaw, m::<JBH>(builder), jb(wake_up)))
});
jni!(boolean worldMultibodyJointSetMotor(long world, long handle, int axis, double target, double stiffness) {
    jo::world_multibody_joint_set_motor(m::<WH>(world), handle as u64, axis as u32, target, stiffness).0 as jbyte
});
// 真正的刹车：关刚度、留阻尼。伺服（k>0）松手后仍会把关节拉回旧目标角，
// 纯阻尼（k=0, c>0）没有目标角，只消耗角速度，关节才会停。
jni!(boolean worldMultibodyJointSetSpringDamping(long world, long handle, int axis, double damping) {
    jo::world_multibody_joint_set_spring_damping(wm(world), handle as u64, axis as u32, damping).0 as jbyte
});
jni!(boolean worldMultibodyJointBrake(long world, long handle, int axis, double damping) {
    jo::world_multibody_joint_brake(wm(world), handle as u64, axis as u32, damping).0 as jbyte
});
// 读关节自己的广义坐标。挂在 multibody 上的刚体，其 angvel 会被求解器每步覆盖，
// 所以观察关节运动只能读这个。
jni!(double worldMultibodyJointGetCoordinate(long world, long handle, int axis) {
    jo::world_multibody_joint_get_coordinate(wm(world), handle as u64, axis as u32)
});
// 力矩/力上限：对应 impulse joint 那边 `worldJointSetMotor` 的 maxForce。
// 真实电机的可用转矩是转速的函数，宿主每步按 mps-formula::motors 算包络再写进来。
jni!(boolean worldMultibodyJointSetMaxForce(long world, long handle, int axis, double max_force) {
    jo::world_multibody_joint_set_max_force(wm(world), handle as u64, axis as u32, max_force).0 as jbyte
});
jni!(double worldMultibodyJointGetMaxForce(long world, long handle, int axis) {
    jo::world_multibody_joint_get_max_force(wm(world), handle as u64, axis as u32)
});
// 权威的广义速度：求解器每步用它在内部覆盖刚体速度，算转矩包络必须读这个。
jni!(double worldMultibodyJointGetVelocity(long world, long handle, int axis) {
    jo::world_multibody_joint_get_velocity(wm(world), handle as u64, axis as u32)
});
jni!(boolean worldRemoveMultibodyJoint(long world, long handle, int wake_up) {
    jo::world_remove_multibody_joint(m::<WH>(world), handle as u64, jb(wake_up)).0 as jbyte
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
    let movement = cc::character_controller_move_shape(cp::<WH>(world), m::<CCH>(controller), dt, sd(shape_type,a,b,c,d), v3(tx,ty,tz), qt(qi,qj,qk,qw), v3(dx,dy,dz));
    if let Some(out) = unsafe { pm::<EffectiveCharacterMovement>(out_movement).as_mut() } { *out = movement; }
    movement.grounded.0 as jbyte
});
jni!(boolean characterControllerMoveShapeWithTerrain(long world, long controller, double dt, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double qi, double qj, double qk, double qw, double dx, double dy, double dz, long out_movement) {
    let movement = cc::character_controller_move_shape_with_terrain(cp::<WH>(world), m::<CCH>(controller), dt, sd(shape_type,a,b,c,d), v3(tx,ty,tz), qt(qi,qj,qk,qw), v3(dx,dy,dz));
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
    cc::character_controller_solve_impulses(m::<WH>(world), m::<CCH>(controller), dt, sd(shape_type,a,b,c,d), character_mass).0 as jbyte
});

// ---- Character body (third body type) ----
jni!(long characterBodyCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz) {
    handle_or_fail(cb_::character_body_create(m::<WH>(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz)) as u64)
});
jni!(boolean characterBodyMove(long world, int id, double dx, double dy, double dz, double dt, long out_movement) {
    let mv = cb_::character_body_move(m::<WH>(world), u32_from_jint(id), v3(dx,dy,dz), dt);
    if let Some(out) = unsafe { pm::<EffectiveCharacterMovement>(out_movement).as_mut() } { *out = mv; }
    mv.grounded.0 as jbyte
});
jni!(boolean characterBodyGetTranslation(long world, int id, long out) {
    cb_::character_body_get_translation(cp::<WH>(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean characterBodyDestroy(long world, int id) {
    cb_::character_body_destroy(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean characterBodySetUp(long world, int id, double ux, double uy, double uz) {
    cb_::character_body_set_up(m::<WH>(world), u32_from_jint(id), v3(ux,uy,uz)).0 as jbyte
});
jni!(boolean characterBodySetOffsetAbsolute(long world, int id, double offset) {
    cb_::character_body_set_offset_absolute(m::<WH>(world), u32_from_jint(id), offset).0 as jbyte
});
jni!(boolean characterBodySetOffsetRelative(long world, int id, double offset) {
    cb_::character_body_set_offset_relative(m::<WH>(world), u32_from_jint(id), offset).0 as jbyte
});
jni!(boolean characterBodySetAutostep(long world, int id, int enabled, double max_height, double min_width, int include_dynamic_bodies) {
    cb_::character_body_set_autostep(m::<WH>(world), u32_from_jint(id), jb(enabled), max_height, min_width, jb(include_dynamic_bodies)).0 as jbyte
});
jni!(boolean characterBodySetSnapToGround(long world, int id, int enabled, double distance) {
    cb_::character_body_set_snap_to_ground(m::<WH>(world), u32_from_jint(id), jb(enabled), distance).0 as jbyte
});
jni!(boolean characterBodySetSlopeAngles(long world, int id, double max_climb_angle, double min_slide_angle) {
    cb_::character_body_set_slope_angles(m::<WH>(world), u32_from_jint(id), max_climb_angle, min_slide_angle).0 as jbyte
});
jni!(boolean characterBodySetSlide(long world, int id, int enabled) {
    cb_::character_body_set_slide(m::<WH>(world), u32_from_jint(id), jb(enabled)).0 as jbyte
});
jni!(boolean characterBodyIsGrounded(long world, int id) {
    cb_::character_body_is_grounded(cp::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean characterBodyIsSlidingDownSlope(long world, int id) {
    cb_::character_body_is_sliding_down_slope(cp::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean characterBodySetShape(long world, int id, int shape_type, double a, double b, double c, double d) {
    cb_::character_body_set_shape(m::<WH>(world), u32_from_jint(id), sd(shape_type,a,b,c,d)).0 as jbyte
});
jni!(boolean characterBodyIsOnGround(long world, int id) {
    cb_::character_body_is_on_ground(cp::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(int characterBodyCollisionCount(long world, int id) {
    cb_::character_body_collision_count(cp::<WH>(world), u32_from_jint(id)) as jint
});
jni!(long characterBodyGetCollision(long world, int id, int index, long out_collision) {
    let collision = cb_::character_body_get_collision(cp::<WH>(world), u32_from_jint(id), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<CharacterCollision>(out_collision).as_mut() } { *out = collision; }
    handle_or_fail(collision.collider as u64)
});
jni!(boolean characterBodySolveImpulses(long world, int id, double dt, double character_mass) {
    cb_::character_body_solve_impulses(m::<WH>(world), u32_from_jint(id), dt, character_mass).0 as jbyte
});
jni!(boolean characterBodySetApplyImpulsesToDynamicBodies(long world, int id, boolean enabled) {
    cb_::character_body_set_apply_impulses_to_dynamic_bodies(m::<WH>(world), u32_from_jint(id), Bool::from(enabled != 0)).0 as jbyte
});

jni!(long characterBodyMoveWithTerrain(long world, int id, double dx, double dy, double dz, double dt, long out_movement) {
    let m = cb_::character_body_move_with_terrain(m::<WH>(world), u32_from_jint(id), v3(dx,dy,dz), dt);
    if let Some(out) = unsafe { pm::<EffectiveCharacterMovement>(out_movement).as_mut() } { *out = m; }
    handle_or_fail(m.translation.y as u64)
});

// ---- Sensor trigger zone (fourth body type) ----
jni!(long sensorZoneCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz) {
    handle_or_fail(sz::sensor_zone_create(m::<WH>(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz)) as u64)
});
jni!(boolean sensorZoneSetEnabled(long world, int id, int enabled) {
    sz::sensor_zone_set_enabled(m::<WH>(world), u32_from_jint(id), jb(enabled)).0 as jbyte
});
jni!(boolean sensorZoneSetShape(long world, int id, int shape_type, double a, double b, double c, double d) {
    sz::sensor_zone_set_shape(m::<WH>(world), u32_from_jint(id), sd(shape_type,a,b,c,d)).0 as jbyte
});
jni!(boolean sensorZonePoll(long world, int id) {
    sz::sensor_zone_poll(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(int sensorZoneContactCount(long world, int id) {
    sz::sensor_zone_contact_count(cp::<WH>(world), u32_from_jint(id)) as jint
});
jni!(int sensorZoneGetContacts(long world, int id, long out, int max_count) {
    sz::sensor_zone_get_contacts(cp::<WH>(world), u32_from_jint(id), pm::<CRaw>(out), u32_from_jint(max_count)) as jint
});
jni!(boolean sensorZoneIsTriggered(long world, int id) {
    sz::sensor_zone_is_triggered(cp::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean sensorZoneSetEdge(long world, int id, int edge) {
    sz::sensor_zone_set_edge(m::<WH>(world), u32_from_jint(id), jb(edge)).0 as jbyte
});
jni!(boolean sensorZoneGetTranslation(long world, int id, long out) {
    sz::sensor_zone_get_translation(cp::<WH>(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean sensorZoneConsume(long world, int id) {
    sz::sensor_zone_consume(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean sensorZoneClear(long world, int id) {
    sz::sensor_zone_clear(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean sensorZoneSetTranslation(long world, int id, double tx, double ty, double tz) {
    sz::sensor_zone_set_translation(m::<WH>(world), u32_from_jint(id), v3(tx,ty,tz)).0 as jbyte
});
jni!(boolean sensorZoneDestroy(long world, int id) {
    sz::sensor_zone_destroy(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});

// ---- Force Queue (shared-memory zero-copy force application) ----
jni!(int rigidBodyConsumeForceQueue(long world, long queue) {
    rigid_body_consume_force_queue(m::<WH>(world), pm::<ForceQueueHeader>(queue)) as jint
});

// ---- Ray-cast vehicle controller (fifth body type) ----
jni!(long vehicleControllerCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz) {
    handle_or_fail(vc::vehicle_controller_create(m::<WH>(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz)) as u64)
});
jni!(boolean vehicleControllerSetShape(long world, int id, int shape_type, double a, double b, double c, double d) {
    vc::vehicle_controller_set_shape(m::<WH>(world), u32_from_jint(id), sd(shape_type,a,b,c,d)).0 as jbyte
});
jni!(int vehicleControllerAddWheel(long world, int id, double ccx, double ccy, double ccz, double dx, double dy, double dz, double axx, double axy, double axz, double rest, double radius, double stiff, double comp, double damp, double slip, double travel, double maxf, double side) {
    vc::vehicle_controller_add_wheel(m::<WH>(world), u32_from_jint(id), v3(ccx,ccy,ccz), v3(dx,dy,dz), v3(axx,axy,axz), rest, radius, stiff, comp, damp, slip, travel, maxf, side) as jint
});
jni!(boolean vehicleControllerSetEngineForce(long world, int id, int wheel, double force) {
    vc::vehicle_controller_set_engine_force(m::<WH>(world), u32_from_jint(id), u32_from_jint(wheel), force).0 as jbyte
});
jni!(boolean vehicleControllerSetBrake(long world, int id, int wheel, double brake) {
    vc::vehicle_controller_set_brake(m::<WH>(world), u32_from_jint(id), u32_from_jint(wheel), brake).0 as jbyte
});
jni!(boolean vehicleControllerSetSteering(long world, int id, int wheel, double steering) {
    vc::vehicle_controller_set_steering(m::<WH>(world), u32_from_jint(id), u32_from_jint(wheel), steering).0 as jbyte
});
jni!(boolean vehicleControllerUpdate(long world, int id, double dt) {
    vc::vehicle_controller_update(m::<WH>(world), u32_from_jint(id), dt).0 as jbyte
});
jni!(boolean vehicleControllerGetTranslation(long world, int id, long out) {
    vc::vehicle_controller_get_translation(cp::<WH>(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean vehicleControllerGetVelocity(long world, int id, long out) {
    vc::vehicle_controller_get_velocity(cp::<WH>(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean vehicleControllerWheelOnGround(long world, int id, int wheel) {
    vc::vehicle_controller_wheel_on_ground(cp::<WH>(world), u32_from_jint(id), u32_from_jint(wheel)).0 as jbyte
});
jni!(boolean vehicleControllerWheelContactNormal(long world, int id, int wheel, long out) {
    vc::vehicle_controller_wheel_contact_normal(cp::<WH>(world), u32_from_jint(id), u32_from_jint(wheel), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean vehicleControllerDestroy(long world, int id) {
    vc::vehicle_controller_destroy(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});

// ---- PD/PID servo body (sixth body type) ----
jni!(long servoBodyCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double kp, double kd, double ki, int axes) {
    handle_or_fail(sv::servo_body_create(m::<WH>(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz), kp, kd, ki, axes as u8) as u64)
});
jni!(boolean servoBodySetTargetPosition(long world, int id, double x, double y, double z) {
    sv::servo_body_set_target_position(m::<WH>(world), u32_from_jint(id), v3(x,y,z)).0 as jbyte
});
jni!(boolean servoBodySetTargetRotation(long world, int id, double i, double j, double k, double w) {
    sv::servo_body_set_target_rotation(m::<WH>(world), u32_from_jint(id), qt(i,j,k,w)).0 as jbyte
});
jni!(boolean servoBodySetTargetVelocity(long world, int id, double x, double y, double z) {
    sv::servo_body_set_target_velocity(m::<WH>(world), u32_from_jint(id), v3(x,y,z)).0 as jbyte
});
jni!(boolean servoBodySetTargetAngularVelocity(long world, int id, double x, double y, double z) {
    sv::servo_body_set_target_angular_velocity(m::<WH>(world), u32_from_jint(id), v3(x,y,z)).0 as jbyte
});
jni!(boolean servoBodyUpdate(long world, int id, double dt) {
    sv::servo_body_update(m::<WH>(world), u32_from_jint(id), dt).0 as jbyte
});
jni!(boolean servoBodyGetTranslation(long world, int id, long out) {
    sv::servo_body_get_translation(cp::<WH>(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(boolean servoBodyGetVelocity(long world, int id, long out) {
    sv::servo_body_get_velocity(cp::<WH>(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});
jni!(long servoBodyGetRigidBodyHandle(long world, int id) {
    handle_or_fail(sv::servo_body_get_rigid_body_handle(cp::<WH>(world), u32_from_jint(id)) as u64)
});
jni!(boolean servoBodyDestroy(long world, int id) {
    sv::servo_body_destroy(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});

// ---- Fracture mesh bodies (fracturable composite rigid bodies) ----
// `fragments` is a `long` to an array of 96-byte FractureFragmentDesc entries
// (local_center@0, half_extents@24, initial_velocity@48, density@72,
// friction@80, restitution@88); `material` is a `long` to one 40-byte
// FractureMaterial buffer.
jni!(long fractureMeshBodyCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, long fragments, int fragment_count, long material, int connect_fragments) {
    let Some(material) = read_arg(p::<FractureMaterial>(material)) else { return -1 };
    handle_or_fail(fm::fracture_mesh_body_create(m::<WH>(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz),
        p::<FractureFragmentDesc>(fragments), fragment_count as u32,
        material, jb(connect_fragments)) as u64)
});
jni!(boolean fractureMeshBodyTrigger(long world, int id) {
    fm::fracture_mesh_body_trigger(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean fractureMeshBodySetTrigger(long world, int id, int mode, double threshold) {
    fm::fracture_mesh_body_set_trigger(m::<WH>(world), u32_from_jint(id), mode as u32, threshold).0 as jbyte
});
jni!(boolean fractureMeshBodySetTriggerStress(long world, int id, double threshold) {
    fm::fracture_mesh_body_set_trigger_stress(m::<WH>(world), u32_from_jint(id), threshold).0 as jbyte
});
jni!(boolean fractureMeshBodySetStress(long world, int id, double stress) {
    fm::fracture_mesh_body_set_stress(m::<WH>(world), u32_from_jint(id), stress).0 as jbyte
});
jni!(boolean fractureMeshBodyAddFatigueDamage(long world, int id, double damage) {
    fm::fracture_mesh_body_add_fatigue_damage(m::<WH>(world), u32_from_jint(id), damage).0 as jbyte
});
jni!(boolean fractureMeshBodyIsFractured(long world, int id) {
    fm::fracture_mesh_body_is_fractured(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean fractureMeshBodyRemove(long world, int id) {
    fm::fracture_mesh_body_remove(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});

// ---- Hair / fur systems ----
// `strands` is a `long` to an array of 96-byte HairStrandDesc entries
// (root_local@0, direction@24, segment_count@48, length@56, segment_radius@64,
// stiffness@72, damping@80, density@88).
jni!(long hairSystemCreate(long world, long attached_body, long strands, int strand_count) {
    handle_or_fail(hr::hair_system_create(m::<WH>(world), attached_body as RRaw,
        p::<hr::HairStrandDesc>(strands), strand_count as u32) as u64)
});
jni!(boolean hairSystemBuild(long world, int id) {
    hr::hair_system_build(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});
jni!(boolean hairSystemSetWind(long world, int id, double wx, double wy, double wz) {
    hr::hair_system_set_wind(m::<WH>(world), u32_from_jint(id), v3(wx,wy,wz)).0 as jbyte
});
jni!(boolean hairSystemSetGravityScale(long world, int id, double scale) {
    hr::hair_system_set_gravity_scale(m::<WH>(world), u32_from_jint(id), scale).0 as jbyte
});
jni!(int hairSystemStrandSoftBody(long world, int id, int strand_index) {
    hr::hair_system_strand_soft_body(m::<WH>(world), u32_from_jint(id), u32_from_jint(strand_index)) as jint
});
jni!(boolean hairSystemRemove(long world, int id) {
    hr::hair_system_remove(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});

// ---- Rope knot / weaving systems ----
// `control_points` is a `long` to an array of 24-byte Vec3 entries.
jni!(long ropeKnotCreate(long world, int pattern, int strand_count, long control_points, int control_point_count, double radius, double stiffness, double self_friction, double density) {
    handle_or_fail(rk::rope_knot_create(m::<WH>(world), pattern as u32, strand_count as u32,
        p::<Vec3>(control_points), control_point_count as u32,
        radius, stiffness, self_friction, density) as u64)
});
jni!(boolean ropeKnotBuild(long world, int id, double sx, double sy, double sz, double ex, double ey, double ez) {
    rk::rope_knot_build(m::<WH>(world), u32_from_jint(id), v3(sx,sy,sz), v3(ex,ey,ez)).0 as jbyte
});
jni!(boolean ropeKnotSetWind(long world, int id, double wx, double wy, double wz) {
    rk::rope_knot_set_wind(m::<WH>(world), u32_from_jint(id), v3(wx,wy,wz)).0 as jbyte
});
jni!(int ropeKnotStrandSoftBody(long world, int id, int strand_index) {
    rk::rope_knot_strand_soft_body(m::<WH>(world), u32_from_jint(id), u32_from_jint(strand_index)) as jint
});
jni!(boolean ropeKnotRemove(long world, int id) {
    rk::rope_knot_remove(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});

// ---- Tire model (Pacejka-style layer over the vehicle controller) ----
jni!(long tireModelCreate(long world, int vehicle_id, int wheel_count) {
    handle_or_fail(tm::tire_model_create(m::<WH>(world), u32_from_jint(vehicle_id), wheel_count as u32) as u64)
});
jni!(boolean tireModelSetParams(long world, int id, int wheel_index, double peak_mu_long, double peak_mu_lat, double peak_slip_ratio, double peak_slip_angle, double load_sensitivity, double ellipse_factor) {
    tm::tire_model_set_params(m::<WH>(world), u32_from_jint(id), u32_from_jint(wheel_index),
        peak_mu_long, peak_mu_lat, peak_slip_ratio, peak_slip_angle, load_sensitivity, ellipse_factor).0 as jbyte
});
jni!(boolean tireModelUpdate(long world, int id, double dt) {
    tm::tire_model_update(m::<WH>(world), u32_from_jint(id), dt).0 as jbyte
});
jni!(boolean tireModelGetForces(long world, int id, int wheel_index, long out_fx, long out_fy) {
    tm::tire_model_get_forces(m::<WH>(world), u32_from_jint(id), u32_from_jint(wheel_index),
        pm::<f64>(out_fx), pm::<f64>(out_fy)).0 as jbyte
});
jni!(boolean tireModelRemove(long world, int id) {
    tm::tire_model_remove(m::<WH>(world), u32_from_jint(id)).0 as jbyte
});

jni!(void worldClearEvents(long world) { ev::world_clear_events(m::<WH>(world)); });
jni!(int worldCollisionEventCount(long world) { ev::world_collision_event_count(cp::<WH>(world)) as jint });
jni!(long worldGetCollisionEvent(long world, int index, long out_event) {
    let event = ev::world_get_collision_event(cp::<WH>(world), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<CER>(out_event).as_mut() } { *out = event; }
    handle_or_fail(event.collider1 as u64)
});
jni!(int worldGetCollisionEvents(long world, long out_events, int capacity) {
    ev::world_get_collision_events(cp::<WH>(world), pm::<CER>(out_events), u32_from_jint(capacity)) as jint
});
jni!(int worldContactForceEventCount(long world) { ev::world_contact_force_event_count(cp::<WH>(world)) as jint });
jni!(long worldGetContactForceEvent(long world, int index, long out_event) {
    let event = ev::world_get_contact_force_event(cp::<WH>(world), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<ContactForceEventRecord>(out_event).as_mut() } { *out = event; }
    handle_or_fail(event.collider1 as u64)
});
jni!(int worldGetContactForceEvents(long world, long out_events, int capacity) {
    ev::world_get_contact_force_events(cp::<WH>(world), pm::<ContactForceEventRecord>(out_events), u32_from_jint(capacity)) as jint
});
jni!(void worldClearContactPairFilterCallback(long world) { ev::world_clear_contact_pair_filter_callback(m::<WH>(world)); });
jni!(void worldClearIntersectionPairFilterCallback(long world) { ev::world_clear_intersection_pair_filter_callback(m::<WH>(world)); });

// =========================================================================
// Force law API — Coulomb friction, air drag, external force, Newton gravity
// =========================================================================
jni!(boolean worldSetCoulombFrictionLaw(long world, double static_coefficient, double dynamic_coefficient, double velocity_threshold, int enabled) {
    ev::world_set_coulomb_friction_law(m::<WH>(world), CoulombFrictionLaw {
        static_coefficient, dynamic_coefficient, velocity_threshold, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearCoulombFrictionLaw(long world) { ev::world_clear_coulomb_friction_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetAirDragLaw(long world, double fluid_vx, double fluid_vy, double fluid_vz, double density, double viscosity, double char_len, double ref_area, double cd, double re_limit, int enabled) {
    ev::world_set_air_drag_law(m::<WH>(world), AirDragLaw {
        fluid_velocity: v3(fluid_vx, fluid_vy, fluid_vz), density, dynamic_viscosity: viscosity,
        characteristic_length: char_len, reference_area: ref_area, drag_coefficient: cd,
        reynolds_stokes_limit: re_limit, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearAirDragLaw(long world) { ev::world_clear_air_drag_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetExternalForceLaw(long world, double buoyancy_gravity_x, double buoyancy_gravity_y, double buoyancy_gravity_z, double fluid_density, double displaced_volume, int buoyancy_enabled, double charge, double electric_x, double electric_y, double electric_z, double magnetic_x, double magnetic_y, double magnetic_z, int em_enabled, double spring_x, double spring_y, double spring_z, double spring_stiffness, double spring_damping, int elastic_enabled, double gravity_source_x, double gravity_source_y, double gravity_source_z, double gravitational_parameter, int gravity_enabled, int enabled) {
    ev::world_set_external_force_law(m::<WH>(world), ExternalForceLaw {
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
jni!(boolean worldClearExternalForceLaw(long world) { ev::world_clear_external_force_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetNewtonGravityLaw(long world, double gravitational_constant, double min_distance, double max_distance, int enabled) {
    ev::world_set_newton_gravity_law(m::<WH>(world), NewtonGravityLaw {
        gravitational_constant, min_distance, max_distance, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearNewtonGravityLaw(long world) { ev::world_clear_newton_gravity_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — solar-wind pressure / dynamical friction / MOND gravity
// (PHYSICS_EXPANSION_PLAN C1: mirrors world_set_solar_wind_pressure_law &
// friends from mps-core events.rs.  See crates/mps-core/src/rapier/events.rs.)
// =========================================================================
jni!(boolean worldSetSolarWindPressureLaw(long world, double proton_density, double v_sw_mps, double wind_dir_x, double wind_dir_y, double wind_dir_z, double effective_area_m2, int enabled) {
    ev::world_set_solar_wind_pressure_law(m::<WH>(world), SolarWindPressureLaw {
        proton_density, v_sw_mps, wind_direction: v3(wind_dir_x, wind_dir_y, wind_dir_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearSolarWindPressureLaw(long world) { ev::world_clear_solar_wind_pressure_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetDynamicalFrictionLaw(long world, double background_density, double coulomb_log, int enabled) {
    ev::world_set_dynamical_friction_law(m::<WH>(world), DynamicalFrictionLaw {
        background_density_kg_m3: background_density, coulomb_log, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearDynamicalFrictionLaw(long world) { ev::world_clear_dynamical_friction_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });
jni!(boolean worldSetMonDGravityLaw(long world, double newtonian_a, double mond_a_zero, double direction_x, double direction_y, double direction_z, int enabled) {
    ev::world_set_mond_gravity_law(m::<WH>(world), MonDGravityLaw {
        newtonian_a, mond_a_zero, direction: v3(direction_x, direction_y, direction_z),
        enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearMonDGravityLaw(long world) { ev::world_clear_mond_gravity_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — Eddington-limited radiation pressure (PHYSICS_EXPANSION_PLAN C2)
// =========================================================================
jni!(boolean worldSetEddingtonRadiationPressureLaw(long world, double mass_kg, double opacity, double source_x, double source_y, double source_z, double effective_area_m2, int enabled) {
    ev::world_set_eddington_radiation_pressure_law(m::<WH>(world), EddingtonRadiationPressureLaw {
        mass_kg, opacity, source_position: v3(source_x, source_y, source_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearEddingtonRadiationPressureLaw(long world) { ev::world_clear_eddington_radiation_pressure_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — X-ray disc bolometric irradiation (PHYSICS_EXPANSION_PLAN C3)
// =========================================================================
jni!(boolean worldSetXrayIrradiationLaw(long world, double k_t_eff_kev, double r_in_km, double spectral_hardening, double source_x, double source_y, double source_z, double effective_area_m2, int enabled) {
    ev::world_set_xray_irradiation_law(m::<WH>(world), XrayIrradiationLaw {
        k_t_eff_kev, r_in_km, spectral_hardening, source_position: v3(source_x, source_y, source_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearXrayIrradiationLaw(long world) { ev::world_clear_xray_irradiation_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — Pulsar magnetic-dipole torque (PHYSICS_EXPANSION_PLAN C3)
// =========================================================================
jni!(boolean worldSetPulsarMagneticDipoleLaw(long world, double moment_of_inertia, double ns_radius_m, double period_ms, double period_derivative, double pulsar_x, double pulsar_y, double pulsar_z, double spin_x, double spin_y, double spin_z, double mu_x, double mu_y, double mu_z, int enabled) {
    ev::world_set_pulsar_magnetic_dipole_law(m::<WH>(world), PulsarMagneticDipoleLaw {
        moment_of_inertia, ns_radius_m, period_ms, period_derivative,
        pulsar_position: v3(pulsar_x, pulsar_y, pulsar_z),
        spin_axis: v3(spin_x, spin_y, spin_z),
        body_dipole_moment: v3(mu_x, mu_y, mu_z),
        enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearPulsarMagneticDipoleLaw(long world) { ev::world_clear_pulsar_magnetic_dipole_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Force law API — Jeans-escape drag (PHYSICS_EXPANSION_PLAN C4)
// =========================================================================
jni!(boolean worldSetJeansEscapeLaw(long world, double n_exo, double temperature, double escape_parameter, double mass_kg, double dir_x, double dir_y, double dir_z, double effective_area_m2, int enabled) {
    ev::world_set_jeans_escape_law(m::<WH>(world), JeansEscapeLaw {
        n_exo, temperature, escape_parameter, mass_kg,
        escape_direction: v3(dir_x, dir_y, dir_z),
        effective_area_m2, enabled: jb(enabled),
    }).0 as jbyte
});
jni!(boolean worldClearJeansEscapeLaw(long world) { ev::world_clear_jeans_escape_law(m::<WH>(world)); Bool::TRUE.0 as jbyte });

// =========================================================================
// Event ring buffer — lock-free dispatch
// =========================================================================
jni!(boolean worldInitCollisionEventRing(long world, int capacity) { ev::world_init_collision_event_ring(m::<WH>(world), u32_from_jint(capacity)).0 as jbyte });
jni!(boolean worldInitContactForceEventRing(long world, int capacity) { ev::world_init_contact_force_event_ring(m::<WH>(world), u32_from_jint(capacity)).0 as jbyte });
jni!(int worldDrainCollisionEventRing(long world, long out_events, int capacity) { ev::world_drain_collision_event_ring(cp::<WH>(world), pm::<CER>(out_events), u32_from_jint(capacity)) as jint });
jni!(int worldDrainContactForceEventRing(long world, long out_events, int capacity) { ev::world_drain_contact_force_event_ring(cp::<WH>(world), pm::<ContactForceEventRecord>(out_events), u32_from_jint(capacity)) as jint });
jni!(int worldCollisionEventRingLen(long world) { ev::world_collision_event_ring_len(cp::<WH>(world)) as jint });
jni!(int worldContactForceEventRingLen(long world) { ev::world_contact_force_event_ring_len(cp::<WH>(world)) as jint });
jni!(boolean worldSetEventDispatchMode(long world, int mode) { ev::world_set_event_dispatch_mode(m::<WH>(world), u32_from_jint(mode)).0 as jbyte });

// =========================================================================
// Aerodynamics — surface & voxel force applications
// =========================================================================
use mps_core::rapier::aerodynamics as aero_jni;
jni!(boolean aeroApplySurfaces(long world, long body, double wind_x, double wind_y, double wind_z, double density, long surfaces, int surface_count, int wake_up, long out_report) {
    aero_jni::aero_apply_surfaces(m::<WH>(world), body as RRaw, v3(wind_x, wind_y, wind_z), density,
        p::<AeroSurface>(surfaces), u32_from_jint(surface_count), jb(wake_up),
        pm::<AeroForceReport>(out_report)).0 as jbyte
});

// =========================================================================
// Fluid dynamics — AABB drag & buoyancy
// =========================================================================
use mps_core::rapier::fluid as fluid_jni;
jni!(boolean fluidApplyAabbForces(long world, long body, double center_x, double center_y, double center_z, double half_x, double half_y, double half_z, double density, double linear_drag, double quadratic_drag, double angular_drag, double flow_x, double flow_y, double flow_z, double gravity_x, double gravity_y, double gravity_z, double body_half_x, double body_half_y, double body_half_z, double body_volume, int wake_up, long out_report) {
    fluid_jni::fluid_apply_aabb_forces(m::<WH>(world), body as RRaw,
        FluidVolume { center: v3(center_x, center_y, center_z), half_extents: v3(half_x, half_y, half_z), density, linear_drag, quadratic_drag, angular_drag, flow_velocity: v3(flow_x, flow_y, flow_z), gravity: v3(gravity_x, gravity_y, gravity_z) },
        v3(body_half_x, body_half_y, body_half_z), body_volume, jb(wake_up),
        pm::<FluidForceReport>(out_report)).0 as jbyte
});

// =========================================================================
// Trajectory — projectile ballistics
// =========================================================================
use mps_core::rapier::trajectory as traj_jni;
jni!(boolean trajectoryApplyForcesToBody(long world, long body, double gravity_x, double gravity_y, double gravity_z, double flow_x, double flow_y, double flow_z, double mass, double ref_area, double density, double drag_coeff, double lift_coeff, double lift_x, double lift_y, double lift_z, int wake_up, long out_report) {
    traj_jni::trajectory_apply_forces_to_body(m::<WH>(world), body as RRaw,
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
        m::<WH>(world), body_a as RRaw, body_b as RRaw,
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
        m::<WH>(world), body_a as RRaw, body_b as RRaw,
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
    fr::fracture_miner_damage(p::<f64>(cycle_counts), p::<f64>(cycles_to_failure), count as u32, pm::<MinerDamageReport>(out_report)).0 as jbyte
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
        m::<WH>(world), source_body as RRaw, p::<FractureFragmentDesc>(fragments),
        fragment_count as u32, jb(connect_fragments), jb(remove_source),
        pm::<RRaw>(out_body_handles), pm::<JRaw>(out_joint_handles), capacity as u32,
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
jni!(boolean materialMechanicsMinersDamage(long ratios, int count, long out) { mm::material_mechanics_miners_damage(p::<f64>(ratios), count as u32, pm::<f64>(out)).0 as jbyte });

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
    ak::anvilkit_app_sync_to_world(m::<AKH>(app), m::<WH>(world)) as jint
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
    ak::anvilkit_app_apply_aero_surfaces(m::<AKH>(app), m::<WH>(world), entity_bits as u64, v3(wind_x, wind_y, wind_z), air_density, p::<AeroSurface>(surfaces), u32_from_jint(surface_count), jb(wake_up), pm::<AeroForceReport>(out_report)).0 as jbyte
});
#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyAeroVoxelGrid(long app, long world, long entity_bits, double wind_x, double wind_y, double wind_z, double air_density, long voxels, int size_x, int size_y, int size_z, double voxel_size, double origin_x, double origin_y, double origin_z, double drag_coefficient, double lift_coefficient, int wake_up, long out_report) {
    ak::anvilkit_app_apply_aero_voxel_grid(m::<AKH>(app), m::<WH>(world), entity_bits as u64, v3(wind_x, wind_y, wind_z), air_density, p::<u8>(voxels), u32_from_jint(size_x), u32_from_jint(size_y), u32_from_jint(size_z), voxel_size, v3(origin_x, origin_y, origin_z), drag_coefficient, lift_coefficient, jb(wake_up), pm::<AeroForceReport>(out_report)).0 as jbyte
});
#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppApplyFluidAabbForces(long app, long world, long entity_bits, double center_x, double center_y, double center_z, double half_x, double half_y, double half_z, double density, double linear_drag, double quadratic_drag, double angular_drag, double flow_x, double flow_y, double flow_z, double gravity_x, double gravity_y, double gravity_z, double body_half_x, double body_half_y, double body_half_z, double body_volume, int wake_up, long out_report) {
    ak::anvilkit_app_apply_fluid_aabb_forces(
        m::<AKH>(app),
        m::<WH>(world),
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
        m::<WH>(world),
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
    sf::space_apply_atmospheric_drag_to_body(m::<WH>(world), body as RRaw, v3(avx, avy, avz), density, drag_coefficient, area, mass, jb(wake_up), pm::<Vec3>(out_acceleration)).0 as jbyte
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
    br::bulk_body_snapshot_to_direct_buffer(cp::<WH>(world), out_address, capacity) as jint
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
    handle_or_fail(br::voxel_collider_from_direct_buffer(m::<WH>(world), voxel_address, size_x, size_y, size_z, voxel_size_x, voxel_size_y, voxel_size_z, origin_x, origin_y, origin_z, mode, dynamic_body != 0, small_voxel_limit, mesh_voxel_limit) as u64)
});

// =========================================================================
// Shared Arena — zero-JNI physics state read/write
// =========================================================================

jni!(boolean worldCreateSharedArena(long world, int max_bodies, int max_colliders, int max_events, int max_commands, long out_address, long out_size) {
    wo::world_create_shared_arena(m::<WH>(world), u32_from_jint(max_bodies), u32_from_jint(max_colliders), u32_from_jint(max_events), u32_from_jint(max_commands), pm::<u64>(out_address), pm::<u64>(out_size)).0 as jbyte
});
jni!(void worldDestroySharedArena(long world) { wo::world_destroy_shared_arena(m::<WH>(world)); });
jni!(long worldGetSharedArenaAddress(long world) { wo::world_get_shared_arena_address(cp::<WH>(world)) as jlong });
jni!(long worldGetSharedArenaSize(long world) { wo::world_get_shared_arena_size(cp::<WH>(world)) as jlong });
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
    sf::space_apply_j2_force_to_body(m::<WH>(world), body as RRaw, mu, equatorial_radius, j2, mass, jb(wake_up), pm::<Vec3>(out_acceleration)).0 as jbyte
});

jni!(boolean spaceApplySolarRadiationPressureToBody(long world, long body, double sun_x, double sun_y, double sun_z, double solar_flux, double reflectivity, double area, double mass, int wake_up, long out_acceleration) {
    sf::space_apply_solar_radiation_pressure_to_body(m::<WH>(world), body as RRaw, v3(sun_x, sun_y, sun_z), solar_flux, reflectivity, area, mass, jb(wake_up), pm::<Vec3>(out_acceleration)).0 as jbyte
});

jni!(boolean spaceApplyGravityGradientTorqueToBody(long world, long body, double ix, double iy, double iz, double mu, int wake_up, long out_torque) {
    sf::space_apply_gravity_gradient_torque_to_body(m::<WH>(world), body as RRaw, v3(ix, iy, iz), mu, jb(wake_up), pm::<Vec3>(out_torque)).0 as jbyte
});

// =========================================================================
// Cosmos — 太空刚体演算 (mps-cosmos)
//
// 与 `mps-core` 的 world 不同，`CosmosWorld` 是一个面向轨道演算的独立
// 物理 world：自行持有 `RigidBodySet`/`PhysicsPipeline`，仅复用
// `mps-formula` 的纯计算。这里把它的一组核心 `pub` API 包成 JNI export，
// 供 Java 端做太空场景演练。
//
// 句柄约定：
//   `long world`   —— `*mut CosmosWorld`
//   `long builder` —— `*mut RigidBodyBuilder`（由 `cosmosSatelliteBuilder` /
//                     `cosmosFixedBodyBuilder` 返回，**插入后所有权转移**
//                     给 `CosmosWorld`；不插入则调用方用
//                     `cosmosBuilderDestroy` 释放）
//   `long body`    —— `RigidBodyHandle` 的 `into_raw_parts()` 打包成的单个
//                     64 位（高 32 = index，低 32 = generation）。之所以不
//                     拆成两个 jint，是为了和 rapier 的 `RigidBodyHandleRaw`
//                     在 ABI 上对齐（后者也是单 u64）。
// =========================================================================
use mps_cosmos::gravity::CelestialSource;
use mps_cosmos::world::{
    CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult, StepSkipReason,
};
use mps_cosmos::{RigidBodyBuilder, RigidBodyHandle, Vector};

/// `RigidBodyHandle` ↔ `jlong` 打包。高 32 位存 index，低 32 位存
/// generation —— 与 `RigidBodyHandle::into_raw_parts()` 顺序一致。
///
/// **结果 +1**：`(idx = 0, generation = 0)` 是第一个刚体的合法句柄，打包成 0 会和
/// "失败"哨兵撞车（Java 侧写的是 `if (handle != 0)`），有效句柄会被当成失败丢掉。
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

/// 由 `CelestialBodyId`（整数 0..=9）拿 `&'static CelestialBody`；非法则
/// `None`。对应 `mps_formula::celestial_data::celestial_body_id_from_u32`。
fn celestial_by_id(id: jint) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
    let id = u32::try_from(id).ok()?;
    mps_formula::celestial_data::celestial_body_id_from_u32(id)
        .map(mps_formula::celestial_data::get_celestial_body)
}

/// 取裸指针指向的 `RigidBodyBuilder` 的可变引用（builder 链式 set 用）。
/// 0（null）则返回 `None`（与 catch_unwind 兜底一致，避免 panic）。
fn builder_mut(builder: jlong) -> Option<&'static mut RigidBodyBuilder> {
    if builder == 0 {
        return None;
    }
    unsafe { (builder as *mut RigidBodyBuilder).as_mut() }
}

// 构造一个动态刚体 builder（质量 kg、初始位置/速度）。返回 `*mut` 指针
// 给 Java；后续交给 `cosmosInsertBody` 插入。
jni_space!(long cosmosSatelliteBuilder(double mass, double px, double py, double pz, double vx, double vy, double vz, double radius) {
    ptr_or_fail(Box::into_raw(Box::new(
        mps_cosmos::bodies::satellite_builder(mass, Vector::new(px, py, pz), Vector::new(vx, vy, vz), radius)
    )))
});
// 构造固定（静态）刚体 builder —— 适合做 n-body 引力源中心本体。
jni_space!(long cosmosFixedBodyBuilder(double px, double py, double pz) {
    ptr_or_fail(Box::into_raw(Box::new(
        mps_cosmos::bodies::fixed_body_builder(Vector::new(px, py, pz))
    )))
});
// 链式设惯量/阻尼等常见 builder 属性后再交给 `cosmosInsertBody`。这里
// 暴露线性/角阻尼、平移锁定、`gravity_scale` 几个最常用的。
jni_space!(void cosmosBuilderSetLinearDamping(long builder, double value) {
    if let Some(b) = builder_mut(builder) { b.linear_damping = value; }
});
jni_space!(void cosmosBuilderSetAngularDamping(long builder, double value) {
    if let Some(b) = builder_mut(builder) { b.angular_damping = value; }
});
jni_space!(void cosmosBuilderSetGravityScale(long builder, double value) {
    if let Some(b) = builder_mut(builder) { b.gravity_scale = value; }
});
// **激活**平移锁定（动态刚体不再平动，仅可转动）。
// `RigidBodyBuilder::lock_translations` 是消费 self 的链式 API，所以这里在
// **原地**改写：`ptr::read` 取出值、变换、再 `ptr::write` 写回同一块内存，
// 等价于链尾 `.lock_translations()`，而调用方手里的地址始终有效。
//
// 旧写法是 `Box::from_raw` → 变换 → `Box::into_raw(Box::new(..))` 并把新地址
// 丢进 `let _ =`：旧分配被释放、Java 侧的 `long` 变成悬垂指针——后续任何
// `cosmosBuilderSet*` 都是 use-after-free，`cosmosWorldInsertBody` 是对野指针
// `Box::from_raw`（分配器复用同一地址时还会"看起来正常"），
// `cosmosBuilderDestroy` 则是 double free。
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
// 显式释放一个**未插入**的 builder。插入 `cosmosInsertBody` 后所有权已
// 转移，**不要**再调本函数（会 double-free）。
jni_space!(void cosmosBuilderDestroy(long builder) {
    if builder != 0 { drop(unsafe { Box::from_raw(builder as *mut RigidBodyBuilder) }); }
});

// 创建一个 `CosmosWorld`。
//
// 参数：
// - `dt`：积分步长（秒），合法范围 `0 < dt ≤ 30`；
// - `solver_iterations`、`ccd_substeps`：rapier 求解器参数；
// - `orbit_integration`：0 = `RapierForce`（默认），1 = `Verlet`，
//   2 = `Yoshida4`，3 = `Yoshida4Kahan`，4 = `ForestRuth8`，5 = `ForestRuth8Kahan`；
// - `verlet_substeps`：Verlet 路径的内部子步数（≥1，仅 `Verlet` 模式生效）；
// - `n_body_softening_sq`：n-body 互引力软化平方项（m²），0 表示无软化。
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

// 设太阳位置（光压方向参考）。
jni_space!(void cosmosWorldSetSunPosition(long world, double x, double y, double z) {
    if let Some(w) = unsafe { (world as *mut CosmosWorld).as_mut() } {
        w.set_sun_position(Vector::new(x, y, z));
    }
});

// 设 n-body 中心天体（按整数 id：0=Sun,1=Mercury,2=Venus,3=Earth,4=Moon,
// 5=Mars,6=Jupiter,7=Saturn,8=Uranus,9=Neptune）。`id < 0` 清除中心天体。
jni_space!(boolean cosmosWorldSetCentralBody(long world, int id) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return Bool::FALSE.0 as jbyte; };
    let body = if id < 0 { None } else { celestial_by_id(id) };
    w.set_central_body(body);
    Bool::TRUE.0 as jbyte
});

// 注册一个天体引力源。`celestial_id` 见 `cosmosWorldSetCentralBody`；
// `max_sh_degree` 限制球谐展开最高阶（受 `body.max_degree` 上限约束）。
// 返回注册到世界中的源索引（≥0 成功；-1 参数错）。
jni_space!(int cosmosWorldAddCelestial(long world, int celestial_id, int max_sh_degree) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return -1; };
    let Some(body) = celestial_by_id(celestial_id) else { return -1; };
    let src = CelestialSource::new(body, u32_from_jint(max_sh_degree));
    w.add_celestial(src) as jint
});

// 把已插入的刚体登记为 n-body 互引力质点源（给定质量 kg）。
jni_space!(boolean cosmosWorldAddNBody(long world, long body, double mass) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return Bool::FALSE.0 as jbyte; };
    w.add_n_body(unpack_handle(body), mass);
    Bool::TRUE.0 as jbyte
});

// 一步到位：插入 builder 并把其质量登记为 n-body 源。builder 所有权转移
// （插入后不可再 `cosmosBuilderDestroy`）。返回打包的 body 句柄（0 = 失败）。
jni_space!(long cosmosWorldInsertBodyAsGravitySource(long world, long builder, double mass) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return -1; };
    if builder == 0 { return -1; }
    let b = *unsafe { Box::from_raw(builder as *mut RigidBodyBuilder) };
    handle_or_fail(pack_handle(w.insert_body_as_gravity_source(b, mass)) as u64)
});

// 插入 builder，返回打包的 body 句柄（0 = 失败）。builder 所有权转移。
jni_space!(long cosmosWorldInsertBody(long world, long builder) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return -1; };
    if builder == 0 { return -1; }
    let b = *unsafe { Box::from_raw(builder as *mut RigidBodyBuilder) };
    handle_or_fail(pack_handle(w.insert_body(b)) as u64)
});

// 设置某刚体的环境扰动配置（大气阻力 + 太阳光压 + 太阳风动压 +
// Chandrasekhar 动力学摩擦 —— 本次扩 11 参数是新接口 moonshoot4：太阳风与
// 动摩擦签名向后兼容 由 ..Default::default() 保证 zero 即关闭）。
// 旧 Kotlin 端用 9-arg `cosmosWorldSetPerturbation(legacy)`，新加扩展参数走
// `cosmosWorldSetPerturbationExt` 可控开启太阳风/动摩擦等 扩展。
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

// 扩展版：开启所有 4 类环境扰动力（呼 参见 cosmos_world_set_perturbation。
// 旧版仅大气阻力和光压；此为后加的太阳风动压与 Chandrasekhar 动力学摩擦）。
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

// 推进一步，返回一个 `int` 编码的 `StepResult`：
// - `>0`：`Stepped(n)` —— 实际推进的秒数 ×1000（即 n_millisec）；
// - `-1`：`Substepped`（拆子步完成；具体子步数/子步 dt 不便塞进单 int，
//   如需细节用 `cosmosWorldStepDetailed`）；
// - `-2`：`Skipped(NonFinite)`（dt 为 NaN/Inf）；
// - `-3`：`Skipped(NonPositive)`（dt ≤ 0）；
// - `-4`：`Skipped(TooLarge)`（dt 超过 30s 硬上限）。
//
// 这个"压成单 int"的设计是为了让 Java 端的常见 `if (r > 0)` 判断简单。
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

// `step_n`：循环 `n` 次推进 `dt`，任一步非法整批拒。
// 返回 0 = 成功；1 = NonFinite；2 = NonPositive；3 = TooLarge。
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

// 取刚体当前位置（3×f64）。`out_translation` 指向 24 字节 native 缓冲。
// 返回 1 = 写出；0 = 句柄无效或 world 为 null。
jni_space!(int cosmosBodyTranslationOut(long world, long body, long out_translation) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return 0; };
    let Some(p) = w.body_translation(unpack_handle(body)) else { return -1; };
    if let Some(out) = unsafe { pm::<Vec3>(out_translation).as_mut() } {
        out.x = p.x; out.y = p.y; out.z = p.z;
    }
    1
});

// 取刚体当前线速度（3×f64）。返回 1 = 写出；0 = 失败。
jni_space!(int cosmosBodyLinvelOut(long world, long body, long out_linvel) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return 0; };
    let Some(v) = w.body_linvel(unpack_handle(body)) else { return -1; };
    if let Some(out) = unsafe { pm::<Vec3>(out_linvel).as_mut() } {
        out.x = v.x; out.y = v.y; out.z = v.z;
    }
    1
});

// cosmos 浮动原点：手动重定位。以 (px,py,pz) 为新原点，全体刚体与引力源
// 同平移；`out_offset` 收到 `-(px,py,pz)`。返回 1 = 已执行。
// 与 core 的 `worldAutoRecenter` 不同，cosmos 的世界只有刚体 + 天体源，
// 所以这里可以无条件平移（没有软体/流体/颗粒要一起搬）。
jni_space!(int cosmosWorldRecenter(long world, double px, double py, double pz, long out_offset) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return 0; };
    let offset = w.recenter(Vector::new(px, py, pz));
    if let Some(out) = unsafe { pm::<Vec3>(out_offset).as_mut() } {
        out.x = offset.x; out.y = offset.y; out.z = offset.z;
    }
    1
});

// cosmos 浮动原点：自动重定位。仅当 pivot 刚体离原点超过 `threshold` 米才执行。
// 返回 1 = 已执行（`out_offset` 有效）；0 = 未执行（`out_offset` 不动）。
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

// 取刚体质量（kg）。`NaN` 表示句柄无效。
jni_space!(double cosmosBodyMass(long world, long body) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return f64::NAN; };
    w.body_mass(unpack_handle(body)).unwrap_or(f64::NAN)
});

// 当前动态刚体数量。
jni_space!(int cosmosWorldDynamicBodyCount(long world) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return 0; };
    w.dynamic_body_count() as jint
});

// 动态刚体数量（用于 sizing cosmosWorldDynamicBodySnapshot：先拿到 N
// 再在 Java 端分配 `long[N]` 与 `double[N * 7]` 直接 buffer）。与 mps-core
// `worldDynamicBodySnapshotCount` ABI 平行（见 性能分析.MD §11.1/§12.1，
// M1 + L1 落地基线）。
jni_space!(int cosmosWorldDynamicBodySnapshotCount(long world) {
    let w = unsafe { (world as *const CosmosWorld).as_ref() };
    let Some(w) = w else { return 0; };
    w.dynamic_body_count() as jint
});

// 批量快照动态刚体 handle + pose（7 f64/body：pos3 + quat4）。详见
// mps-cosmos `cosmos_world_dynamic_body_snapshot` 文档。
//
// **签名平行 mps-core `worldDynamicBodySnapshot`**：`long world, long
// out_handles, long out_values, int capacity` —— `out_handles` / `out_values`
// 是 Java 端用 `Unsafe.allocateMemory` / `ByteBuffer.allocateDirect` 分配的
// **native 直接内存指针**（不是 jbyteArray / jdoubleArray）。这样：
//   - 0 JNI env 拷贝，1 次连续 native memcpy；
//   - 0 Java heap 短命对象，0 minor GC 压力（性能分析.MD §11.2 / M2 的诉求
//     在此形态下自动满足）；
//   - Java 端可映射到 `MappedByteBuffer` 或 `MemorySegment` (Java 22+ FFM
//     路径)，与 mps-core 路径用同一份代码模板。
//
// Java 端推荐用法（替代 N 次 cosmosBodyTranslationOut 往返）：
//   int n = cosmosWorldDynamicBodySnapshotCount(world);
//   long handlesPtr = Unsafe.allocateMemory(n * 8L);
//   long valuesPtr  = Unsafe.allocateMemory(n * 7L * 8);
//   int written = cosmosWorldDynamicBodySnapshot(world, handlesPtr, valuesPtr, n);
//   // values[i*7..i*7+3] = pos, values[i*7+3..i*7+7] = quat(i,j,k,w)
//
// 容量非法 / world null 时返回 0；失败原因由 abiLastErrorCode() 报告。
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
// Cosmos Radio — 星际无线电传播（挂接在 CosmosWorld 上）
//
// 反射天体位置由 cosmos world 自身刚体提供（f64，无 Java 拷贝）；收发器
// 状态与信号由 Java 经 native 内存缓冲批量提交；传播结果批量回读。
// 每个 `cosmosWorldStep` 尾部自动推进一轮无线电。
// =========================================================================

// 启用无线电子世界（幂等）。
jni_space!(boolean cosmosWorldEnableRadio(long world) {
    mps_cosmos::ffi::cosmos_world_enable_radio(world as isize as *mut CosmosWorld) as jbyte
});

// 查询是否已启用。
jni_space!(boolean cosmosWorldRadioEnabled(long world) {
    mps_cosmos::ffi::cosmos_world_radio_enabled(world as isize as *const CosmosWorld) as jbyte
});

// 设置无线电波速（m/s）。Java 建完 cosmos 世界后调一次。
jni_space!(boolean cosmosWorldRadioSetWaveSpeed(long world, double speed) {
    mps_cosmos::ffi::cosmos_world_radio_set_wave_speed(world as isize as *mut CosmosWorld, speed) as jbyte
});

// 读回当前无线电波速（m/s）。
jni_space!(double cosmosWorldRadioWaveSpeed(long world) {
    mps_cosmos::ffi::cosmos_world_radio_wave_speed(world as isize as *const CosmosWorld)
});

// 注册反射天体（行星/恒星）：`body` 为打包刚体句柄，`radius` 米。
jni_space!(boolean cosmosWorldRadioAddReflector(long world, long body, double radius) {
    mps_cosmos::ffi::cosmos_world_radio_add_reflector(
        world as isize as *mut CosmosWorld,
        body as u64,
        radius,
    ) as jbyte
});

// 移除反射天体。
jni_space!(void cosmosWorldRadioRemoveReflector(long world, long body) {
    mps_cosmos::ffi::cosmos_world_radio_remove_reflector(
        world as isize as *mut CosmosWorld,
        body as u64,
    );
});

// 注销单个收发器节点。`nodeId` 是数值 id（不是位型编码）——与
// `cosmosWorldRadioSubmitNodes` 里 `id` 槽的写法一致。
// C ABI 是 `void`，Java 侧声明为 `boolean`，这里恒返回 1 表示"已处理"。
jni_space!(boolean cosmosWorldRadioRemoveNode(long world, long nodeId) {
    mps_cosmos::ffi::cosmos_world_radio_unregister_node(
        world as isize as *mut CosmosWorld,
        nodeId as f64,
    );
    1
});

// 批量提交收发器节点：`values` 指向 `count * 18` 个 f64（native 直接内存）。
// 每节点布局（f64 顺序）：
// `id, px,py,pz, vx,vy,vz, dx,dy,dz, frequency, power, sensitivity,
// rx_gain, tx_gain, beam_angle, owner_body, rx_beam_angle`
// id/owner_body 以 `f64::from_bits(u64)` 编码（Java 用 `Double.longBitsToDouble`）。
// 整表覆盖语义：传入的节点集合即本帧全部在线收发器。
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

// 批量提交活跃信号：`values` 指向 `count * 16` 个 f64（native 直接内存）。
// 每信号布局：
// `id, birth_ms, ox,oy,oz, ovx,ovy,ovz, odx,ody,odz,
// frequency, energy, tx_gain, beam_angle, owner_body`
// id/owner_body 用 `f64::from_bits(u64)` 编码。波是外面直接建好的，没有"发射端"。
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

// 取走本轮传播结果：`out` 指向 `capacity * 4` 个 f64，返回实际条数。
jni_space!(int cosmosWorldRadioTakeResults(long world, long out, int capacity) {
    mps_cosmos::ffi::cosmos_world_radio_take_results(
        world as isize as *mut CosmosWorld,
        out as isize as *mut f64,
        u32_from_jint(capacity),
    ) as jint
});

// 显式推进一轮无线电传播（在天体 step 之后调用）。
jni_space!(boolean cosmosWorldRadioStep(long world) {
    mps_cosmos::ffi::cosmos_world_radio_step(world as isize as *mut CosmosWorld) as jbyte
});

// =========================================================================
// Cosmos 参考系图 / 帧作用域（ / ）
//
// 多尺度共存：每个体住在一个参考系里，权威坐标是**帧内小坐标**；
// `translation` 只是根帧缓存视图。帧 id 是 `u32`（1 起，0 = 失败）。
// 状态码见 `mps_cosmos::ffi` 的 `COSMOS_FRAME_*`（0 = 成功）。
// =========================================================================

// 新建根帧，返回帧 id（>= 1；0 = 失败）。
jni_space!(int cosmosFrameAddRoot(long world) {
    mps_cosmos::ffi::cosmos_frame_add_root(world as isize as *mut CosmosWorld) as jint
});

// 在 parent 下建子帧，原点相对父帧偏移 (dx,dy,dz) 米；返回子帧 id。
jni_space!(int cosmosFrameAddChild(long world, int parent, double dx, double dy, double dz) {
    mps_cosmos::ffi::cosmos_frame_add_child(
        world as isize as *mut CosmosWorld, parent as u32, dx, dy, dz,
    ) as jint
});

// 在 parent 下建**转动**帧（行星固连系）：角速度 (wx,wy,wz) rad/s。
// 住进这种帧的体拿到科氏 + 离心。
jni_space!(int cosmosFrameAddChildSpinning(long world, int parent, double dx, double dy, double dz,
        double wx, double wy, double wz) {
    mps_cosmos::ffi::cosmos_frame_add_child_spinning(
        world as isize as *mut CosmosWorld, parent as u32, dx, dy, dz, wx, wy, wz,
    ) as jint
});

// 设置帧角速度（0 = 停转）。返回 0 = 成功，否则 COSMOS_FRAME_* 码。
jni_space!(int cosmosFrameSetAngularVelocity(long world, int frame, double wx, double wy, double wz) {
    mps_cosmos::ffi::cosmos_frame_set_angular_velocity(
        world as isize as *mut CosmosWorld, frame as u32, wx, wy, wz,
    ) as jint
});

// 设置帧相对父帧的姿态（四元数 qi,qj,qk,qw）。
jni_space!(int cosmosFrameSetRotation(long world, int frame, double qi, double qj, double qk, double qw) {
    mps_cosmos::ffi::cosmos_frame_set_rotation(
        world as isize as *mut CosmosWorld, frame as u32, qi, qj, qk, qw,
    ) as jint
});

// 读帧角速度（3×f64）。返回 1 = 写出，0 = 帧不存在。
jni_space!(int cosmosFrameAngularVelocityOut(long world, int frame, long out_xyz) {
    mps_cosmos::ffi::cosmos_frame_angular_velocity_out(
        world as isize as *const CosmosWorld, frame as u32, pm::<f64>(out_xyz),
    ) as jint
});

// ── 标准层级──────────────────────────────────────────────
// 宇宙 0 → 星系 1 → 星域 2 → 多星标定点 3 → 恒星 4 → 行星 5 → 卫星 6。
// 按层级建子帧；子层级没有严格更深时返回 COSMOS_FRAME_LEVEL_OUT_OF_ORDER。
jni_space!(int cosmosFrameAddChildLeveled(long world, int parent,
        double dx, double dy, double dz, int level) {
    mps_cosmos::ffi::cosmos_frame_add_child_leveled(
        world as isize as *mut CosmosWorld, parent as u32, dx, dy, dz, level as u32,
    ) as jint
});

// 多恒星标定点：把 frame 的原点设成若干质量点的质量加权质心。
// members 是扁平 [x,y,z,mass, ...]（4 个 f64 一组），坐标在父帧里表达。
jni_space!(int cosmosFrameSetBarycenter(long world, int frame, long members, int member_count) {
    mps_cosmos::ffi::cosmos_frame_set_barycenter(
        world as isize as *mut CosmosWorld, frame as u32,
        pm::<f64>(members), member_count as u32,
    ) as jint
});

// 读帧声明的层级序号；未声明 -1、帧不存在 -2。
jni_space!(int cosmosFrameLevel(long world, int frame) {
    mps_cosmos::ffi::cosmos_frame_level(world as isize as *const CosmosWorld, frame as u32) as jint
});

// 帧的**可读名字**（星系名/星域名/…）。它不进任何计算，只服务诊断与存档
// （ §7）；Java 侧直接用 `String`，不用手搓 UTF-8 字节数组。
jni_e_c!(int cosmosFrameSetName(env _env, class _class, long world, int frame, String name) {
    // Java `null` = 清除名字，与 C 侧的 `NULL` / 长度 0 同义。**不能**把「null」与
    // 「转换失败」混成一条：前者是合法意图，后者要报错，否则畸形输入会静默清名。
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

// 读帧名：两段式（先问长度再取）在 Java 侧被藏起来，直接给 `String`。
// 没有名字或帧不存在 → `null`（Java 的 null 能自然表达「没有」）。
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

// 彗星捕获 / 逃逸：把带帧体跨帧重挂（位置走 NCA、速度换基）。
// 返回 0 = 成功，其余为 COSMOS_FRAME_* 码（失败不改任何状态）。
jni_space!(int cosmosBodyReparentFrame(long world, long body, int new_frame) {
    mps_cosmos::ffi::cosmos_body_reparent_frame(
        world as isize as *mut CosmosWorld, body as u64, new_frame as u32,
    ) as jint
});

// ── 星域 i64/i128 均匀格点────────────────────────────────
// 索引是 `i128`，ABI/JNI 一律走 **48 字节**（3 分量 × 16 字节大端补码）：
// Java 侧 `new BigInteger(byte[16])` 直接就能读，不需要任何自定义解码。
jni_e_c!(int cosmosFrameAddSector(env _env, class _class, long world, int galaxy, int edge_exp,
        byte_array index_bytes) {
    let Some(bytes) = jbytearray_to_array(&_env, index_bytes) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_frame_add_sector(
        world as isize as *mut CosmosWorld, galaxy as u32, edge_exp as u32, bytes.as_ptr(),
    ) as jint
});

// 读星域索引（写 48 字节到 out_index_bytes 对应的 byte[]）+ 边长指数。
// 返回 1 = 是星域帧，0 = 不是。`out_edge_exp` 是写 `u32` 的 8 字节缓冲。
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

// 星系坐标 → 星域索引（写 48 字节）。返回 1 = 查到，0 = 无划分/非法坐标/越界。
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

// 星域索引的精确半径（2^52），写 16 字节大端补码。
jni_e_c!(int cosmosSectorMaxIndexOut(env _env, class _class, byte_array out_index_bytes) {
    let mut buf = [0u8; mps_cosmos::sector::SECTOR_COMPONENT_BYTES];
    let rc = mps_cosmos::ffi::cosmos_sector_max_index_out(buf.as_mut_ptr());
    if rc == 1 {
        let _ = jbytearray_set(&_env, out_index_bytes, &buf);
    }
    rc as jint
});

// 每个索引分量的字节数（16）与完整索引的字节数（48）。
jni_space!(int cosmosSectorComponentBytes() {
    mps_cosmos::ffi::cosmos_sector_component_bytes() as jint
});
jni_space!(int cosmosSectorIndexBytes() {
    mps_cosmos::ffi::cosmos_sector_index_bytes() as jint
});

// ── 宇宙域：BigInt 格点 + 生命周期──────────────────────
// 索引是 `num_bigint::BigInt`（无界），跨语言走 **96 字节**（3 × 32 字节大端
// 补码）。Java 侧 `new BigInteger(byte[32])` 直接读。
jni_e_c!(int cosmosFrameAddDomain(env _env, class _class, long world, int universe,
        int edge_exp, byte_array index_bytes) {
    let Some(bytes) = jbytearray_to_array(&_env, index_bytes) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_frame_add_domain(
        world as isize as *mut CosmosWorld, universe as u32, edge_exp as u32, bytes.as_ptr(),
    ) as jint
});

// 读宇宙域索引（写 96 字节）+ 边长指数。返回 1 = 是域帧。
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

// 世界坐标 → 宇宙域索引（写 96 字节）。返回 1 = 查到。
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

// 生命周期：登记 / 卸载 / 加载 / 查询。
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

// 文件存档（ §7）：path 是**绝对文件路径**（UTF-8 字节串）。
// 相对路径会被拒（1013）：相对路径随宿主工作目录漂移，同一个域两次卸载可能
// 落到不同文件。目录不存在会自动创建，写入是原子的。
jni_e_c!(int cosmosDomainArchive(env _env, class _class, long world, int frame, byte_array path) {
    let Some(bytes) = jbytearray_to_array(&_env, path) else {
        return -1;
    };
    mps_cosmos::ffi::cosmos_domain_archive(
        world as isize as *mut CosmosWorld, frame as u32, bytes.as_ptr(), bytes.len() as u32,
    ) as jint
});
// 世界级快照：存盘/冷启动。path 是**绝对路径**（UTF-8 字节串）。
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

// 宇宙时间戳：整个世界共同的仿真时间轴。
jni_space!(long cosmosWorldTime(long world) {
    mps_cosmos::ffi::cosmos_world_time(world as isize as *const CosmosWorld)
});
jni_space!(int cosmosWorldSetTime(long world, long micros) {
    mps_cosmos::ffi::cosmos_world_set_time(world as isize as *mut CosmosWorld, micros) as jint
});

// 预置天体目录：邻近恒星与系外行星。
//
// 四个入口返回**建/注册了几个**；失败返回 `ERR_*`（>= 100 的错误码不会与计数混淆，
// 计数最多是星表长度 30 / 行星数 11）。`cosmosWorldBuildNearbyStars` 的 `galaxy`
// 传 0 表示「没有，自己建一条银河系骨架」。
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
// 按名字查帧（返回帧号，0 = 没找到）。名字用 byte[] 传，与既有字符串入口一致。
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
// 天体引力源在**根帧**里的位置写进 `out`（3 个 double，xyz）。返回 0 = 成功。
jni_e_c!(int cosmosWorldCelestialRootPosition(env _env, class _class, long world, int index,
        double_array out) {
    // 栈上 3 个 f64，避免依赖 Java 数组的直接地址。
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

// 读档 + 补算到世界现在。out_steps / out_gap 是可选的输出缓冲（传 0 即不写）。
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

// 把刚体登记到 frame 下，帧内坐标由调用方直接给（多尺度场景的正确入口）。
jni_space!(int cosmosBodyAssignFrameLocal(long world, long body, int frame, double lx, double ly, double lz) {
    mps_cosmos::ffi::cosmos_body_assign_frame_local(
        world as isize as *mut CosmosWorld, body as u64, frame as u32, lx, ly, lz,
    ) as jint
});

// 取消刚体的帧作用域。返回 1 = 取消了，0 = 本来就没有。
jni_space!(int cosmosBodyDetachFrame(long world, long body) {
    mps_cosmos::ffi::cosmos_body_detach_frame(world as isize as *mut CosmosWorld, body as u64) as jint
});

// 取刚体的帧内位置（3×f64）。返回 1 = 帧内坐标，0 = 根帧坐标（体不带帧）。
jni_space!(int cosmosBodyFrameLocalOut(long world, long body, long out_xyz) {
    mps_cosmos::ffi::cosmos_body_frame_local_out(
        world as isize as *const CosmosWorld, body as u64, pm::<f64>(out_xyz),
    ) as jint
});

// 刚体所属帧 id（1 起）；不带帧返回 0。
jni_space!(int cosmosBodyFrameId(long world, long body) {
    mps_cosmos::ffi::cosmos_body_frame_id(world as isize as *const CosmosWorld, body as u64) as jint
});

// 带帧刚体数。
jni_space!(int cosmosWorldFramedBodyCount(long world) {
    mps_cosmos::ffi::cosmos_world_framed_body_count(world as isize as *const CosmosWorld) as jint
});

// 帧数（含根帧）。
jni_space!(int cosmosWorldFrameCount(long world) {
    mps_cosmos::ffi::cosmos_world_frame_count(world as isize as *const CosmosWorld) as jint
});

// 两体位移（在最近公共祖先里算）。返回 0 = 成功，其余为 COSMOS_FRAME_* 码。
jni_space!(int cosmosSeparationBetweenBodies(long world, long a, long b, long out_xyz) {
    mps_cosmos::ffi::cosmos_separation_between_bodies(
        world as isize as *const CosmosWorld, a as u64, b as u64, pm::<f64>(out_xyz),
    ) as jint
});

// ── 帧状态导出 / 回放（ / ）───────────────────────────
// 一个 scope 条目占几槽（12）、一个 attach 条目占几槽（8）。
jni_space!(int cosmosFrameScopeSlots() {
    mps_cosmos::ffi::cosmos_frame_scope_slots() as jint
});
jni_space!(int cosmosFrameAttachSlots() {
    mps_cosmos::ffi::cosmos_frame_attach_slots() as jint
});

// 导出帧状态成 v3 录制的两段槽。容量查询：out 传 0 → 返回
// (scope 条目数 << 16 | attach 条目数)。也可以只导出其中一段（另一段传 0）。
jni_space!(int cosmosWorldExportFrameSlots(long world, long out_scopes, int out_scope_items,
        long out_attaches, int out_attach_items) {
    mps_cosmos::ffi::cosmos_world_export_frame_slots(
        world as isize as *const CosmosWorld,
        pm::<f64>(out_scopes), out_scope_items as u32,
        pm::<f64>(out_attaches), out_attach_items as u32,
    ) as jint
});

// 一个宇宙域条目占多少 f64 槽（ §7 的 v5 段）。
jni_space!(int cosmosFrameDomainSlots() {
    mps_cosmos::ffi::cosmos_frame_domain_slots() as jint
});

// 导出帧作用域的**宇宙域段**（v5）。out 传 0 → 只查询，返回条目数。
// 不导出这一段就等于录出来的帧丢掉域归属——动力学仍逐位一致，所以不会变红。
jni_space!(int cosmosWorldExportFrameDomains(long world, long out_domains, int out_items) {
    mps_cosmos::ffi::cosmos_world_export_frame_domains(
        world as isize as *const CosmosWorld,
        pm::<f64>(out_domains), out_items as u32,
    ) as jint
});

// 从两段槽恢复帧作用域（读档继续跑）。返回 0 = 成功。
// 语义是「设成录制值」：已存在帧被覆盖（含姿态/角速度），缺失的按拓扑补建。
// 从裸域段恢复帧的宇宙域归属（v5 快捷路径的补丁， §7）。
// 不调它不会报错——回放出来的世界只是丢掉域归属，动力学仍逐位一致。
// **完整路径**：把一整段录制 blob 解码并应用（含域段与跨帧重挂）。
// 这是唯一一次拿到全部信息的入口——裸槽路径要拼三次调用才能等价。
jni_space!(int cosmosWorldRestoreRecording(long world, long blob, int items) {
    mps_cosmos::ffi::cosmos_world_restore_recording(
        world as isize as *mut CosmosWorld,
        pm::<f64>(blob), items as u32,
    ) as jint
});

// 一段录制 blob 里的帧数（0 = 太短/损坏）。配合 cosmosWorldRestoreRecording。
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
// 与 mps-core 的 `world*SharedArena` 平行：把 cosmos world 的共享内存 arena
// 暴露给 Java，供其用 native-order `ByteBuffer` 做命令环写入 + body 槽零拷贝
// 回读。底层调用 `mps_cosmos::ffi::cosmos_world_*`（与 `crates/mps-cosmos/
// include/cosmos.h` 的 C ABI 一致）。布局契约见 `mps_cosmos::arena` 的常量
// （HEADER_SIZE / BODY_SLOT_STRIDE / CMD_SLOT_STRIDE / OFF_*）。
//
// 句柄约定同 cosmos world：`long world` = `*mut CosmosWorld`（由
// `cosmosWorldCreate` 返回）。`out_address` / `out_size` 是 Java 端用
// `Unsafe.allocateMemory` 或 `ByteBuffer.allocateDirect` 分配的 8 字节 native
// 指针，写入 arena 基地址 / 总字节大小。
// =========================================================================

// 创建共享 arena。`out_address` / `out_size` 传 0（null）可跳过对应输出。
// 返回 1 = 建成了；0 = 已存在 / 容量非法 / world 为 null（原因见
// `abiLastErrorCode`）。
jni_space!(boolean cosmosWorldCreateSharedArena(long world, int max_bodies, int max_commands, long out_address, long out_size) {
    mps_cosmos::ffi::cosmos_world_create_shared_arena(
        world as isize as *mut CosmosWorld,
        u32_from_jint(max_bodies),
        u32_from_jint(max_commands),
        pm::<u64>(out_address),
        pm::<u64>(out_size),
    ) as jbyte
});
// 销毁共享 arena（若有的话）。world 为 null 是 no-op。销毁前 Java 必须已释放映射
// 该 arena 的 `ByteBuffer`，否则 use-after-free。
jni_space!(void cosmosWorldDestroySharedArena(long world) {
    mps_cosmos::ffi::cosmos_world_destroy_shared_arena(world as isize as *mut CosmosWorld);
});
// 取 arena 基地址（无 arena 时返回 0）。供 Java 映射 `ByteBuffer` 的地址来源。
jni_space!(long cosmosWorldGetSharedArenaAddress(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_address(world as isize as *const CosmosWorld) as jlong
});
// 取 arena 总字节大小（无 arena 时返回 0）。供 Java 映射 `ByteBuffer` 的容量来源。
jni_space!(long cosmosWorldGetSharedArenaSize(long world) {
    mps_cosmos::ffi::cosmos_world_get_shared_arena_size(world as isize as *const CosmosWorld) as jlong
});

/// Returns the cosmos arena wrapped as a Java DirectByteBuffer.
///
/// 与核心 `worldGetArenaDirectByteBuffer` 平行，仅指向 cosmos world 的 arena。
/// 使用标准 JNI `NewDirectByteBuffer`：返回的 `ByteBuffer` 直接包裹 native arena
/// 内存，Java 侧可用 `ByteBuffer` / `DoubleBuffer` 做零 JNI 读写。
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

// ── Phase 5e: 软体 JNI 网关（暴露 15 个 soft_body_* FFI 给 Java/FFM）──────────
// 与 Phase 5a/5b/5d/5f 的 mps-core FFI 一一对应。FFM 侧直接在 Java 25 经
// Linker 链接这些 `Java_org_polaris2023_mps_MPSNative_*` 符号，故本
// 文件即 JNI + FFM 共享的网关。返回 id 类沿用 `u32::MAX` 哨兵（转 jlong 后 Java
// 侧比较 == 0xFFFFFFFFL）；布尔类返回 `Bool` 经 `.0 as jbyte`（0/1）。

// Phase 5a: 通用软体构造（任意拓扑：质点 / 弹簧 / XPBD 距离约束 / 四面体）
jni!(long softBodyCreate(long world, double gravity_x, double gravity_y, double gravity_z) {
    // 0 是合法 id，失败用 u32::MAX -> -1
    let id = sb::soft_body_create(m::<WH>(world), v3(gravity_x, gravity_y, gravity_z));
    if id == u32::MAX { -1i64 } else { id as i64 }
});
jni!(long softBodyClone(long world, int id) { handle_or_fail(sb::soft_body_clone(m::<WH>(world), id as u32) as u64) });
jni!(long softBodyAddParticle(long world, int id, double x, double y, double z, double mass, int pinned) {
    // 0 是合法粒子索引，失败用 u32::MAX -> -1
    let i = sb::soft_body_add_particle(m::<WH>(world), id as u32, x, y, z, mass, jb(pinned));
    if i == u32::MAX { -1i64 } else { i as i64 }
});
jni!(boolean softBodyAddSpring(long world, int id, int a, int b, double stiffness, double damping) { sb::soft_body_add_spring(m::<WH>(world), id as u32, a as u32, b as u32, stiffness, damping).0 as jbyte });
jni!(boolean softBodyAddDistanceConstraint(long world, int id, int a, int b, double compliance) { sb::soft_body_add_distance_constraint(m::<WH>(world), id as u32, a as u32, b as u32, compliance).0 as jbyte });
jni!(boolean softBodyAddTetrahedron(long world, int id, int a, int b, int c, int d) { sb::soft_body_add_tetrahedron(m::<WH>(world), id as u32, a as u32, b as u32, c as u32, d as u32).0 as jbyte });
// Phase 21: 自适应四面体细分(1→4 重心细分)
jni!(int softBodySubdivideTetrahedra(long world, int id, double maxEdgeLen) { sb::soft_body_subdivide_tetrahedra(m::<WH>(world), id as u32, maxEdgeLen) as jint });
jni!(boolean softBodyAddTriangle(long world, int id, int a, int b, int c) { sb::soft_body_add_triangle(m::<WH>(world), id as u32, a as u32, b as u32, c as u32).0 as jbyte });
jni!(boolean softBodyAddBending(long world, int id, int p, int q) { sb::soft_body_add_bending(m::<WH>(world), id as u32, p as u32, q as u32).0 as jbyte });
jni!(boolean softBodyConfigureSolver(long world, int id, int solver_mode, int iterations, double compliance) { sb::soft_body_configure_solver(m::<WH>(world), id as u32, solver_mode as u32, iterations as u32, compliance).0 as jbyte });
jni!(long softBodyBuildTetraMesh(long world, double gravity_x, double gravity_y, double gravity_z, long particles, int particles_len, long tets, int tets_len, double particle_mass, double compliance, int iterations) { handle_or_fail(sb::soft_body_build_tetra_mesh(m::<WH>(world), v3(gravity_x, gravity_y, gravity_z), p::<Vec3>(particles), particles_len as u32, p::<u32>(tets), tets_len as u32, particle_mass, compliance, iterations as u32) as u64) });

// Phase 33: 绳索 / 发丝软体构造器
jni!(long softBodyBuildRope(long world, double start_x, double start_y, double start_z, double end_x, double end_y, double end_z, int n, double particle_mass, double compliance, int iterations, int pin_start, int pin_end, int closed, int bending) { handle_or_fail(sb::soft_body_build_rope(m::<WH>(world), start_x, start_y, start_z, end_x, end_y, end_z, n as u32, particle_mass, compliance, iterations as u32, pin_start as u8, pin_end as u8, closed as u8, bending as u8) as u64) });

// Phase 34: 网格 / 方块软体构造器
jni!(long softBodyBuildGrid(long world, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z, int nx, int ny, int nz, double particle_mass, double compliance, int iterations, int pin_boundary) { handle_or_fail(sb::soft_body_build_grid(m::<WH>(world), min_x, min_y, min_z, max_x, max_y, max_z, nx as u32, ny as u32, nz as u32, particle_mass, compliance, iterations as u32, pin_boundary as u8) as u64) });

// Phase 4 + 5d: voxel 网格软体构造 + 破坏联动
jni!(long softBodyVoxelBuild(long world, long voxels, int voxels_len, int size_x, int size_y, int size_z, double voxel_size, double origin_x, double origin_y, double origin_z, double particle_mass, double stiffness, double damping, int pin_boundary) {
    // 注意：0 是合法 id，不能走 handle_or_fail；失败用 u32::MAX → -1
    let id = sb::soft_body_voxel_build(m::<WH>(world), voxels as *const u8, u32_from_jint(voxels_len), u32_from_jint(size_x), u32_from_jint(size_y), u32_from_jint(size_z), voxel_size, v3(origin_x, origin_y, origin_z), particle_mass, stiffness, damping, jb(pin_boundary));
    if id == u32::MAX { -1i64 } else { id as i64 }
});
jni!(boolean softBodyVoxelDig(long world, int id, int cell_x, int cell_y, int cell_z) { sb::soft_body_voxel_dig(m::<WH>(world), id as u32, cell_x as u32, cell_y as u32, cell_z as u32).0 as jbyte });

// Phase 5b: 查询 / 读回 / 生命周期
jni!(boolean softBodySetGravity(long world, int id, double gravity_x, double gravity_y, double gravity_z) { sb::soft_body_set_gravity(m::<WH>(world), id as u32, v3(gravity_x, gravity_y, gravity_z)).0 as jbyte });
jni!(long softBodyCount(long world) { sb::soft_body_count(cp::<WH>(world)) as jlong });
jni!(long softBodyParticleCount(long world, int id) { sb::soft_body_particle_count(cp::<WH>(world), id as u32) as jlong });
jni!(boolean softBodyGetParticle(long world, int id, int index, long out_pos, long out_vel) { sb::soft_body_get_particle(cp::<WH>(world), id as u32, index as u32, pm::<Vec3>(out_pos), pm::<Vec3>(out_vel)).0 as jbyte });
jni!(boolean softBodyRemoveParticle(long world, int id, int index) { sb::soft_body_remove_particle(m::<WH>(world), id as u32, index as u32).0 as jbyte });
jni!(boolean softBodyApplyParticleImpulse(long world, int id, int index, double fx, double fy, double fz) { sb::soft_body_apply_particle_impulse(m::<WH>(world), id as u32, index as u32, fx, fy, fz).0 as jbyte });
jni!(boolean softBodyReadAabb(long world, int id, long out_min, long out_max, long out_centroid) { sb::soft_body_read_aabb(cp::<WH>(world), id as u32, pm::<Vec3>(out_min), pm::<Vec3>(out_max), pm::<Vec3>(out_centroid)).0 as jbyte });
jni!(boolean softBodySetParticleVelocity(long world, int id, int index, double vx, double vy, double vz) { sb::soft_body_set_particle_velocity(m::<WH>(world), id as u32, index as u32, vx, vy, vz).0 as jbyte });
jni!(boolean softBodyDestroy(long world, int id) { sb::soft_body_destroy(m::<WH>(world), id as u32).0 as jbyte });
jni!(int softBodyStateSize(long world, int id) { sb::soft_body_state_size(cp::<WH>(world), id as u32) as jint });
jni!(boolean softBodySaveState(long world, int id, long out, int out_capacity) { sb::soft_body_save_state(cp::<WH>(world), id as u32, pm::<u8>(out), out_capacity as u32).0 as jbyte });
jni!(boolean softBodyRestoreState(long world, int id, long data, int data_len) { sb::soft_body_restore_state(m::<WH>(world), id as u32, pm::<u8>(data), data_len as u32).0 as jbyte });

// Phase 5i: 拓扑读回（渲染用）— 批量读回粒子位置/逆质量 + 边 + 四面体。
jni!(int softBodyReadParticles(long world, int id, long out_pos, long out_inv_mass, int capacity) { sb::soft_body_read_particles(cp::<WH>(world), id as u32, pm::<Vec3>(out_pos), pm::<f64>(out_inv_mass), capacity as u32) as jint });
jni!(int softBodyReadEdges(long world, int id, long out_edges, int capacity) { sb::soft_body_read_edges(cp::<WH>(world), id as u32, pm::<u32>(out_edges), capacity as u32) as jint });
jni!(int softBodyReadTetrahedra(long world, int id, long out_tets, int capacity) { sb::soft_body_read_tetrahedra(cp::<WH>(world), id as u32, pm::<u32>(out_tets), capacity as u32) as jint });
jni!(int softBodyReadTriangles(long world, int id, long out_tris, int capacity) { sb::soft_body_read_triangles(cp::<WH>(world), id as u32, pm::<u32>(out_tris), capacity as u32) as jint });
jni!(int softBodyReadSurfaceMesh(long world, int id, long out_verts, int vert_cap, long out_tris, int tri_cap) {
    sb::soft_body_read_surface_mesh(cp::<WH>(world), id as u32, pm::<f64>(out_verts), vert_cap as u32, pm::<u32>(out_tris), tri_cap as u32) as jint
});
jni!(int softBodyReadSurfaceTriangleCount(long world, int id) {
    sb::soft_body_read_surface_triangle_count(cp::<WH>(world), id as u32) as jint
});
jni!(int softBodyStepMassSpring(long world, int id, double dt) {
    sb::soft_body_step_mass_spring(m::<WH>(world), id as u32, dt) as jint
});
jni!(int softBodyStepImplicit(long world, int id, double dt) {
    sb::soft_body_step_implicit(m::<WH>(world), id as u32, dt) as jint
});
jni!(int softBodyReadStress(long world, int id, long out_strain, int capacity) { sb::soft_body_read_stress(cp::<WH>(world), id as u32, pm::<f64>(out_strain), capacity as u32) as jint });
jni!(int softBodyScaleRestLength(long world, int id, double factor) { sb::soft_body_scale_rest_length(m::<WH>(world), id as u32, factor) as jint });
jni!(int softBodyReadNormals(long world, int id, long out_normals, int capacity) { sb::soft_body_read_normals(cp::<WH>(world), id as u32, pm::<f64>(out_normals), capacity as u32) as jint });
jni!(int softBodyReadContactForce(long world, int id, long out_fx, long out_fy, long out_fz, int capacity) { sb::soft_body_read_contact_force(cp::<WH>(world), id as u32, pm::<f64>(out_fx), pm::<f64>(out_fy), pm::<f64>(out_fz), capacity as u32) as jint });
jni!(int softBodySetSubsteps(long world, int id, int n) { sb::soft_body_set_substeps(m::<WH>(world), id as u32, n as u32) as jint });

// ── Phase 7: 风场/空气阻力 + 休眠 + 诊断 ──────────────────────────────────
jni!(boolean softBodyApplyWind(long world, int id, double ax, double ay, double az, double drag) { sb::soft_body_apply_wind(m::<WH>(world), id as u32, Vec3 { x: ax, y: ay, z: az }, drag).0 as jbyte });
jni!(boolean softBodyClearWind(long world, int id) { sb::soft_body_clear_wind(m::<WH>(world), id as u32).0 as jbyte });
// Phase 28: clear/disabling variants for the *set_* material toggles
jni!(boolean softBodyClearPressure(long world, int id) { sb::soft_body_clear_pressure(m::<WH>(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearSelfCollision(long world, int id) { sb::soft_body_clear_self_collision(m::<WH>(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearCrossCollision(long world, int id) { sb::soft_body_clear_cross_collision(m::<WH>(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearVolumeConservation(long world, int id) { sb::soft_body_clear_volume_conservation(m::<WH>(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearCohesion(long world, int id) { sb::soft_body_clear_cohesion(m::<WH>(world), id as u32).0 as jbyte });
jni!(boolean softBodySleep(long world, int id) { sb::soft_body_sleep(m::<WH>(world), id as u32).0 as jbyte });
jni!(boolean softBodyWake(long world, int id) { sb::soft_body_wake(m::<WH>(world), id as u32).0 as jbyte });
jni!(boolean softBodyIsSleeping(long world, int id) { sb::soft_body_is_sleeping(cp::<WH>(world), id as u32).0 as jbyte });
jni!(double softBodyKineticEnergy(long world, int id) { sb::soft_body_kinetic_energy(cp::<WH>(world), id as u32) });
jni!(double softBodyTotalVolume(long world, int id) { sb::soft_body_total_volume(cp::<WH>(world), id as u32) });
// Phase 8: 锚定软体任意质点到刚体 + 解绑
jni!(boolean softBodyAttachParticle(long world, int id, int particle, long body, double ax, double ay, double az) { sb::soft_body_attach_particle(m::<WH>(world), id as u32, particle as u32, body as u64, Vec3 { x: ax, y: ay, z: az }).0 as jbyte });
jni!(boolean softBodyDetachParticle(long world, int id, int particle) { sb::soft_body_detach_particle(m::<WH>(world), id as u32, particle as u32).0 as jbyte });
// Phase 9: 撕裂阈值（应变阈值，>0 开启，<=0/disabled 关闭）
jni!(boolean softBodySetTearStrain(long world, int id, double strainToBreak, int enabled) { sb::soft_body_set_tear_strain(m::<WH>(world), id as u32, strainToBreak, enabled as u8).0 as jbyte });
// Phase 27: 断裂力学撕裂准则 - 轴向应力阈值
jni!(boolean softBodySetTearStress(long world, int id, double stressToBreak, int enabled) { sb::soft_body_set_tear_stress(m::<WH>(world), id as u32, stressToBreak, enabled as u8).0 as jbyte });
// Phase 27: 断裂力学撕裂准则 - 应变能/断裂韧性阈值
jni!(boolean softBodySetTearEnergy(long world, int id, double energyToBreak, int enabled) { sb::soft_body_set_tear_energy(m::<WH>(world), id as u32, energyToBreak, enabled as u8).0 as jbyte });
// Phase 27: 体级正交各向异性刚度轴
jni!(boolean softBodySetAnisotropy(long world, int id, double x, double y, double z, int enabled) { sb::soft_body_set_anisotropy(m::<WH>(world), id as u32, x, y, z, enabled as u8).0 as jbyte });
// Phase 27: 黏弹性（率相关）本构
jni!(boolean softBodySetViscoelastic(long world, int id, double rateCoefficient, int enabled) { sb::soft_body_set_viscoelastic(m::<WH>(world), id as u32, rateCoefficient, enabled as u8).0 as jbyte });
// Phase 27: 均匀温度场（热膨胀 + 温度相关模量）
jni!(boolean softBodySetThermal(long world, int id, double temp, double ambient, double expansion, double stiffnessTempCoeff, int enabled) { sb::soft_body_set_thermal(m::<WH>(world), id as u32, temp, ambient, expansion, stiffnessTempCoeff, enabled as u8).0 as jbyte });
// Phase 10: 塑性（永久变形，橡皮泥/记忆棉）
jni!(boolean softBodySetPlasticity(long world, int id, double yieldStrain, double creep, int enabled) { sb::soft_body_set_plasticity(m::<WH>(world), id as u32, yieldStrain, creep, enabled as u8).0 as jbyte });
// Phase 28: manual-trigger behavior FFI + spring-force readback
jni!(boolean softBodyApplyPlasticity(long world, int id) { sb::soft_body_apply_plasticity(m::<WH>(world), id as u32).0 as jbyte });
jni!(boolean softBodyTearNow(long world, int id) { sb::soft_body_tear_now(m::<WH>(world), id as u32).0 as jbyte });
jni!(int softBodyReadSpringForces(long world, int id, long out_forces, int capacity) { sb::soft_body_read_spring_forces(cp::<WH>(world), id as u32, pm::<Vec3>(out_forces), capacity as u32) as jint });
// Phase 11: 充气/气压（闭合三角网格沿法向吹胀）
jni!(boolean softBodySetPressure(long world, int id, double pressure) { sb::soft_body_set_pressure(m::<WH>(world), id as u32, pressure).0 as jbyte });
// Phase 12: 软体自碰撞(self-collision)：空间哈希 broad-phase + 逐迭代位置投影
jni!(boolean softBodySetSelfCollision(long world, int id, double radius, double stiffness) { sb::soft_body_set_self_collision(m::<WH>(world), id as u32, radius, stiffness).0 as jbyte });
// Phase 13: 运行时改单条弹簧刚度(Hookean k)
jni!(boolean softBodySetSpringStiffness(long world, int id, int index, double stiffness) { sb::soft_body_set_spring_stiffness(m::<WH>(world), id as u32, index as u32, stiffness).0 as jbyte });
// Phase 13: 运行时改单条 XPBD 距离约束柔度(compliance α)
jni!(boolean softBodySetDistanceConstraintCompliance(long world, int id, int index, double compliance) { sb::soft_body_set_distance_constraint_compliance(m::<WH>(world), id as u32, index as u32, compliance).0 as jbyte });
// Phase 19: 各向异性柔度(压缩侧)
jni!(boolean softBodySetDistanceConstraintCompression(long world, int id, int index, double compression) { sb::soft_body_set_distance_constraint_compression(m::<WH>(world), id as u32, index as u32, compression).0 as jbyte });
// Phase 14: 软软碰撞(soft-soft / cross-body)：world 层空间哈希 + 逐软体对投影
jni!(boolean softBodySetCrossCollision(long world, int id, double radius, double stiffness) { sb::soft_body_set_cross_collision(m::<WH>(world), id as u32, radius, stiffness).0 as jbyte });
// Phase 20: 软软接触摩擦(自碰撞 / 跨体)
jni!(boolean softBodySetSelfCollisionFriction(long world, int id, double mu) { sb::soft_body_set_self_collision_friction(m::<WH>(world), id as u32, mu).0 as jbyte });
jni!(boolean softBodySetCrossCollisionFriction(long world, int id, double mu) { sb::soft_body_set_cross_collision_friction(m::<WH>(world), id as u32, mu).0 as jbyte });
// Phase 16: 体积守恒约束(独立柔度)
jni!(boolean softBodySetVolumeConservation(long world, int id, double compliance) { sb::soft_body_set_volume_conservation(m::<WH>(world), id as u32, compliance).0 as jbyte });
jni!(boolean softBodySetCorotated(long world, int id, double stiffness) { sb::soft_body_set_corotated(m::<WH>(world), id as u32, stiffness).0 as jbyte });
jni!(boolean softBodySetNeoHookean(long world, int id, double stiffness) { sb::soft_body_set_neo_hookean(m::<WH>(world), id as u32, stiffness).0 as jbyte });
jni!(boolean softBodyClearNeoHookean(long world, int id) { sb::soft_body_clear_neo_hookean(m::<WH>(world), id as u32).0 as jbyte });
jni!(boolean softBodyClearCorotated(long world, int id) { sb::soft_body_clear_corotated(m::<WH>(world), id as u32).0 as jbyte });
// Phase 17: 软体间黏连(可撕黏附)
jni!(boolean softBodySetCohesion(long world, int id, double radius, double stiffness, double breakDistance) { sb::soft_body_set_cohesion(m::<WH>(world), id as u32, radius, stiffness, breakDistance).0 as jbyte });
// Phase 18: 全局内部阻尼
jni!(boolean softBodySetDamping(long world, int id, double d) { sb::soft_body_set_damping(m::<WH>(world), id as u32, d).0 as jbyte });
// Phase 31: 主动应变 / 肌肉收缩（每条边有效静止长度 = rest*(1-activation)）
jni!(boolean softBodySetActivation(long world, int id, double gamma) { sb::soft_body_set_activation(m::<WH>(world), id as u32, gamma).0 as jbyte });
jni!(boolean softBodySetSpringActivation(long world, int id, int index, double activation) { sb::soft_body_set_spring_activation(m::<WH>(world), id as u32, index as u32, activation).0 as jbyte });
jni!(boolean softBodySetDistanceConstraintActivation(long world, int id, int index, double activation) { sb::soft_body_set_distance_constraint_activation(m::<WH>(world), id as u32, index as u32, activation).0 as jbyte });
// Phase 32: 肌纤维走向（各向异性主动收缩方向）
jni!(boolean softBodySetFibreDirection(long world, int id, int index, double dx, double dy, double dz) { sb::soft_body_set_fibre_direction(m::<WH>(world), id as u32, index as u32, dx, dy, dz).0 as jbyte });
jni!(boolean softBodySetSpringFibreDirection(long world, int id, int index, double dx, double dy, double dz) { sb::soft_body_set_spring_fibre_direction(m::<WH>(world), id as u32, index as u32, dx, dy, dz).0 as jbyte });
// Phase 5f: 软体-刚体碰撞（proxy collider 桥接）
jni!(boolean softBodyEnableCollision(long world, int id, double particle_radius, int enabled) { sb::soft_body_enable_collision(m::<WH>(world), id as u32, particle_radius, jb(enabled)).0 as jbyte });
// Phase 5f: 软体骨骼绑定 + 顶点蒙皮权重 (填补此前缺失的 JNI 绑定)
jni!(int softBodyBindSkeleton(long world, int id, int boneCount, long bones) {
    sb::soft_body_bind_skeleton(m::<WH>(world), id as u32, boneCount as u32, bones as *const u64) as jint
});
jni!(boolean softBodySetVertexWeights(long world, int id, int particleIndex, long boneIndices, long weights) {
    sb::soft_body_set_vertex_weights(m::<WH>(world), id as u32, particleIndex as u32, boneIndices as *const u32, weights as *const f64).0 as jbyte
});
// Phase 5f: 软体链 (soft_chain) JNI 绑定
jni!(long softChainCreate(long world, int nodeCount, double spacing, double nodeMass, double nodeRadius, long anchor, double ax, double ay, double az, double stiffness, double damping) {
    handle_or_fail(sb::soft_chain_create(m::<WH>(world), nodeCount as u32, spacing, nodeMass, nodeRadius, anchor as RRaw, v3(ax, ay, az), stiffness, damping) as u64)
});
jni!(int softChainNodeHandles(long world, long outHandles, int capacity) {
    sb::soft_chain_node_handles(cp::<WH>(world), outHandles as *mut RRaw, capacity as u32) as jint
});
// 布料体（cloth.rs）：矩形网格 + 结构/剪切/弯曲三族弹簧，一次调用建整张布。
// 风/撕裂/粒子读回等后续操作复用上方 softBody* 系列绑定（返回同一 SoftBodyId）。
jni!(long softClothCreate(long world, int cols, int rows, double spacing, double origin_x, double origin_y, double origin_z, double ux, double uy, double uz, double vx, double vy, double vz, double particle_mass, double stiffness, double damping, double shear_ratio, double bend_ratio, int pin_mode) {
    handle_or_fail(cl::soft_cloth_create(
        m::<WH>(world),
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
// 绳索体（rope.rs）：start→end 直线布点的质点链 + XPBD 距离约束；unilateral 非 0
// 时压缩侧 compliance 置 1e9（缆绳：只抗拉不抗压）。锚定/绞盘/读回复用
// softBodyAttachParticle / softBodyScaleRestLength / softBodyReadParticles。
jni!(long softRopeCreate(long world, int segments, double sx, double sy, double sz, double ex, double ey, double ez, double particle_mass, double stretch_compliance, double slack, int iterations, int unilateral, int pin_mode) {
    handle_or_fail(rp::soft_rope_create(
        m::<WH>(world),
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
// 气囊体（balloon.rs）：闭合 UV 球壳 + Phase 11 压力模型（XPBD predict 步生效）。
// 充/放气复用 softBodySetPressure,风/锚定/读回复用 softBody* 系列。
jni!(long softBalloonCreate(long world, int rings, int segments, double cx, double cy, double cz, double radius, double particle_mass, double edge_compliance, double pressure, int iterations) {
    handle_or_fail(bl::soft_balloon_create(
        m::<WH>(world),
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
    ) as u64)
});
// 颗粒体（granular.rs）：DEM 粒子云（径向弹簧-阻尼排斥 + Coulomb 摩擦）。
// world_step 自动推进全部颗粒体;softGranularStep 是可选手动子步钩子。
jni!(long softGranularCreate(long world, double gx, double gy, double gz, double particle_radius, double normal_stiffness, double normal_damping, double friction, double tangential_damping) {
    handle_or_fail(gr::granular_create(m::<WH>(world), v3(gx, gy, gz), particle_radius, normal_stiffness, normal_damping, friction, tangential_damping) as u64)
});
jni!(long softGranularAddParticle(long world, int id, double x, double y, double z, double vx, double vy, double vz, double mass, double radius) {
    handle_or_fail(gr::granular_add_particle(m::<WH>(world), id as u32, x, y, z, vx, vy, vz, mass, radius) as u64)
});
jni!(long softGranularParticleCount(long world, int id) {
    gr::granular_particle_count(cp::<WH>(world), id as u32) as jlong
});
jni!(int softGranularReadParticles(long world, int id, long out_pos, long out_vel, int capacity) {
    gr::granular_read_particles(cp::<WH>(world), id as u32, pm::<Vec3>(out_pos), pm::<Vec3>(out_vel), capacity as u32) as jint
});
jni!(boolean softGranularStep(long world, int id, double dt) {
    gr::granular_step(m::<WH>(world), id as u32, dt).0 as jbyte
});
// Phase 37: voxel 挖掘 → 颗粒生成联动（dig_grain_body = u32::MAX 解链）。
jni!(boolean softGranularLinkVoxelDig(long world, int dig_grain_body, double grain_mass, double grain_radius) {
    gr::granular_link_voxel_dig(m::<WH>(world), dig_grain_body as u32, grain_mass, grain_radius).0 as jbyte
});
jni!(boolean softGranularGetVoxelDigLink(long world, long out_body, long out_mass, long out_radius) {
    gr::granular_get_voxel_dig_link(cp::<WH>(world), pm::<u32>(out_body), pm::<f64>(out_mass), pm::<f64>(out_radius)).0 as jbyte
});
// Phase 38: 颗粒 ↔ 刚体碰撞耦合(每个粒子一个 gravity_scale=0 的 proxy 球)。
jni!(boolean softGranularEnableCollision(long world, int id, double particle_radius, int enabled) {
    gr::granular_enable_collision(m::<WH>(world), id as u32, particle_radius, jb(enabled)).0 as jbyte
});

// 铰接体（articulation.rs）：球链刚体 + multibody revolute 隐式弹簧伺服关节。
// 链接句柄可与既有 rigid_body_*/force FFI 互操作;运行时改目标即重定位弹簧 rest。
jni!(long softArticulationCreate(long world, double bx, double by, double bz, double dx, double dy, double dz, double ax, double ay, double az, int link_count, double link_radius, double link_mass, long target_angles, int targets_len, double stiffness) {
    handle_or_fail(ar::articulation_body_create(
        m::<WH>(world),
        v3(bx, by, bz),
        v3(dx, dy, dz),
        v3(ax, ay, az),
        link_count as u32,
        link_radius,
        link_mass,
        p::<f64>(target_angles),
        targets_len as u32,
        stiffness,
        0.0,
    ) as u64)
});
jni!(long softArticulationLinkHandle(long world, int id, int link_index) {
    handle_or_fail(ar::articulation_body_link_handle(cp::<WH>(world), id as u32, link_index as u32) as u64)
});
jni!(long softArticulationLinkCount(long world, int id) {
    ar::articulation_body_link_count(cp::<WH>(world), id as u32) as jlong
});
jni!(boolean softArticulationSetJointTarget(long world, int id, int joint_index, double target_angle) {
    ar::articulation_body_set_joint_target(m::<WH>(world), id as u32, joint_index as u32, target_angle).0 as jbyte
});

// 捕获一帧（通常在 worldStep 后调用）。未录制时静默成功。
jni!(int debugRecordingCapture(long world) {
    mps_core::rapier::debug_recording::debug_recording_capture(wm(world)) as jint
});

// 丢弃保留的录制（释放内存）。恒返回 ERR_OK。
jni!(int debugRecordingDrop(long world) {
    mps_core::rapier::debug_recording::debug_recording_drop(wm(world)) as jint
});

// 开启（或关闭）v2 事件段：后续 capture 在帧尾追加本步碰撞开始/结束与
// 接触力事件（每事件 5 个 f64 槽），帧 magic 变为 MPSDR02。必须在 start
// 之后、capture 之前调用；旧版查看器按 magic 识别 v1 帧，互不误读。
// 返回 `ERR_OK`(0) 成功；非 0 为错误码（见 `abiLastErrorCode`）。
jni!(int debugRecordingEnableEvents(long world, int enable) {
    mps_core::rapier::debug_recording::debug_recording_enable_events(
        wm(world),
        if enable != 0 { Bool::TRUE } else { Bool::FALSE },
    ) as jint
});

// 清空本帧待写入的 frame-scope 条目（v3）。每步第一步调用——不清的话条目
// 会跨步累积（帧状态每步变，累积等于把历史串成一帧）。
jni!(int debugRecordingClearFrameScopes(long world) {
    mps_core::rapier::debug_recording::debug_recording_clear_frame_scopes(wm(world)) as jint
});

// 追加一个 frame-scope 条目到下一帧（v3，）。
// 布局：scope_id+1, parent_id+1, origin(3), quat ijKw(4), omega(3) = 12 个 f64 槽。
// 调用过的帧打 MPSDR03 magic 并带 scope 段；不调则保持 v1/v2（格式零变化）。
jni!(int debugRecordingPushFrameScope(long world, int scope_id, int parent_id,
        double ox, double oy, double oz,
        double qi, double qj, double qk, double qw,
        double wx, double wy, double wz) {
    mps_core::rapier::debug_recording::debug_recording_push_frame_scope(
        wm(world), scope_id as u32, parent_id as u32,
        ox, oy, oz, qi, qj, qk, qw, wx, wy, wz,
    ) as jint
});

// 追加一个带帧体绑定到下一帧（v3）：handle + frame_id+1 + 帧内坐标(3) + 帧内速度(3)
// = 8 个 f64 槽。这一段的坐标是**帧内权威值**，不是 translation 的根帧缓存视图——
// 后者在 1e26 m 处连 7e6 都存不下。
jni!(int debugRecordingPushFrameAttach(long world, long handle, int frame_id,
        double lx, double ly, double lz,
        double vx, double vy, double vz) {
    mps_core::rapier::debug_recording::debug_recording_push_frame_attach(
        wm(world), handle as u64, frame_id as u32, lx, ly, lz, vx, vy, vz,
    ) as jint
});

// 本帧待写入的带帧体绑定数（诊断）。
jni!(int debugRecordingFrameAttachCount(long world) {
    mps_core::rapier::debug_recording::debug_recording_frame_attach_count(wm(world)) as jint
});

// 给已推入的某个 scope 补**星域区块**元数据（v4，）。
// scope_id 必须与 pushFrameScope 收到的完全相同（含它的 +1 编码）。
jni!(int debugRecordingPushFrameSector(long world, int scope_id, int edge_exp,
        double x, double y, double z) {
    mps_core::rapier::debug_recording::debug_recording_push_frame_sector(
        wm(world), scope_id as u32, edge_exp as u32, x, y, z,
    ) as jint
});

// 给已推入的某个 scope 补**宇宙域**元数据（v5， §7）。
// index 是 96 字节大端补码（3 × 32），与 cosmosFrameDomainOut 的输出同形状。
// 不推这一段 → 录出来的帧丢掉域归属（动力学逐位一致，所以不会变红）。
jni_e_c!(int debugRecordingPushFrameDomain(env _env, class _class, long world, int frame_id,
        int edge_exp, byte_array index) {
    match jbytearray_to_array(&_env, index) {
        // null = 该帧是域但没索引（原点所在域）：C 侧接受 null。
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

// 一个宇宙域条目占几槽（27）。
jni!(int debugRecordingDomainSlots() {
    mps_core::rapier::debug_recording::debug_recording_domain_slots() as jint
});

// 一个带帧体绑定条目占几槽（8）。
jni!(int debugRecordingAttachSlots() {
    mps_core::rapier::debug_recording::debug_recording_attach_slots() as jint
});

// 本帧待写入的 frame-scope 条目数（诊断）。
jni!(int debugRecordingFrameScopeCount(long world) {
    mps_core::rapier::debug_recording::debug_recording_frame_scope_count(wm(world)) as jint
});

// 一个 frame-scope 条目占多少 f64 槽（宿主算导出缓冲大小）。
jni!(int debugRecordingScopeSlots() {
    mps_core::rapier::debug_recording::debug_recording_scope_slots() as jint
});

// 导出整段录制（两段式：先以 out=0 调用拿总 f64 槽数，再分配缓冲调用）。
// blob：[frame_count, dropped, 逐帧 (magic, count, dt, 逐体 handle+13 lanes)]。
// 返回写入槽数 / 0（缓冲不足或无录制）。
jni!(int debugRecordingExport(long world, long out, int out_len) {
    mps_core::rapier::debug_recording::debug_recording_export(
        wm(world),
        pm::<f64>(out),
        checked_u32_from_jint(out_len),
    ) as jint
});

// 读一帧（0 = 最旧保留帧）。布局 [count, dt, 逐体 handle+13 lanes]。
// 返回槽数 / 0（越界或缓冲不足）。
jni!(int debugRecordingFrame(long world, int frame_index, long out, int out_len) {
    mps_core::rapier::debug_recording::debug_recording_frame(
        wm(world),
        checked_u32_from_jint(frame_index),
        pm::<f64>(out),
        checked_u32_from_jint(out_len),
    ) as jint
});

// 开始录制。max_frames = 环容量（1..=MAX_OUTPUT_CAPACITY），溢出覆盖最旧帧。
// 返回 `ERR_OK`(0) 成功；非 0 为错误码（见 `abiLastErrorCode`）。
jni!(int debugRecordingStart(long world, int max_frames) {
    mps_core::rapier::debug_recording::debug_recording_start(wm(world), checked_u32_from_jint(max_frames)) as jint
});

// 停止录制，返回保留帧数（0 = 未在录制，错误码 ERR_UNSUPPORTED）。
jni!(int debugRecordingStop(long world) {
    mps_core::rapier::debug_recording::debug_recording_stop(wm(world)) as jint
});

// 注册冰雹云团（水平圆盘落区，intensity = 每平方米参考面积每秒期望冲击数）。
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

// 注册龙卷风（垂直轴过 base）。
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

// 注册台风（飓风同一模型，`spin` = -1 表示南半球顺时针）。
// inflow / exponent / ref_height 传 0 使用默认（0.15 / 0.11 / 10 m）。
// `out_id` 写入稳定源 id；返回 0 = ERR_OK。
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

// 推进所有灾害源（风暴中心平移、冰雹 RNG 走格），每帧在 apply 之前调用。
jni!(int disasterAdvance(long world, double dt) {
    dis::disaster_advance(wm(world), dt) as jint
});

// 施加风阻力 + 冰雹冲击。air_density 传 0 取 ISA 海平面默认 1.225 kg/m³。
// 计数器为"本次调用"语义。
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

// 采样气旋式压降（Pa）到 `out_drop`。
jni!(int disasterSamplePressureDrop(long world, double px, double py, double pz, double air_density, long out_drop) {
    dis::disaster_sample_pressure_drop(wm(world), v3(px, py, pz), air_density, pm::<f64>(out_drop)) as jint
});

// 采样合成风场（台风 + 龙卷风求和）到 `out_wind`（3 个 f64）。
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
        p::<Vec3>(seeds), seed_count as u32,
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

// 注册火山。lava_temperature 传 0 取玄武岩默认 1473.15 K；ejecta_rate 为
// 每秒火山弹数（0 关闭弹射）；max_updraft 可为 0（熔岩湖：无风全热暴露）。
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

// 施加烟柱拖拽 + 火山弹 + 加热/熔化。melt_point（K）、melt_rate（2 倍超热时
// 每秒损失比例）、heat_exchange_rate（1/s）。熔化完成的刚体被原地禁用并写
// 入 `out_melted`（最多 capacity 个打包句柄）。计数器为"本次调用"语义。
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

// 查询刚体温度（K）。未被追踪过的刚体返回 ERR_NOT_FOUND（3）。
jni!(int volcanoBodyTemperature(long world, long body, long out_temp) {
    vol::volcano_body_temperature(wm(world), body as RRaw, pm::<f64>(out_temp)) as jint
});

// 移除全部火山源并重置逐体热/熔化状态（已熔化的刚体保持禁用）。
jni!(int volcanoClear(long world) {
    vol::volcano_clear(wm(world)) as jint
});

jni!(int volcanoRemove(long world, int id) {
    vol::volcano_remove(wm(world), id_from_jint(id)) as jint
});

// 采样烟柱流场（m/s）到 `out_flow`（3 个 f64）。
jni!(int volcanoSampleFlow(long world, double px, double py, double pz, long out_flow) {
    vol::volcano_sample_flow(wm(world), v3(px, py, pz), pm::<Vec3>(out_flow)) as jint
});

// 采样烟柱暴露温度（K，不低于环境温度）到 `out_temp`。
jni!(int volcanoSampleTemperature(long world, double px, double py, double pz, long out_temp) {
    vol::volcano_sample_temperature(wm(world), v3(px, py, pz), pm::<f64>(out_temp)) as jint
});

// 脚本化覆盖刚体温度（K），不存在则创建热状态。
jni!(int volcanoSetBodyTemperature(long world, long body, double temperature) {
    vol::volcano_set_body_temperature(wm(world), body as RRaw, temperature) as jint
});

// Compound-baker：把体素栅格确定性烘成 min/max 框列表（每框 6 个 f64，
// 世界坐标）。两段式：out=0 查询框数，再分配缓冲取框。Java 侧按 chunk
// 坐标缓存框列表，chunk 重载时用 colliderBuilderCreateCompoundBoxes 从
// 缓存重建——零体素重上传、零重烘。
// 返回框数 / 0（参数非法或缓冲不足，错误码见 abiLastErrorCode）。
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
