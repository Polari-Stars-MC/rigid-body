//! JNI surface: the SPH particle pipeline, the Tyndall spectral read-out and the
//! lock-free mirror / ingress switches.
//!
//! `fluid_sph`, `particle_pipeline` and `tyndall_scene` were C-ABI only: a JVM
//! host could drive rigid bodies and soft bodies but not create an SPH fluid, set
//! its pipeline/GPU switches, register force fields or integrate a scattering
//! spectrum. These tests pin the mirror that closes that gap:
//!
//! - the *dense id* contract (`id_or_fail`, not `handle_or_fail`): the first
//!   fluid of a world is id `0`, which must not be reported as a failure;
//! - the `u64::MAX` -> `-1` failed-field contract of the force-field registries;
//! - the GPU policy round trip, with the backend report as the only honest
//!   answer about what the last step did (this build has no device, so `gpu` is
//!   always false; the *reason* is deliberately not asserted, because a test
//!   that latches the GPU off process-wide would change it);
//! - the Tyndall entries reading the world's particles directly, including the
//!   null-`out` count probe of `tyndallCollectParticles`.
//!
//! The last three tests cover the other C-only plumbing: the pose mirror and the
//! command ingress used to be readable from Java but not switchable, so a host
//! saw a permanently empty snapshot. They drive the switches, then the publish
//! (`worldMirrorTick` / `worldBodyPoseMirror` / `worldMirrorPoseBlend`) and the
//! ring (`worldIngressPending` / `worldIngressStats`) through the real JNI
//! entries, and pin the per-entry error slots on the null-world path.
//!
//! The generated entries take `JNIEnv` / `jclass` first; none of the bodies
//! exercised here touches either.

use mps_core::rapier::error::{
    ERR_CAPACITY, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_UNSUPPORTED,
    last_error_clear, last_error_code,
};

/// See `jni_null_args::test_env`: a dangling-but-never-dereferenced `JNIEnv`.
fn test_env() -> ljni::JNIEnv<'static> {
    // SAFETY: the value is only passed to bodies that ignore `_env`.
    unsafe { ljni::JNIEnv::from_raw(std::ptr::NonNull::dangling().as_ptr()).unwrap() }
}

fn class() -> ljni::sys::jclass {
    std::ptr::null_mut()
}

/// A world with one SPH fluid holding `count` particles in a short line along
/// +x, plus the fluid id. Every particle sits inside the kernel of the next, so
/// a ray down +x crosses the whole cloud.
fn world_with_cloud(count: u32) -> (i64, i32) {
    let world = mps::worldCreate(test_env(), class(), 0.0, -9.81, 0.0);
    assert_ne!(world, 0, "worldCreate failed");

    let fluid = mps::fluidCreate(
        test_env(),
        class(),
        world,
        0.0,
        -9.81,
        0.0,
        0.5,
        2000.0,
        1000.0,
        0.01,
        0.02,
    );
    assert_eq!(fluid, 0, "the first fluid of a world is dense id 0");

    for i in 0..count {
        let x = f64::from(i) * 0.2;
        let index = mps::fluidAddParticle(
            test_env(),
            class(),
            world,
            fluid,
            x,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1.0e-3,
        );
        assert_eq!(index, i as i32, "particle indices are append order");
    }
    (world, fluid)
}

#[test]
fn fluid_lifecycle_uses_dense_ids_not_handles() {
    let (world, fluid) = world_with_cloud(8);

    assert_eq!(
        mps::fluidParticleCount(test_env(), class(), world, fluid),
        8
    );

    // A second fluid is id 1: dense ids start at 0, and 0 must survive the
    // "handle 0 is a failure" translation the handle family uses.
    let second = mps::fluidCreate(
        test_env(),
        class(),
        world,
        0.0,
        0.0,
        0.0,
        0.4,
        1000.0,
        1000.0,
        0.0,
        0.0,
    );
    assert_eq!(second, 1, "the second fluid of a world is id 1");
    assert_eq!(
        mps::fluidParticleCount(test_env(), class(), world, second),
        0
    );

    mps::worldDestroy(test_env(), class(), world);
}

#[test]
fn direct_byte_buffer_capacity_never_extends_past_one_segment() {
    for segment_bytes in [
        mps_core::rapier::shared_arena::MPS_CORE_ARENA_SEGMENT_BYTES as u64,
        mps_cosmos::arena::MPS_COSMOS_ARENA_SEGMENT_BYTES as u64,
    ] {
        assert_eq!(
            mps::arena_direct_buffer_capacity(segment_bytes, segment_bytes),
            Some(segment_bytes as usize),
            "an exact single-segment mapping must keep its original capacity"
        );
        assert_eq!(
            mps::arena_direct_buffer_capacity(segment_bytes + 1, segment_bytes),
            None,
            "a logical size beyond one segment must not extend its allocation"
        );
        assert_eq!(
            mps::arena_direct_buffer_capacity(i32::MAX as u64, segment_bytes),
            None,
            "the shipped 1 GiB segments reject every larger logical arena"
        );
    }

    // Keep the independent Java indexing bound pinned without allocating a
    // large arena or invoking a JVM.
    assert_eq!(
        mps::arena_direct_buffer_capacity(i32::MAX as u64, i32::MAX as u64),
        Some(i32::MAX as usize)
    );
    assert_eq!(
        mps::arena_direct_buffer_capacity(i32::MAX as u64 + 1, i32::MAX as u64),
        None
    );
}

#[test]
fn fluid_create_and_add_particle_reject_bad_parameters() {
    let world = mps::worldCreate(test_env(), class(), 0.0, -9.81, 0.0);

    last_error_clear();
    let bad_h = mps::fluidCreate(
        test_env(),
        class(),
        world,
        0.0,
        -9.81,
        0.0,
        0.0,
        2000.0,
        1000.0,
        0.01,
        0.02,
    );
    assert_eq!(bad_h, -1, "a zero smoothing radius must fail");
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    last_error_clear();
    let bad_mass = mps::fluidAddParticle(
        test_env(),
        class(),
        world,
        0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
    );
    assert_eq!(bad_mass, -1, "a zero mass must fail");

    // A null world must be reported, not dereferenced.
    last_error_clear();
    assert_eq!(
        mps::fluidCreate(
            test_env(),
            class(),
            0,
            0.0,
            0.0,
            0.0,
            0.5,
            1000.0,
            1000.0,
            0.0,
            0.0
        ),
        -1
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    mps::worldDestroy(test_env(), class(), world);
}

#[test]
fn force_fields_register_count_and_clear() {
    let (world, fluid) = world_with_cloud(4);

    // A persistent uniform field and a transient wind: the transient one is
    // counted separately and drops at the end of the step that applied it.
    let uniform =
        mps::fluidForceFieldAddUniform(test_env(), class(), world, fluid, 0.0, -9.81, 0.0, 1);
    assert!(uniform >= 0, "a registered field id is not -1");
    let wind =
        mps::fluidForceFieldAddWind(test_env(), class(), world, fluid, 6.0, 0.0, 0.0, 0.5, 0);
    assert!(wind >= 0);
    assert_eq!(
        mps::fluidForceFieldCount(test_env(), class(), world, fluid),
        2
    );
    assert_eq!(
        mps::fluidForceFieldTransientCount(test_env(), class(), world, fluid),
        1
    );

    // Point gravity and vortex round out the four field kinds.
    let point = mps::fluidForceFieldAddPointGravity(
        test_env(),
        class(),
        world,
        fluid,
        1.0,
        1.0,
        1.0,
        2.0,
        0.5,
        1,
    );
    assert!(point >= 0);
    let vortex = mps::fluidForceFieldAddVortex(
        test_env(),
        class(),
        world,
        fluid,
        1.0,
        1.0,
        1.0,
        0.0,
        1.0,
        0.0,
        1.5,
        1,
    );
    assert!(vortex >= 0);
    assert_eq!(
        mps::fluidForceFieldCount(test_env(), class(), world, fluid),
        4
    );

    // Masks and removal address a field by the id the registration returned.
    assert_ne!(
        mps::fluidForceFieldSetMask(test_env(), class(), world, fluid, vortex, 0b101),
        0
    );
    assert_ne!(
        mps::fluidForceFieldClearMask(test_env(), class(), world, fluid, vortex),
        0
    );
    assert_ne!(
        mps::fluidForceFieldRemove(test_env(), class(), world, fluid, vortex),
        0
    );
    assert_ne!(
        mps::fluidForceFieldRemove(test_env(), class(), world, fluid, point),
        0
    );
    assert_eq!(
        mps::fluidForceFieldCount(test_env(), class(), world, fluid),
        2
    );

    let cleared = mps::fluidForceFieldClear(test_env(), class(), world, fluid);
    assert_ne!(cleared, 0, "clearing every field must succeed");
    assert_eq!(
        mps::fluidForceFieldCount(test_env(), class(), world, fluid),
        0
    );

    mps::worldDestroy(test_env(), class(), world);
}

#[test]
fn gpu_policy_round_trip_and_backend_report() {
    let (world, fluid) = world_with_cloud(16);

    // The policy is a plain set/get pair: AUTO (0) is the default.
    assert_eq!(
        mps::fluidGetGpuMode(test_env(), class(), world, fluid),
        0,
        "AUTO is the default"
    );
    assert_ne!(
        mps::fluidSetGpuMode(test_env(), class(), world, fluid, 1),
        0,
        "MPS_FLUID_GPU_MODE_OFF must be accepted"
    );
    assert_eq!(mps::fluidGetGpuMode(test_env(), class(), world, fluid), 1);
    assert_ne!(
        mps::fluidSetGpuThreshold(test_env(), class(), world, fluid, 4096),
        0
    );
    assert_ne!(
        mps::fluidSetGpuAdapterPolicy(test_env(), class(), world, fluid, 0, 1, 1),
        0,
        "the adapter policy must be settable"
    );

    // Stack mode / step options / limits are all part of the same budget story.
    assert_ne!(
        mps::fluidSetStackMode(test_env(), class(), world, fluid, 1),
        0,
        "per-cell stack mode"
    );
    assert_eq!(mps::fluidGetStackMode(test_env(), class(), world, fluid), 1);
    assert_ne!(
        mps::fluidSetStepOptions(test_env(), class(), world, fluid, 1, 1, 1, 0),
        0
    );
    assert_ne!(
        mps::fluidSetPipelineLimits(
            test_env(),
            class(),
            world,
            fluid,
            200_000,
            256,
            1 << 20,
            1 << 22
        ),
        0
    );
    assert_ne!(
        mps::fluidEnableCollision(test_env(), class(), world, fluid, 0.05, 1),
        0
    );

    assert_ne!(
        mps::fluidStep(test_env(), class(), world, fluid, 1.0 / 60.0),
        0,
        "step must succeed"
    );

    // The report is the answer; `gpu` is false in a build without a device, and
    // `cpu_reason` explains why (the exact code depends on the machine and on
    // whether another test latched the GPU off process-wide, so it is not pinned).
    let mut backend = [0u8; 64];
    assert_ne!(
        mps::fluidGetBackend(
            test_env(),
            class(),
            world,
            fluid,
            backend.as_mut_ptr() as i64
        ),
        0,
        "the backend report must be readable"
    );
    assert_eq!(
        backend[1], 0,
        "this build has no GPU device, so no step runs on one"
    );

    // Device identity is absent, so the name copy refuses instead of inventing a
    // device, while the CPU reason always has something to say.
    let mut name = [0i8; 64];
    assert_eq!(
        mps::fluidCopyGpuName(
            test_env(),
            class(),
            world,
            fluid,
            name.as_mut_ptr() as i64,
            64
        ),
        0,
        "without a device there is no name to copy"
    );
    assert!(
        mps::fluidCopyCpuReason(
            test_env(),
            class(),
            world,
            fluid,
            name.as_mut_ptr() as i64,
            64
        ) >= 1,
        "the CPU reason must at least be the empty string"
    );

    // The per-fluid latch is one-way: after it, OFF stays OFF.
    assert_ne!(mps::fluidDisableGpu(test_env(), class(), world, fluid), 0);
    assert_eq!(mps::fluidGetGpuMode(test_env(), class(), world, fluid), 1);

    // A null world must be refused rather than dereferenced.
    last_error_clear();
    assert_eq!(mps::fluidSetStackMode(test_env(), class(), 0, 0, 1), 0);
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    mps::worldDestroy(test_env(), class(), world);
}

#[test]
fn particle_readback_and_pipeline_stats() {
    let (world, fluid) = world_with_cloud(8);
    assert_ne!(
        mps::fluidStep(test_env(), class(), world, fluid, 1.0 / 60.0),
        0
    );

    // Single-particle readback: position, velocity, density, pressure.
    let mut pos = [f64::NAN; 3];
    let mut vel = [f64::NAN; 3];
    let mut density = f64::NAN;
    let mut pressure = f64::NAN;
    assert_ne!(
        mps::fluidReadParticleState(
            test_env(),
            class(),
            world,
            fluid,
            0,
            pos.as_mut_ptr() as i64,
            vel.as_mut_ptr() as i64,
            (&raw mut density) as i64,
            (&raw mut pressure) as i64,
        ),
        0
    );
    assert!(
        pos.iter().all(|v| v.is_finite()),
        "the position must be written"
    );
    assert!(
        density.is_finite() && density > 0.0,
        "density must be positive"
    );

    // The same particle through the older entry: no pressure field.
    let mut legacy_density = f64::NAN;
    assert_ne!(
        mps::fluidGetParticle(
            test_env(),
            class(),
            world,
            fluid,
            0,
            pos.as_mut_ptr() as i64,
            vel.as_mut_ptr() as i64,
            (&raw mut legacy_density) as i64,
        ),
        0
    );
    assert!(legacy_density.is_finite());

    // SoA read-back: positions are 3 f64 per particle, scalars 1.
    let mut xyz = vec![f64::NAN; 3 * 8];
    let written = mps::fluidReadSoaVector(
        test_env(),
        class(),
        world,
        fluid,
        0, // MPS_FLUID_SOA_POSITION
        xyz.as_mut_ptr() as i64,
        8,
    );
    assert_eq!(written, 8, "every particle must appear in the SoA view");
    assert!(xyz.iter().all(|v| v.is_finite()));

    let mut mass = vec![f64::NAN; 8];
    let written = mps::fluidReadSoaScalar(
        test_env(),
        class(),
        world,
        fluid,
        3, // MPS_FLUID_SOA_MASS
        mass.as_mut_ptr() as i64,
        8,
    );
    assert_eq!(written, 8);
    assert!(mass.iter().all(|v| v.is_finite() && *v > 0.0));

    // Pipeline statistics are readable after a step.
    let stats = vec![0u8; 256];
    assert_ne!(
        mps::fluidGetPipelineStats(test_env(), class(), world, fluid, stats.as_ptr() as i64),
        0
    );

    // A negative capacity is clamped by the boundary guard (`checked_u32_from_jint`)
    // to 0 — the natural "read nothing" answer — instead of being cast to a huge
    // `u32` and walked. The core then reports 0 written and re-clears the slot, so
    // the visible contract here is simply "nothing was read".
    last_error_clear();
    assert_eq!(
        mps::fluidReadSoaVector(
            test_env(),
            class(),
            world,
            fluid,
            0,
            xyz.as_mut_ptr() as i64,
            -1
        ),
        0
    );

    mps::worldDestroy(test_env(), class(), world);
}

#[test]
fn tyndall_spectral_entries_read_the_worlds_particles() {
    assert_eq!(mps::tyndallSourceAbiVersion(test_env(), class()), 2);

    let (world, fluid) = world_with_cloud(9);
    assert_ne!(
        mps::fluidStep(test_env(), class(), world, fluid, 1.0 / 60.0),
        0
    );

    // Count probe: a null buffer returns the total count (the caller allocates).
    let total = mps::tyndallCollectParticles(test_env(), class(), world, 0, fluid, 0, 0);
    assert_eq!(total, 9, "the probe must report every particle");

    let mut cloud = vec![[0.0f64; 3]; 9];
    let copied = mps::tyndallCollectParticles(
        test_env(),
        class(),
        world,
        0,
        fluid,
        cloud.as_mut_ptr() as i64,
        9,
    );
    assert_eq!(copied, 9);

    // Bounds of a non-empty cloud.
    let mut min = [f64::NAN; 3];
    let mut max = [f64::NAN; 3];
    assert_ne!(
        mps::tyndallBoundsFromWorld(
            test_env(),
            class(),
            world,
            0,
            fluid,
            min.as_mut_ptr() as i64,
            max.as_mut_ptr() as i64,
        ),
        0
    );
    assert!(min[0].is_finite() && max[0] >= min[0]);

    // Number density at the first particle.
    let mut density = f64::NAN;
    assert_ne!(
        mps::tyndallDensityFromWorld(
            test_env(),
            class(),
            world,
            0,
            fluid,
            0.0,
            0.0,
            0.0,
            0.5,
            (&raw mut density) as i64,
        ),
        0
    );
    assert!(density.is_finite() && density >= 0.0);

    // Scalar in-scatter along a ray that crosses the cloud.
    let mut radiance = f64::NAN;
    assert_ne!(
        mps::tyndallInscatterFromWorld(
            test_env(),
            class(),
            world,
            0,
            fluid,
            -1.0,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
            3.0,
            0.5,
            1.0,
            1.2,
            0.6,
            1.0,
            16,
            (&raw mut radiance) as i64,
        ),
        0
    );
    assert!(radiance.is_finite() && radiance >= 0.0);

    // The same ray through the accelerated path must agree bit for bit.
    let mut accelerated = f64::NAN;
    assert_ne!(
        mps::tyndallInscatterFromWorldAccelerated(
            test_env(),
            class(),
            world,
            0,
            fluid,
            -1.0,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
            3.0,
            0.5,
            1.0,
            1.2,
            0.6,
            1.0,
            16,
            (&raw mut accelerated) as i64,
        ),
        0
    );
    assert_eq!(radiance.to_bits(), accelerated.to_bits());

    // Three channels, single order.
    let mut rgb = [f64::NAN; 3];
    assert_ne!(
        mps::tyndallSpectralFromWorld(
            test_env(),
            class(),
            world,
            0,
            fluid,
            -1.0,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
            3.0,
            0.5,
            0.9,
            2.2,
            5.4,
            1.0,
            2.5,
            6.0,
            0.6,
            1.0,
            1.0,
            1.0,
            16,
            (&raw mut rgb[0]) as i64,
            (&raw mut rgb[1]) as i64,
            (&raw mut rgb[2]) as i64,
        ),
        0
    );
    assert!(rgb.iter().all(|v| v.is_finite() && *v >= 0.0));

    // Three channels plus multiple scattering.
    let mut rgb_full = [f64::NAN; 3];
    assert_ne!(
        mps::tyndallSpectralFullFromWorld(
            test_env(),
            class(),
            world,
            0,
            fluid,
            -1.0,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
            3.0,
            0.5,
            0.9,
            2.2,
            5.4,
            1.0,
            2.5,
            6.0,
            0.6,
            1.0,
            1.0,
            1.0,
            16,
            3,
            0.5,
            (&raw mut rgb_full[0]) as i64,
            (&raw mut rgb_full[1]) as i64,
            (&raw mut rgb_full[2]) as i64,
        ),
        0
    );
    assert!(rgb_full.iter().all(|v| v.is_finite() && *v >= 0.0));

    // Mie-driven RGB: the diameter / refractive-index form.
    let mut mie = [f64::NAN; 3];
    assert_ne!(
        mps::tyndallRgbFromWorld(
            test_env(),
            class(),
            world,
            0,
            fluid,
            120e-9,
            1.33,
            0.001,
            -1.0,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
            3.0,
            0.5,
            0.6,
            1.0,
            16,
            8,
            (&raw mut mie[0]) as i64,
            (&raw mut mie[1]) as i64,
            (&raw mut mie[2]) as i64,
        ),
        0
    );
    assert!(mie.iter().all(|v| v.is_finite() && *v >= 0.0));

    // A null world is refused by every entry instead of dereferencing it.
    last_error_clear();
    assert_eq!(
        mps::tyndallCollectParticles(test_env(), class(), 0, 0, 0, 0, 0),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    mps::worldDestroy(test_env(), class(), world);
}

#[test]
fn build_capability_entries_describe_this_build() {
    let lane = mps::particlePipelineLaneWidth(test_env(), class());
    assert!(
        lane == 1 || lane == 4 || lane == 8 || lane == 16,
        "unexpected lane width {lane}"
    );

    // SIMD and the process-wide GPU latch are plain build/process questions.
    let _simd = mps::particlePipelineSimdAvailable(test_env(), class());
    let disabled = mps::particlePipelineGpuGloballyDisabled(test_env(), class());
    assert!(disabled == 0 || disabled == 1);
}

/// A dynamic body with no collider, so a step moves it by gravity alone and the
/// mirror still publishes it.
///
/// The additional mass is load-bearing: a dynamic body with no mass and no
/// collider has no inertia for gravity to act on, so it would sit at the origin
/// and every pose assertion below would pass against a body that never moved.
fn dynamic_body(world: i64) -> i64 {
    let builder = mps::rigidBodyBuilderCreate(test_env(), class(), 0);
    mps::rigidBodyBuilderSetAdditionalMass(test_env(), class(), builder, 1.0);
    let body = mps::worldInsertRigidBody(
        test_env(),
        class(),
        world,
        mps::rigidBodyBuilderBuild(test_env(), class(), builder),
    );
    assert_ne!(body, 0, "body insertion must succeed");
    body
}

/// All six entries answer the C null-world path instead of dereferencing the
/// handle, and each one reports the error code its C entry documents. All of them
/// now report `ERR_NULL_POINTER` for a null handle: the mirror pair and the two
/// pose reads always did, and the ingress pair delegates to the world accessor
/// instead of overwriting its code with one fixed `ERR_INVALID_ARGUMENT`
/// ("world is null or stale"), so a null, a stale handle and a nested call are
/// distinguishable.
#[test]
fn mirror_and_ingress_switches_answer_a_null_world() {
    let mut pose = [f64::NAN; 7];

    last_error_clear();
    assert_eq!(
        mps::worldMirrorEnable(test_env(), class(), 0, 8),
        0,
        "a null world has no mirror to enable"
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    last_error_clear();
    assert_eq!(
        mps::worldMirrorDisable(test_env(), class(), 0),
        0,
        "a null world has no mirror to disable"
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    last_error_clear();
    assert_eq!(
        mps::worldIngressEnable(test_env(), class(), 0, 16),
        0,
        "a null world has no ingress to enable"
    );
    assert_eq!(
        last_error_code(),
        ERR_NULL_POINTER,
        "the ingress entries delegate to the world accessor for a null handle"
    );

    last_error_clear();
    assert_eq!(
        mps::worldIngressDisable(test_env(), class(), 0),
        0,
        "a null world has no ingress to disable"
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // The two counter reads take no gate, but they share the null/stale guard
    // every world entry uses: the null is reported once and the caller's buffer
    // is left alone, so a render thread polling them sees the same answer as a
    // locked read without a half-filled pose.
    last_error_clear();
    assert_eq!(mps::worldMirrorTick(test_env(), class(), 0), 0);
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
    last_error_clear();
    assert_eq!(
        mps::worldBodyPoseMirror(
            test_env(),
            class(),
            0,
            1,
            pose.as_mut_ptr() as i64,
            pose.len() as i32
        ),
        0,
        "a null world has no published pose"
    );
    assert_eq!(
        last_error_code(),
        ERR_NULL_POINTER,
        "the pose read must name the null world it refused"
    );
    assert!(
        pose.iter().all(|value| value.is_nan()),
        "a refused read must not write the caller's buffer"
    );

    last_error_clear();
    assert_eq!(
        mps::worldMirrorPoseBlend(
            test_env(),
            class(),
            0,
            1,
            0.5,
            pose.as_mut_ptr() as i64,
            pose.len() as i32
        ),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);
    assert!(
        pose.iter().all(|value| value.is_nan()),
        "a refused blend must not write the caller's buffer"
    );
}

/// Enable the mirror, publish two ticks and read the pose back through each
/// entry: the current one, both blend endpoints (bit-exact, so the previous-tick
/// wiring is pinned too) and the rejected shapes.
#[test]
fn mirror_switch_publishes_a_pose_and_reads_it_back() {
    let world = mps::worldCreate(test_env(), class(), 0.0, -9.81, 0.0);
    assert_ne!(world, 0, "world creation must succeed");

    // The C entry owns the capacity contract; the JNI boundary only has to pass
    // the number through and keep a negative `int` from becoming a huge `u32`.
    last_error_clear();
    assert_eq!(
        mps::worldMirrorEnable(test_env(), class(), world, 0),
        0,
        "a zero-body mirror must be refused"
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    last_error_clear();
    assert_eq!(mps::worldMirrorEnable(test_env(), class(), world, -1), 0);
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    assert_ne!(
        mps::worldMirrorEnable(test_env(), class(), world, 4),
        0,
        "an 8-body capacity must be accepted"
    );
    assert_eq!(
        mps::worldMirrorTick(test_env(), class(), world),
        0,
        "nothing is published before a step runs"
    );

    let body = dynamic_body(world);
    mps::worldStep(test_env(), class(), world, 1.0 / 60.0);
    assert_eq!(
        mps::worldMirrorTick(test_env(), class(), world),
        1,
        "one step is one publish"
    );

    let mut first = [f64::NAN; 7];
    assert_eq!(
        mps::worldBodyPoseMirror(
            test_env(),
            class(),
            world,
            body,
            first.as_mut_ptr() as i64,
            7
        ),
        7,
        "the inserted body must be in the snapshot"
    );
    assert!(
        first[..3].iter().all(|value| value.is_finite()),
        "the published translation must be finite"
    );
    let norm = first[3..].iter().map(|value| value * value).sum::<f64>();
    assert!(
        (norm - 1.0).abs() < 1.0e-9,
        "the published rotation must be a unit quaternion, got {norm}"
    );

    // Second tick: the pose the first publish carried becomes this publish's
    // previous sample, so `alpha == 0` must reproduce `first` bit for bit.
    mps::worldStep(test_env(), class(), world, 1.0 / 60.0);
    assert_eq!(mps::worldMirrorTick(test_env(), class(), world), 2);

    let mut second = [f64::NAN; 7];
    assert_eq!(
        mps::worldBodyPoseMirror(
            test_env(),
            class(),
            world,
            body,
            second.as_mut_ptr() as i64,
            7
        ),
        7
    );
    assert_ne!(
        first.map(f64::to_bits),
        second.map(f64::to_bits),
        "free fall must move the body between two publishes"
    );

    let mut before = [f64::NAN; 7];
    assert_eq!(
        mps::worldMirrorPoseBlend(
            test_env(),
            class(),
            world,
            body,
            0.0,
            before.as_mut_ptr() as i64,
            7
        ),
        7
    );
    assert_eq!(
        before.map(f64::to_bits),
        first.map(f64::to_bits),
        "alpha 0 must be the previous tick bit for bit"
    );

    let mut at_end = [f64::NAN; 7];
    assert_eq!(
        mps::worldMirrorPoseBlend(
            test_env(),
            class(),
            world,
            body,
            1.0,
            at_end.as_mut_ptr() as i64,
            7
        ),
        7
    );
    assert_eq!(
        at_end.map(f64::to_bits),
        second.map(f64::to_bits),
        "alpha 1 must be the current tick bit for bit"
    );

    // An interior alpha stays between the two translations and is clamped: a
    // render clock past either end never extrapolates.
    let mut middle = [f64::NAN; 7];
    assert_eq!(
        mps::worldMirrorPoseBlend(
            test_env(),
            class(),
            world,
            body,
            0.5,
            middle.as_mut_ptr() as i64,
            7
        ),
        7
    );
    assert!(middle.iter().all(|value| value.is_finite()));
    assert!(
        (middle[1] - first[1]).abs() <= (second[1] - first[1]).abs() + 1.0e-12,
        "the blended height must stay between the two ticks"
    );
    let mut clamped = [f64::NAN; 7];
    assert_eq!(
        mps::worldMirrorPoseBlend(
            test_env(),
            class(),
            world,
            body,
            4.0,
            clamped.as_mut_ptr() as i64,
            7
        ),
        7
    );
    assert_eq!(
        clamped.map(f64::to_bits),
        second.map(f64::to_bits),
        "alpha above one must clamp to the current tick"
    );

    // Six values cannot hold translation plus rotation.
    last_error_clear();
    assert_eq!(
        mps::worldBodyPoseMirror(
            test_env(),
            class(),
            world,
            body,
            second.as_mut_ptr() as i64,
            6
        ),
        0
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // A null buffer is named, not dereferenced.
    last_error_clear();
    assert_eq!(
        mps::worldBodyPoseMirror(test_env(), class(), world, body, 0, 7),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // After the switch-off every read refuses with `ERR_UNSUPPORTED`, while the
    // last published tick stays readable: it is what a host renders until the
    // next step publishes again.
    assert_ne!(mps::worldMirrorDisable(test_env(), class(), world), 0);
    last_error_clear();
    assert_eq!(
        mps::worldBodyPoseMirror(
            test_env(),
            class(),
            world,
            body,
            second.as_mut_ptr() as i64,
            7
        ),
        0,
        "a disabled mirror has no pose to answer"
    );
    assert_eq!(last_error_code(), ERR_UNSUPPORTED);
    assert_eq!(mps::worldMirrorTick(test_env(), class(), world), 2);

    // Re-enabling publishes nothing until the next step overwrites the snapshot.
    assert_ne!(mps::worldMirrorEnable(test_env(), class(), world, 4), 0);
    last_error_clear();
    assert_eq!(
        mps::worldBodyPoseMirror(
            test_env(),
            class(),
            world,
            body,
            second.as_mut_ptr() as i64,
            7
        ),
        0
    );
    assert_eq!(last_error_code(), ERR_UNSUPPORTED);

    mps::worldDestroy(test_env(), class(), world);
}

/// Enable the ingress, fill it, prove the step drains it, then disable it and
/// check that force writes are back on the immediate path.
#[test]
fn ingress_switch_queues_a_command_and_the_step_drains_it() {
    let world = mps::worldCreate(test_env(), class(), 0.0, -9.81, 0.0);
    assert_ne!(world, 0, "world creation must succeed");
    let body = dynamic_body(world);

    last_error_clear();
    assert_eq!(
        mps::worldIngressEnable(test_env(), class(), world, 0),
        0,
        "a zero-slot ring must be refused"
    );
    assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

    // One slot: enough for exactly one queued command, which is what makes the
    // "ring full" answer reachable without a loop.
    assert_ne!(mps::worldIngressEnable(test_env(), class(), world, 1), 0);
    assert_eq!(
        mps::worldIngressPending(test_env(), class(), world),
        0,
        "an idle ring is empty"
    );

    assert_ne!(
        mps::rigidBodyAddTorque(test_env(), class(), world, body, 0.0, 1.0, 0.0, 1),
        0,
        "the first torque must be accepted by the ring"
    );
    assert_eq!(
        mps::worldIngressPending(test_env(), class(), world),
        1,
        "the queued command must be pending until the next step"
    );

    last_error_clear();
    assert_eq!(
        mps::rigidBodyAddTorque(test_env(), class(), world, body, 0.0, 1.0, 0.0, 1),
        0,
        "a full ring must refuse instead of overwriting"
    );
    assert_eq!(last_error_code(), ERR_CAPACITY);

    mps::worldStep(test_env(), class(), world, 1.0 / 60.0);
    assert_eq!(
        mps::worldIngressPending(test_env(), class(), world),
        0,
        "the step must drain the ring"
    );

    // queued / applied / dropped / rejected. The refused push is the `dropped`
    // one: the ring counts a command it could not accept instead of letting it
    // disappear, which is what makes `ERR_CAPACITY` auditable after the fact.
    let mut counters = [u64::MAX; 4];
    assert_eq!(
        mps::worldIngressStats(test_env(), class(), world, counters.as_mut_ptr() as i64),
        4,
        "a live world fills all four counters"
    );
    assert_eq!(
        counters,
        [1, 1, 1, 0],
        "one command was queued and applied, the refused one dropped, none rejected"
    );

    assert_ne!(mps::worldIngressDisable(test_env(), class(), world), 0);
    // Back on the locked path: the torque applies immediately, so nothing is
    // queued and the four counters do not move.
    assert_ne!(
        mps::rigidBodyAddTorque(test_env(), class(), world, body, 0.0, 1.0, 0.0, 1),
        0,
        "the direct torque path must still work"
    );
    assert_eq!(
        mps::worldIngressPending(test_env(), class(), world),
        0,
        "the disabled ring queues nothing"
    );
    let mut after = [u64::MAX; 4];
    assert_eq!(
        mps::worldIngressStats(test_env(), class(), world, after.as_mut_ptr() as i64),
        4
    );
    assert_eq!(after, counters, "the direct path is not an ingress command");

    mps::worldDestroy(test_env(), class(), world);
}

/// One JNI call hands back the arena's address, size **and** publication epoch,
/// so a Java host never maps a new address with an old length: the two
/// single-word getters each take the world gate separately, and a
/// destroy/recreate on another thread can land between them.
///
/// The epoch is the reallocation marker the fixture documents: it starts at `0`
/// on create, moves by one per `worldStep` publication, and starts over on the
/// next allocation. The negative-capacity path is pinned too, because the JNI
/// boundary converts a negative Java `int` to `0` and the C entry must refuse it
/// as a capacity error rather than as a null pointer.
#[test]
fn arena_descriptor_hands_address_size_and_epoch_over_in_one_call() {
    let world = mps::worldCreate(test_env(), class(), 0.0, -9.81, 0.0);
    assert_ne!(world, 0, "world creation must succeed");

    let mut created_address = 0u64;
    let mut created_size = 0u64;
    assert_ne!(
        mps::worldCreateSharedArena(
            test_env(),
            class(),
            world,
            8,
            8,
            32,
            32,
            (&mut created_address as *mut u64) as i64,
            (&mut created_size as *mut u64) as i64,
        ),
        0,
        "arena creation must succeed"
    );
    assert!(created_address != 0 && created_size != 0);

    let mut descriptor = [u64::MAX; 3];
    assert_eq!(
        mps::worldArenaDescriptor(
            test_env(),
            class(),
            world,
            descriptor.as_mut_ptr() as i64,
            3
        ),
        3,
        "three values must be written"
    );
    assert_eq!(descriptor[0], created_address, "address");
    assert_eq!(descriptor[1], created_size, "size");
    assert_eq!(
        descriptor[2], 0,
        "nothing has been published before the first step"
    );

    // The JNI descriptor and the two Java-facing getters agree on a live arena.
    assert_eq!(
        descriptor[0],
        mps::worldGetSharedArenaAddress(test_env(), class(), world) as u64
    );
    assert_eq!(
        descriptor[1],
        mps::worldGetSharedArenaSize(test_env(), class(), world) as u64
    );

    let body = dynamic_body(world);
    assert_ne!(body, 0);
    mps::worldStep(test_env(), class(), world, 1.0 / 60.0);
    let mut after_step = [u64::MAX; 3];
    assert_eq!(
        mps::worldArenaDescriptor(
            test_env(),
            class(),
            world,
            after_step.as_mut_ptr() as i64,
            3
        ),
        3
    );
    assert_eq!(after_step[0], created_address, "the address is fixed");
    assert_eq!(after_step[1], created_size, "the size is fixed");
    assert_eq!(
        after_step[2], 1,
        "one publication window per step is one epoch increment"
    );
    mps::worldStep(test_env(), class(), world, 1.0 / 60.0);
    let mut second_step = [u64::MAX; 3];
    assert_eq!(
        mps::worldArenaDescriptor(
            test_env(),
            class(),
            world,
            second_step.as_mut_ptr() as i64,
            3
        ),
        3
    );
    assert_eq!(second_step[2], 2);

    // Two values cannot hold address, size and epoch.
    last_error_clear();
    assert_eq!(
        mps::worldArenaDescriptor(
            test_env(),
            class(),
            world,
            descriptor.as_mut_ptr() as i64,
            2
        ),
        0
    );
    assert_eq!(last_error_code(), ERR_CAPACITY);
    assert_eq!(
        descriptor,
        [created_address, created_size, 0],
        "a short buffer is not half-filled, so the previous values survive"
    );

    // A negative Java `int` becomes capacity 0 at the boundary, which the C entry
    // refuses with the same capacity error.
    last_error_clear();
    assert_eq!(
        mps::worldArenaDescriptor(
            test_env(),
            class(),
            world,
            descriptor.as_mut_ptr() as i64,
            -1
        ),
        0
    );
    assert_eq!(last_error_code(), ERR_CAPACITY);

    // A null out-parameter is refused by pointer, before the capacity check.
    last_error_clear();
    assert_eq!(
        mps::worldArenaDescriptor(test_env(), class(), world, 0, 3),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // A null world never reaches the arena lookup.
    last_error_clear();
    assert_eq!(
        mps::worldArenaDescriptor(test_env(), class(), 0, descriptor.as_mut_ptr() as i64, 3),
        0
    );
    assert_eq!(last_error_code(), ERR_NULL_POINTER);

    // A destroyed arena is `ERR_NOT_FOUND`, not a zeroed descriptor a host could
    // mistake for a live (zero-address) mapping.
    mps::worldDestroySharedArena(test_env(), class(), world);
    last_error_clear();
    assert_eq!(
        mps::worldArenaDescriptor(
            test_env(),
            class(),
            world,
            descriptor.as_mut_ptr() as i64,
            3
        ),
        0
    );
    assert_eq!(last_error_code(), ERR_NOT_FOUND);

    mps::worldDestroy(test_env(), class(), world);
}
