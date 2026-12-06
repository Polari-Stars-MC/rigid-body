//! JNI surface: the SPH particle pipeline and the Tyndall spectral read-out.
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
//! The generated entries take `JNIEnv` / `jclass` first; none of the bodies
//! exercised here touches either.

use mps_core::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, last_error_clear, last_error_code,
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
