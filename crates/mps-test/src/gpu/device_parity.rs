//! The device/CPU parity tests for the two GPU stages, which run whenever a
//! device is actually usable.
//!
//! These are the only tests in the suite that can prove the whole loadable stack
//! end to end: host -> `mps-gpu` (dispatcher) -> `mps-vulkan` -> a real device,
//! with the numbers coming back through the C ABI. Nothing about them is faked:
//! when no device answers, the device side simply never runs, the test asserts
//! exactly that, and it says so instead of pretending.
//!
//! # What "a device" means here
//!
//! [`gpu::available`] is the wrong question: it only says a library is loaded,
//! and a machine that ships the backend but has no usable adapter answers `true`
//! while every step stays on the CPU. The tests therefore key on
//! [`gpu::loader::device_ready`], which is the outcome of the last probe the
//! library actually answered.
//!
//! # What "parity" means here
//!
//! Both sides compute in `f64`: version 2 of the contract hands the device the
//! same already-ordered arrays the CPU integrates, so the comparison is
//! `1e-12` relative over `max(1, |expected|)`, not the `1e-4` the old `f32`
//! kernels needed. Bit equality is still not claimed for a device run - a driver
//! may contract `a * b + c` into an FMA, and the read-back reorders the force
//! lanes - but the *repeatability* half of the fluid test is exact: two device
//! runs of the same input must agree bit for bit, because a difference there
//! would mean the bucket reservation or the read-back is racing.
//!
//! The soft projection is comparable for the same reason: the C entry carries an
//! iteration count and the host passes `1`, which is also the count the CPU
//! reference runs here. With no device the CPU fallback is the reference, so the
//! claim there is bit equality, not a tolerance.

use mps_core::rapier::error::{ERR_UNSUPPORTED, last_error_code};
use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
use mps_core::rapier::fluid_sph::{
    fluid_add_particle, fluid_create, fluid_get_particle, fluid_particle_count, fluid_step,
};
use mps_core::rapier::gpu;
use mps_core::rapier::particle_pipeline::{
    FluidBackendReport, MPS_FLUID_GPU_MODE_AUTO, MPS_FLUID_GPU_MODE_OFF,
    MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE, MPS_FLUID_GPU_UNAVAILABLE_DISABLED,
    MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING, MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH,
    fluid_get_backend, fluid_set_gpu_adapter_policy, fluid_set_gpu_mode, fluid_set_gpu_threshold,
};
use mps_core::rapier::soft_body::{
    soft_body_apply_particle_impulse, soft_body_build_rope, soft_body_particle_count,
    soft_body_read_particles,
};
use mps_core::rapier::soft_pipeline::{
    MPS_SOFT_PIPELINE_GPU_MODE_AUTO, MPS_SOFT_PIPELINE_GPU_MODE_OFF,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DISABLED, MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_PRECISION_MISMATCH, SoftPipelineBackendReport,
    soft_pipeline_get_backend, soft_pipeline_set_gpu_adapter_policy, soft_pipeline_set_gpu_mode,
    soft_pipeline_set_gpu_threshold, soft_pipeline_set_strain_limit,
};
use mps_core::rapier::world::{world_create, world_destroy, world_step};

/// Edge length of the fluid lattice: 8^3 = 512 particles, the default GPU
/// threshold.
const SIDE: usize = 8;
/// Spacing of the fluid lattice in metres.
const SPACING: f64 = 0.25;

/// The relative tolerance a device run is compared with.
///
/// The device computes in `f64` and is handed the same ordered input as the CPU,
/// so the only difference left is accumulation order (and a possible FMA). The
/// old `f32` contract needed `1e-4`; the `f64` contract does not.
const PARITY_TOLERANCE: f64 = 1.0e-12;

/// Whether `actual` agrees with `expected` within [`PARITY_TOLERANCE`], scaled by
/// `max(1, |expected|)` so a value near zero is judged absolutely.
fn close(expected: f64, actual: f64) -> bool {
    (expected - actual).abs() <= PARITY_TOLERANCE * expected.abs().max(1.0)
}

/// Whether a device answered the last probe the loader ran.
///
/// `available()` is deliberately not consulted: a loaded library that refused
/// every adapter is not a device, and treating it as one is the defect this
/// whole module now guards against.
fn device_ready() -> bool {
    gpu::loader::device_ready()
}

/// The CPU reason a fluid step is allowed to carry when no device ran.
///
/// Version 2 has three truthful machine answers: the library is missing (`10`),
/// the backend cannot run here (`11`), or no adapter can execute the `f64`
/// kernels (`5`). The one policy answer left is the one-way latch (`1`) that
/// another test or the environment may close. A reason outside this set would
/// mean the pipeline invented a fallback.
fn fluid_reason_is_explained(reason: u32) -> bool {
    matches!(
        reason,
        x if x == MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING
            || x == MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE
            || x == MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH
            || x == MPS_FLUID_GPU_UNAVAILABLE_DISABLED
    )
}

/// Whether a reason means "there is no device on this machine", as opposed to
/// "the device was not used for a policy reason".
fn fluid_reason_means_no_device(reason: u32) -> bool {
    matches!(
        reason,
        x if x == MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING
            || x == MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE
            || x == MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH
    )
}

// ── Fluid ────────────────────────────────────────────────────────────────────

/// A gravity-free world with one fluid, filled with a lattice that has real
/// pressure and viscosity work to do.
///
/// The parameters matter: a rest-density-1000 fluid with a non-zero gas constant
/// gives every particle neighbours inside `h`, so the pair stage is not trivially
/// empty on either backend.
fn fluid_world() -> (*mut WorldHandle, u32) {
    let world = world_create(Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    });
    assert!(!world.is_null(), "world_create returned null");
    let id = fluid_create(world, 0.0, 0.0, 0.0, 1.0, 2000.0, 1000.0, 0.05, 0.0);
    assert_ne!(id, u32::MAX, "fluid_create failed");
    for x in 0..SIDE {
        for y in 0..SIDE {
            for z in 0..SIDE {
                let created = fluid_add_particle(
                    world,
                    id,
                    x as f64 * SPACING,
                    y as f64 * SPACING,
                    z as f64 * SPACING,
                    0.0,
                    0.0,
                    0.0,
                    1.0,
                );
                assert_ne!(created, u32::MAX, "fluid_add_particle failed");
            }
        }
    }
    (world, id)
}

/// One particle's state, as the ABI reports it.
#[derive(Clone, Copy)]
struct Particle {
    position: [f64; 3],
    velocity: [f64; 3],
    density: f64,
}

/// Read every particle of a fluid.
fn particles(world: *mut WorldHandle, id: u32) -> Vec<Particle> {
    let count = fluid_particle_count(world, id) as usize;
    let mut out = Vec::with_capacity(count);
    for index in 0..count as u32 {
        let mut pos = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut vel = pos;
        let mut density = 0.0_f64;
        assert_eq!(
            fluid_get_particle(world, id, index, &mut pos, &mut vel, &mut density),
            Bool::TRUE,
            "fluid_get_particle failed at {index}"
        );
        out.push(Particle {
            position: [pos.x, pos.y, pos.z],
            velocity: [vel.x, vel.y, vel.z],
            density,
        });
    }
    out
}

/// Step a fluid and return the backend report of the last step.
fn step_fluid(world: *mut WorldHandle, id: u32, steps: usize) -> FluidBackendReport {
    for _ in 0..steps {
        assert_eq!(
            fluid_step(world, id, 1.0 / 60.0),
            Bool::TRUE,
            "fluid_step failed"
        );
    }
    let mut report = FluidBackendReport::default();
    assert_eq!(fluid_get_backend(world, id, &mut report), Bool::TRUE);
    report
}

/// Arm the device path of one fluid with no threshold and the stock adapter
/// policy.
///
/// The third argument of [`fluid_set_gpu_adapter_policy`] is `allow_f32_on_f64`.
/// It is passed `Bool::FALSE` and is reserved in version 2, where a backend must
/// ignore it: the switch stays in the published entry so a caller built against
/// v1 still links, but it no longer gates admission to a device.
fn arm_fluid_device(world: *mut WorldHandle, id: u32, mode: u32) -> FluidBackendReport {
    if mode == MPS_FLUID_GPU_MODE_AUTO {
        assert_eq!(
            fluid_set_gpu_adapter_policy(world, id, Bool::FALSE, Bool::TRUE, Bool::FALSE),
            Bool::TRUE,
            "the adapter policy call must be accepted"
        );
        assert_eq!(fluid_set_gpu_threshold(world, id, 0), Bool::TRUE);
    }
    if fluid_set_gpu_mode(world, id, mode) != Bool::TRUE {
        // `AUTO` is only refused by a latch (another test, or the environment,
        // closed the GPU path). The fluid keeps its previous policy, which the
        // report explains; anything else here would be a defect in the entry.
        assert_eq!(
            last_error_code(),
            ERR_UNSUPPORTED,
            "fluid_set_gpu_mode refused mode {mode} for a reason other than a latch"
        );
    }
    step_fluid(world, id, 3)
}

#[test]
fn a_device_step_agrees_with_the_cpu_reference() {
    // ── The CPU reference: the device path is forbidden outright. ───────────
    let (cpu_world, cpu_id) = fluid_world();
    let cpu_report = arm_fluid_device(cpu_world, cpu_id, MPS_FLUID_GPU_MODE_OFF);
    assert_eq!(
        cpu_report.gpu,
        Bool::FALSE,
        "the reference must not touch a device"
    );
    let cpu = particles(cpu_world, cpu_id);

    // ── The device run: same input, no threshold. ───────────────────────────
    let (gpu_world, gpu_id) = fluid_world();
    let gpu_report = arm_fluid_device(gpu_world, gpu_id, MPS_FLUID_GPU_MODE_AUTO);
    let gpu = particles(gpu_world, gpu_id);

    assert_eq!(
        cpu.len(),
        gpu.len(),
        "both runs have the same particle count"
    );

    if gpu_report.gpu == Bool::FALSE {
        // No library, no adapter, a backend that refused the work, or a latch:
        // the run is the CPU path, and the report already says why. The numbers
        // must then be *identical*, because the same code produced them.
        assert!(
            fluid_reason_is_explained(gpu_report.cpu_reason),
            "the cpu step carries reason {}, which names no real condition",
            gpu_report.cpu_reason
        );
        if device_ready() {
            // A device answered a probe, so "there is no device here" is not an
            // explanation any more: only a latch may keep this fluid on the CPU.
            assert!(
                !fluid_reason_means_no_device(gpu_report.cpu_reason),
                "a device is ready but the fluid step stayed on the cpu with reason {}",
                gpu_report.cpu_reason
            );
        }
        for (expected, actual) in cpu.iter().zip(gpu.iter()) {
            assert_eq!(expected.density, actual.density);
            assert_eq!(expected.position, actual.position);
            assert_eq!(expected.velocity, actual.velocity);
        }
        world_destroy(cpu_world);
        world_destroy(gpu_world);
        return;
    }

    // A device really ran the pair stage, in the host's own precision. The
    // tolerance is tight because nothing is narrowed on the way in or out; the
    // deviation is tracked over density and velocity as well as position, since
    // a symmetric lattice can integrate to unchanged positions on both sides
    // (every force cancels) and positions alone would prove less.
    let mut worst = 0.0_f64;
    for (index, (expected, actual)) in cpu.iter().zip(gpu.iter()).enumerate() {
        worst =
            worst.max((expected.density - actual.density).abs() / expected.density.abs().max(1.0));
        assert!(
            close(expected.density, actual.density),
            "particle {index}: density {} on the cpu, {} on the device (tolerance {PARITY_TOLERANCE})",
            expected.density,
            actual.density
        );
        for axis in 0..3 {
            worst = worst.max(
                (expected.position[axis] - actual.position[axis]).abs()
                    / expected.position[axis].abs().max(1.0),
            );
            assert!(
                close(expected.position[axis], actual.position[axis]),
                "particle {index} axis {axis}: position {} on the cpu, {} on the device \
                 (tolerance {PARITY_TOLERANCE})",
                expected.position[axis],
                actual.position[axis]
            );
            worst = worst.max(
                (expected.velocity[axis] - actual.velocity[axis]).abs()
                    / expected.velocity[axis].abs().max(1.0),
            );
            assert!(
                close(expected.velocity[axis], actual.velocity[axis]),
                "particle {index} axis {axis}: velocity {} on the cpu, {} on the device \
                 (tolerance {PARITY_TOLERANCE})",
                expected.velocity[axis],
                actual.velocity[axis]
            );
        }
    }
    assert!(
        worst.is_finite(),
        "the device report claims work, so every compared number has to be finite"
    );

    world_destroy(cpu_world);
    world_destroy(gpu_world);
}

#[test]
fn two_device_runs_of_the_same_input_are_bit_identical() {
    if !device_ready() {
        // Nothing to say without a device: the determinism claim is about the
        // device path, and the CPU path has its own bit-exactness tests.
        return;
    }

    let (first_world, first_id) = fluid_world();
    let first_report = arm_fluid_device(first_world, first_id, MPS_FLUID_GPU_MODE_AUTO);
    let first = particles(first_world, first_id);

    let (second_world, second_id) = fluid_world();
    let second_report = arm_fluid_device(second_world, second_id, MPS_FLUID_GPU_MODE_AUTO);
    let second = particles(second_world, second_id);

    if first_report.gpu == Bool::FALSE || second_report.gpu == Bool::FALSE {
        // A device was not used, so this test has nothing to compare; the report
        // of the first test already covers that case.
        world_destroy(first_world);
        world_destroy(second_world);
        return;
    }

    for (index, (left, right)) in first.iter().zip(second.iter()).enumerate() {
        assert_eq!(
            left.position, right.position,
            "particle {index} moved differently between two identical device runs"
        );
        assert_eq!(
            left.density, right.density,
            "particle {index} got a different density between two identical device runs"
        );
    }

    world_destroy(first_world);
    world_destroy(second_world);
}

// ── Soft body ────────────────────────────────────────────────────────────────

/// Particles of the parity rope. Eight is the count the soft-pipeline mirror
/// uses; it is enough for the strain limiter to have both ends and an interior.
const ROPE_PARTICLES: u32 = 8;

/// A gravity-free world holding one pinned rope, with the GPU policy and the
/// strain limiter that make the limiter run every step.
///
/// `None` means the GPU policy could not be set at all: another test latched the
/// process-wide switch off first. That is a valid process state (the latch is
/// one-way by design), and the CPU-only reference is the whole test in it.
fn soft_world(mode: u32) -> Option<(*mut WorldHandle, u32)> {
    let world = world_create(Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    });
    assert!(!world.is_null(), "world_create returned null");
    let id = soft_body_build_rope(
        world,
        0.0,
        0.0,
        0.0,
        0.0,
        3.0,
        0.0,
        ROPE_PARTICLES,
        1.0,
        1.0e-6,
        8,
        1,
        1,
        0,
        0,
    );
    assert_ne!(id, u32::MAX, "soft_body_build_rope failed");
    // The other two switches keep the probe defaults; `allow_f32_on_f64` is the
    // reserved word version 2 ignores, so it is passed `Bool::FALSE` rather than
    // pretending the soft stage still has an `f32` admission path. The policy is
    // set before the mode because it shapes the probe, and a probe may happen on
    // the first step.
    assert_eq!(
        soft_pipeline_set_gpu_adapter_policy(world, Bool::FALSE, Bool::TRUE, Bool::FALSE),
        Bool::TRUE,
        "the adapter policy call must be accepted"
    );
    if soft_pipeline_set_gpu_mode(world, mode) != Bool::TRUE {
        // The only documented refusal of a mode is a latch that already closed
        // the GPU path; anything else here would be a defect in the entry.
        assert_eq!(
            last_error_code(),
            ERR_UNSUPPORTED,
            "soft_pipeline_set_gpu_mode refused mode {mode} for a reason other than a latch"
        );
        world_destroy(world);
        return None;
    }
    // No edge threshold: the rope is tiny and the point of the test is the
    // backend, not the dispatch overhead.
    assert_eq!(soft_pipeline_set_gpu_threshold(world, 0), Bool::TRUE);
    // A zero limit folds every stretched edge back to its rest length, which
    // guarantees the limiter has work on every step of a bent rope. One
    // iteration is both the CPU count and the count the host passes to the
    // device, so the two projections are comparable.
    assert_eq!(
        soft_pipeline_set_strain_limit(world, 0.0, 0.5, 1),
        Bool::TRUE
    );
    Some((world, id))
}

/// The run-time positions of every particle of a soft body.
fn soft_particles(world: *const WorldHandle, id: u32) -> Vec<[f64; 3]> {
    let count = soft_body_particle_count(world, id) as usize;
    let mut positions = vec![
        Vec3 {
            x: f64::NAN,
            y: f64::NAN,
            z: f64::NAN,
        };
        count
    ];
    let mut inv_masses = vec![0.0_f64; count];
    let written = soft_body_read_particles(
        world,
        id,
        positions.as_mut_ptr(),
        inv_masses.as_mut_ptr(),
        count as u32,
    );
    assert_eq!(
        written as usize, count,
        "the body must report its particles"
    );
    positions.into_iter().map(|p| [p.x, p.y, p.z]).collect()
}

/// Bend the middle of the rope and step it, so the limiter has an over-limit
/// edge to project on every step.
fn bend_soft_rope(world: *mut WorldHandle, id: u32, steps: usize) {
    for index in 2..6u32 {
        assert_eq!(
            soft_body_apply_particle_impulse(world, id, index, 0.0, 0.0, 1.5),
            Bool::TRUE,
            "the impulse must be accepted"
        );
    }
    for _ in 0..steps {
        world_step(world, 1.0 / 60.0);
    }
}

/// The backend report of the soft pipeline after its last step.
fn soft_backend(world: *const WorldHandle) -> SoftPipelineBackendReport {
    let mut report = SoftPipelineBackendReport::default();
    assert_eq!(
        soft_pipeline_get_backend(world, &mut report),
        Bool::TRUE,
        "the backend report must be readable"
    );
    report
}

#[test]
fn the_soft_strain_limit_never_claims_a_device_that_did_not_run() {
    let Some((reference_world, reference_id)) = soft_world(MPS_SOFT_PIPELINE_GPU_MODE_OFF) else {
        return;
    };
    let Some((device_world, device_id)) = soft_world(MPS_SOFT_PIPELINE_GPU_MODE_AUTO) else {
        world_destroy(reference_world);
        return;
    };

    // Identical work on both worlds: same impulses, same steps. The last step
    // gets a fresh impulse so the limiter has an over-limit edge on it and the
    // report describes a projection, not a settled rope.
    bend_soft_rope(reference_world, reference_id, 20);
    bend_soft_rope(device_world, device_id, 20);
    bend_soft_rope(reference_world, reference_id, 1);
    bend_soft_rope(device_world, device_id, 1);

    let cpu_report = soft_backend(reference_world);
    let report = soft_backend(device_world);
    let cpu = soft_particles(reference_world, reference_id);
    let device = soft_particles(device_world, device_id);
    assert_eq!(cpu.len(), device.len(), "both ropes have every particle");

    // The reference world was told not to touch a device, and it must not have.
    assert_eq!(
        cpu_report.on_gpu,
        Bool::FALSE,
        "a gpu-off world must never report a device projection"
    );
    assert_eq!(cpu_report.has_device, Bool::FALSE);

    if report.on_gpu == Bool::FALSE {
        // The device path did not run. The world asked for `AUTO`, so the reason
        // has to name a real condition: no library, no backend that can run
        // here, no adapter that can execute the f64 kernels, or a latch another
        // test closed.
        assert!(
            matches!(
                report.cpu_reason,
                x if x == MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING
                    || x == MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE
                    || x == MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_PRECISION_MISMATCH
                    || x == MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DISABLED
            ),
            "the cpu projection carries reason {}, which names no real condition",
            report.cpu_reason
        );
        if device_ready() {
            // A device answered an earlier probe, so "there is no device here"
            // is not an explanation any more: only a latch may keep the limiter
            // on the CPU now.
            assert_eq!(
                report.cpu_reason, MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DISABLED,
                "a device is ready, but the soft limiter stayed on the cpu"
            );
        }
        // The CPU reference and the CPU fallback are the same code on the same
        // input, so the claim is bit equality.
        for (index, (expected, actual)) in cpu.iter().zip(device.iter()).enumerate() {
            assert_eq!(
                expected, actual,
                "particle {index} moved differently between the reference and the fallback"
            );
        }
        world_destroy(reference_world);
        world_destroy(device_world);
        return;
    }

    // A device projected the strain limiter. The C entry carries the iteration
    // count and the host passes `1`, which is the CPU count here too, so the two
    // projections are compared with the same `f64` tolerance as the fluid stage.
    assert_eq!(
        report.has_device,
        Bool::TRUE,
        "a device projection must be able to name its device"
    );
    for (index, (expected, actual)) in cpu.iter().zip(device.iter()).enumerate() {
        for axis in 0..3 {
            assert!(
                close(expected[axis], actual[axis]),
                "particle {index} axis {axis}: position {} on the cpu, {} on the device \
                 (tolerance {PARITY_TOLERANCE})",
                expected[axis],
                actual[axis]
            );
        }
    }
    world_destroy(reference_world);
    world_destroy(device_world);
}
