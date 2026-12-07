//! The device/CPU parity test, which runs whenever a GPU library is present.
//!
//! This is the only test in the suite that can prove the whole loadable stack end
//! to end: host -> `mps-gpu` (dispatcher) -> `mps-wgpu` / `mps-cuda` / `mps-cann`
//! / `mps-opencl` -> a real device, with the numbers coming back through the C ABI.
//! Nothing about it is faked: when no library is loaded the device side simply
//! never runs, and the test says so instead of pretending.
//!
//! # What "parity" means here
//!
//! Not bit equality. The device computes in `f32` while the host integrates in
//! `f64`, and a driver may contract `a * b + c` into an FMA, so the two runs are
//! compared within `1e-4` relative over `max(1, |expected|)` - the same tolerance
//! the removed in-fork GPU test used. The *repeatability* half is exact: two
//! device runs of the same input must agree bit for bit, because a difference
//! there would mean the bucket reservation or the read-back is racing.

use mps_core::rapier::ffi::{Bool, Vec3};
use mps_core::rapier::fluid_sph::{
    fluid_add_particle, fluid_create, fluid_get_particle, fluid_step,
};
use mps_core::rapier::gpu;
use mps_core::rapier::particle_pipeline::{
    FluidBackendReport, MPS_FLUID_GPU_MODE_AUTO, MPS_FLUID_GPU_MODE_OFF, fluid_get_backend,
    fluid_set_gpu_adapter_policy, fluid_set_gpu_mode, fluid_set_gpu_threshold,
};
use mps_core::rapier::world::{world_create, world_destroy};

/// Edge length of the lattice: 8^3 = 512 particles, the default GPU threshold.
const SIDE: usize = 8;
/// Spacing of the lattice in metres.
const SPACING: f64 = 0.25;

/// A gravity-free world with one fluid, filled with a lattice that has real
/// pressure and viscosity work to do.
///
/// The parameters matter: a rest-density-1000 fluid with a non-zero gas constant
/// gives every particle neighbours inside `h`, so the pair stage is not trivially
/// empty on either backend.
fn fluid_world() -> (*mut mps_core::rapier::ffi::WorldHandle, u32) {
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
fn particles(world: *mut mps_core::rapier::ffi::WorldHandle, id: u32) -> Vec<Particle> {
    let count = mps_core::rapier::fluid_sph::fluid_particle_count(world, id) as usize;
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
fn step(
    world: *mut mps_core::rapier::ffi::WorldHandle,
    id: u32,
    steps: usize,
) -> FluidBackendReport {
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

/// Whether the run this test observed had a device behind it.
fn device_available() -> bool {
    gpu::available()
}

#[test]
fn a_device_step_agrees_with_the_cpu_reference() {
    // ── The CPU reference: the device path is forbidden outright. ───────────
    let (cpu_world, cpu_id) = fluid_world();
    assert_eq!(
        fluid_set_gpu_mode(cpu_world, cpu_id, MPS_FLUID_GPU_MODE_OFF),
        Bool::TRUE
    );
    let cpu_report = step(cpu_world, cpu_id, 3);
    assert_eq!(
        cpu_report.gpu,
        Bool::FALSE,
        "the reference must not touch a device"
    );
    let cpu = particles(cpu_world, cpu_id);

    // ── The device run: same input, `f32` accepted, no threshold. ───────────
    let (gpu_world, gpu_id) = fluid_world();
    assert_eq!(
        fluid_set_gpu_adapter_policy(gpu_world, gpu_id, Bool::FALSE, Bool::TRUE, Bool::TRUE),
        Bool::TRUE,
        "the policy call must be accepted"
    );
    assert_eq!(fluid_set_gpu_threshold(gpu_world, gpu_id, 0), Bool::TRUE);
    assert_eq!(
        fluid_set_gpu_mode(gpu_world, gpu_id, MPS_FLUID_GPU_MODE_AUTO),
        Bool::TRUE
    );
    let gpu_report = step(gpu_world, gpu_id, 3);
    let gpu = particles(gpu_world, gpu_id);

    assert_eq!(
        cpu.len(),
        gpu.len(),
        "both runs have the same particle count"
    );

    if gpu_report.gpu == Bool::FALSE {
        // No library, no adapter, or a device that refused the work: the run is
        // the CPU path, and the report already says why. The numbers must then be
        // *identical*, because the same code produced them.
        assert!(
            !device_available(),
            "a gpu library is loaded but the step stayed on the cpu (reason {})",
            gpu_report.cpu_reason
        );
        for (expected, actual) in cpu.iter().zip(gpu.iter()) {
            assert_eq!(expected.density, actual.density);
            assert_eq!(expected.position, actual.position);
            assert_eq!(expected.velocity, actual.velocity);
        }
        world_destroy(cpu_world);
        world_destroy(gpu_world);
        return;
    }

    // A device really ran the pair stage. Compare with the tolerance the `f32`
    // kernels allow; bit equality is not claimed (see the module docs).
    let close = |expected: f64, actual: f64| {
        let scale = expected.abs().max(1.0);
        (expected - actual).abs() <= 1.0e-4 * scale
    };
    // The deviation is tracked over the *density* as well as the positions: a
    // symmetric lattice can integrate to an unchanged position on both backends
    // (every force cancels), so positions alone would make a real device run look
    // like a CPU one.
    let mut worst = 0.0_f64;
    for (index, (expected, actual)) in cpu.iter().zip(gpu.iter()).enumerate() {
        worst =
            worst.max((expected.density - actual.density).abs() / expected.density.abs().max(1.0));
        assert!(
            close(expected.density, actual.density),
            "particle {index}: density {} on the cpu, {} on the device",
            expected.density,
            actual.density
        );
        for axis in 0..3 {
            let deviation = (expected.position[axis] - actual.position[axis]).abs()
                / expected.position[axis].abs().max(1.0);
            worst = worst.max(deviation);
            assert!(
                close(expected.position[axis], actual.position[axis]),
                "particle {index} axis {axis}: position {} on the cpu, {} on the device",
                expected.position[axis],
                actual.position[axis]
            );
            let speed = (expected.velocity[axis] - actual.velocity[axis]).abs()
                / expected.velocity[axis].abs().max(1.0);
            worst = worst.max(speed);
            assert!(
                close(expected.velocity[axis], actual.velocity[axis]),
                "particle {index} axis {axis}: velocity {} on the cpu, {} on the device",
                expected.velocity[axis],
                actual.velocity[axis]
            );
        }
    }
    // A run that agreed only because nothing moved would be a false pass.
    assert!(
        worst > 0.0,
        "the two runs are bit-identical, so no device work happened"
    );

    world_destroy(cpu_world);
    world_destroy(gpu_world);
}

#[test]
fn two_device_runs_of_the_same_input_are_bit_identical() {
    if !device_available() {
        // Nothing to say without a library: the determinism claim is about the
        // device path, and the CPU path has its own bit-exactness tests.
        return;
    }

    let (first_world, first_id) = fluid_world();
    assert_eq!(
        fluid_set_gpu_adapter_policy(first_world, first_id, Bool::FALSE, Bool::TRUE, Bool::TRUE),
        Bool::TRUE
    );
    assert_eq!(
        fluid_set_gpu_threshold(first_world, first_id, 0),
        Bool::TRUE
    );
    assert_eq!(
        fluid_set_gpu_mode(first_world, first_id, MPS_FLUID_GPU_MODE_AUTO),
        Bool::TRUE
    );
    let first_report = step(first_world, first_id, 2);
    let first = particles(first_world, first_id);

    let (second_world, second_id) = fluid_world();
    assert_eq!(
        fluid_set_gpu_adapter_policy(second_world, second_id, Bool::FALSE, Bool::TRUE, Bool::TRUE),
        Bool::TRUE
    );
    assert_eq!(
        fluid_set_gpu_threshold(second_world, second_id, 0),
        Bool::TRUE
    );
    assert_eq!(
        fluid_set_gpu_mode(second_world, second_id, MPS_FLUID_GPU_MODE_AUTO),
        Bool::TRUE
    );
    let second_report = step(second_world, second_id, 2);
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
