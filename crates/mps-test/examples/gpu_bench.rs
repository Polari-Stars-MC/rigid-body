//! GPU vs CPU timing for the fluid SPH pair stage through the loadable GPU
//! stack (`mps-gpu` -> `mps-vulkan`, f64 contract v2).
//!
//! The free-fall rigid stage has no GPU path in contract v2; the two device
//! stages that exist are the fluid pair stage and the soft-body strain limiter.
//! This example times the fluid stage CPU (GPU mode OFF) against GPU (mode AUTO)
//! for a cubic lattice of `side^3` particles, checks the state parity, and
//! prints the backend report (including the adapter name when a device ran).
//!
//! Run from the workspace root with the dispatcher and backend built and named:
//! `MPS_GPU_LIB=<dir-or-mps-gpu.dll> MPS_GPU_BACKEND_LIB=<dir-or-mps-vulkan.dll> \
//!  cargo run --release -p mps-test --example gpu_bench [side] [steps]`
//! Defaults: side 16 (4096 particles), 120 measured steps, 20 warmup steps.
//! Without the env vars the GPU run falls back to the CPU with a reason code.

use std::ffi::{CStr, c_char};
use std::time::Instant;

use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
use mps_core::rapier::fluid_sph::{
    fluid_add_particle, fluid_create, fluid_get_particle, fluid_particle_count, fluid_step,
};
use mps_core::rapier::particle_pipeline::{
    FluidBackendReport, FluidGpuDetails, MPS_FLUID_BACKEND_GPU, MPS_FLUID_DEVICE_CLASS_DISCRETE,
    MPS_FLUID_DEVICE_CLASS_INTEGRATED, MPS_FLUID_DEVICE_CLASS_SOFTWARE,
    MPS_FLUID_DEVICE_CLASS_UNKNOWN, MPS_FLUID_DEVICE_CLASS_VIRTUAL, MPS_FLUID_GPU_API_CANN,
    MPS_FLUID_GPU_API_CUDA, MPS_FLUID_GPU_API_DX12, MPS_FLUID_GPU_API_METAL,
    MPS_FLUID_GPU_API_OPENCL, MPS_FLUID_GPU_API_OPENGL, MPS_FLUID_GPU_API_VULKAN,
    MPS_FLUID_GPU_MODE_AUTO, MPS_FLUID_GPU_MODE_OFF, MPS_FLUID_PRECISION_F32,
    MPS_FLUID_PRECISION_F64, fluid_copy_cpu_reason, fluid_copy_gpu_driver, fluid_copy_gpu_name,
    fluid_get_backend, fluid_get_gpu_details, fluid_set_gpu_adapter_policy, fluid_set_gpu_mode,
    fluid_set_gpu_threshold,
};
use mps_core::rapier::world::{world_create, world_destroy};

const SPACING: f64 = 0.25;
const SMOOTHING_RADIUS: f64 = 0.5;
const GAS_CONSTANT: f64 = 2000.0;
const REST_DENSITY: f64 = 1000.0;
const VISCOSITY: f64 = 0.05;
const DT: f64 = 1.0 / 60.0;
const DEFAULT_WARMUP: usize = 20;
const DEFAULT_SIDE: usize = 16;
const DEFAULT_STEPS: usize = 120;

struct StepStats {
    mean_ms: f64,
    median_ms: f64,
    max_ms: f64,
    total_ms: f64,
}

fn stats(samples: &mut [u64]) -> StepStats {
    samples.sort_unstable();
    let n = samples.len();
    let total: u64 = samples.iter().sum();
    StepStats {
        mean_ms: total as f64 / n as f64 / 1.0e6,
        median_ms: samples[n / 2] as f64 / 1.0e6,
        max_ms: samples[n - 1] as f64 / 1.0e6,
        total_ms: total as f64 / 1.0e6,
    }
}

fn make_world(side: usize, gpu_mode: u32) -> (*mut WorldHandle, u32) {
    let world = world_create(Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    });
    assert!(!world.is_null(), "world_create failed");
    let id = fluid_create(
        world,
        0.0,
        0.0,
        0.0,
        SMOOTHING_RADIUS,
        GAS_CONSTANT,
        REST_DENSITY,
        VISCOSITY,
        0.0,
    );
    assert_ne!(id, u32::MAX, "fluid_create failed");
    for x in 0..side {
        for y in 0..side {
            for z in 0..side {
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
    if gpu_mode == MPS_FLUID_GPU_MODE_AUTO {
        assert_eq!(
            fluid_set_gpu_adapter_policy(world, id, Bool::FALSE, Bool::TRUE, Bool::FALSE),
            Bool::TRUE,
            "fluid_set_gpu_adapter_policy failed"
        );
        assert_eq!(
            fluid_set_gpu_threshold(world, id, 0),
            Bool::TRUE,
            "fluid_set_gpu_threshold failed"
        );
    }
    assert_eq!(
        fluid_set_gpu_mode(world, id, gpu_mode),
        Bool::TRUE,
        "fluid_set_gpu_mode failed"
    );
    (world, id)
}

fn read_particles(world: *mut WorldHandle, id: u32) -> Vec<[f64; 7]> {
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
            "fluid_get_particle failed"
        );
        out.push([pos.x, pos.y, pos.z, vel.x, vel.y, vel.z, density]);
    }
    out
}

struct RunResult {
    stats: StepStats,
    report: FluidBackendReport,
    particles: Vec<[f64; 7]>,
}

fn run(world: *mut WorldHandle, id: u32, measured_steps: usize, warmup_steps: usize) -> RunResult {
    for _ in 0..warmup_steps {
        assert_eq!(fluid_step(world, id, DT), Bool::TRUE, "warmup step failed");
    }
    let mut samples = Vec::with_capacity(measured_steps);
    for _ in 0..measured_steps {
        let start = Instant::now();
        assert_eq!(fluid_step(world, id, DT), Bool::TRUE, "fluid_step failed");
        samples.push(start.elapsed().as_nanos() as u64);
    }
    let mut report = FluidBackendReport::default();
    assert_eq!(
        fluid_get_backend(world, id, &mut report),
        Bool::TRUE,
        "fluid_get_backend failed"
    );
    let particles = read_particles(world, id);
    RunResult {
        stats: stats(&mut samples),
        report,
        particles,
    }
}

fn copy_text(world: *mut WorldHandle, id: u32, which: &str) -> String {
    let mut buffer = [0_i8; 256];
    let copied = match which {
        "name" => fluid_copy_gpu_name(world, id, buffer.as_mut_ptr() as *mut c_char, 256),
        "driver" => fluid_copy_gpu_driver(world, id, buffer.as_mut_ptr() as *mut c_char, 256),
        _ => fluid_copy_cpu_reason(world, id, buffer.as_mut_ptr() as *mut c_char, 256),
    };
    if copied == 0 {
        return "(unavailable)".to_string();
    }
    let capacity = buffer.len().min(copied as usize);
    unsafe { CStr::from_ptr(buffer.as_ptr()) }
        .to_string_lossy()
        .chars()
        .take(capacity.saturating_sub(1))
        .collect()
}

fn api_name(code: u32) -> &'static str {
    match code {
        MPS_FLUID_GPU_API_VULKAN => "Vulkan",
        MPS_FLUID_GPU_API_DX12 => "DX12",
        MPS_FLUID_GPU_API_METAL => "Metal",
        MPS_FLUID_GPU_API_OPENGL => "OpenGL",
        MPS_FLUID_GPU_API_CUDA => "CUDA",
        MPS_FLUID_GPU_API_CANN => "CANN",
        MPS_FLUID_GPU_API_OPENCL => "OpenCL",
        _ => "unknown",
    }
}

fn class_name(code: u32) -> &'static str {
    match code {
        MPS_FLUID_DEVICE_CLASS_DISCRETE => "discrete",
        MPS_FLUID_DEVICE_CLASS_INTEGRATED => "integrated",
        MPS_FLUID_DEVICE_CLASS_VIRTUAL => "virtual",
        MPS_FLUID_DEVICE_CLASS_SOFTWARE => "software",
        MPS_FLUID_DEVICE_CLASS_UNKNOWN => "unknown",
        _ => "unknown",
    }
}

fn describe(world: *mut WorldHandle, id: u32, report: &FluidBackendReport) -> String {
    if report.gpu == Bool::FALSE {
        return format!(
            "cpu fallback reason {} \"{}\"",
            report.cpu_reason,
            copy_text(world, id, "reason")
        );
    }
    let mut details = FluidGpuDetails::default();
    if fluid_get_gpu_details(world, id, &mut details) != Bool::TRUE {
        return "gpu=TRUE but fluid_get_gpu_details failed".to_string();
    }
    format!(
        "gpu=TRUE backend {} api {} class {} vendor 0x{:04x} precision {} workgroup {} adapter \"{}\" driver \"{}\"",
        report.backend,
        api_name(details.api),
        class_name(details.device_class),
        details.vendor,
        if details.precision == MPS_FLUID_PRECISION_F64 {
            "f64"
        } else if details.precision == MPS_FLUID_PRECISION_F32 {
            "f32"
        } else {
            "unknown"
        },
        details.workgroup_size,
        copy_text(world, id, "name"),
        copy_text(world, id, "driver")
    )
}

fn max_relative_difference(a: &[[f64; 7]], b: &[[f64; 7]]) -> f64 {
    let mut worst = 0.0_f64;
    for (pa, pb) in a.iter().zip(b.iter()) {
        for axis in 0..7 {
            worst = worst.max((pa[axis] - pb[axis]).abs() / pa[axis].abs().max(1.0));
        }
    }
    worst
}

fn main() {
    let mut args = std::env::args().skip(1);
    let side: usize = args
        .next()
        .and_then(|value| value.parse().ok())
        .unwrap_or(DEFAULT_SIDE);
    let steps: usize = args
        .next()
        .and_then(|value| value.parse().ok())
        .unwrap_or(DEFAULT_STEPS);
    let warmup: usize = args
        .next()
        .and_then(|value| value.parse().ok())
        .unwrap_or(DEFAULT_WARMUP);
    let particles = side * side * side;
    assert!(
        particles > 0 && steps > 0,
        "side and steps must be positive"
    );

    println!(
        "MPS fluid GPU benchmark: side {side} = {particles} particles, spacing {SPACING} m, \
         smoothing radius {SMOOTHING_RADIUS} m, gas {GAS_CONSTANT}, rest density {REST_DENSITY}, \
         viscosity {VISCOSITY}, dt {DT:.6} s, warmup {warmup} steps, measured {steps} steps"
    );

    let (cpu_world, cpu_fluid) = make_world(side, MPS_FLUID_GPU_MODE_OFF);
    let cpu = run(cpu_world, cpu_fluid, steps, warmup);
    println!(
        "CPU (mode OFF): step mean {:.3} ms, median {:.3} ms, max {:.3} ms, total {:.3} s; backend gpu={}",
        cpu.stats.mean_ms,
        cpu.stats.median_ms,
        cpu.stats.max_ms,
        cpu.stats.total_ms / 1.0e3,
        if cpu.report.gpu == Bool::TRUE {
            "TRUE"
        } else {
            "FALSE"
        }
    );

    let (gpu_world, gpu_fluid) = make_world(side, MPS_FLUID_GPU_MODE_AUTO);
    let gpu = run(gpu_world, gpu_fluid, steps, warmup);
    println!(
        "GPU (mode AUTO): step mean {:.3} ms, median {:.3} ms, max {:.3} ms, total {:.3} s; {}",
        gpu.stats.mean_ms,
        gpu.stats.median_ms,
        gpu.stats.max_ms,
        gpu.stats.total_ms / 1.0e3,
        describe(gpu_world, gpu_fluid, &gpu.report)
    );
    println!(
        "backend code {} (GPU = {})",
        gpu.report.backend, MPS_FLUID_BACKEND_GPU
    );

    let worst = max_relative_difference(&cpu.particles, &gpu.particles);
    let tolerance = 1.0e-12_f64;
    println!(
        "state parity: {} particles, max relative difference {worst:.3e} (tolerance {tolerance:.0e}) -> {}",
        cpu.particles.len(),
        if worst <= tolerance { "OK" } else { "FAIL" }
    );
    if cpu.report.gpu == Bool::TRUE || gpu.report.gpu == Bool::TRUE {
        println!(
            "speedup (CPU mean / GPU mean): {:.2}x",
            cpu.stats.mean_ms / gpu.stats.mean_ms.max(f64::MIN_POSITIVE)
        );
    } else {
        println!("speedup: GPU did not run (CPU fallback)");
    }

    world_destroy(cpu_world);
    world_destroy(gpu_world);
}
