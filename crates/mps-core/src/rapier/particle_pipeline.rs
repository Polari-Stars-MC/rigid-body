//! Heterogeneous particle-pipeline FFI boundary.
//!
//! Every SPH fluid of this project runs on the vendored fork's
//! `rapier3d::dynamics::particle_pipeline`: structure-of-arrays storage, 4/8-wide
//! explicit SIMD kernels, a push/pop pair stage (`StackMode::PerParticle` or
//! `StackMode::PerCell`), a cell-ordered one-dimensional streaming layout, a set
//! of persistent force fields, and an optional wgpu backend. [`fluid_sph`] holds
//! the entries that existed before that pipeline (create, add, read, step,
//! collision coupling) and keeps them unchanged; this module is the surface of
//! the pipeline itself, so a host can select the stages and observe what the last
//! step did.
//!
//! Three contracts hold for every entry here:
//!
//! * additive only: no published name or parameter of [`fluid_sph`] changes;
//! * settings are written into `FluidWorld::pipeline_settings`, which
//!   `FluidWorld::step` re-reads on every step, so a change applies from the next
//!   `fluid_step` / `world_step` and never touches the particle data;
//! * every entry reports through the thread-local error slot (`ERR_NOT_FOUND`
//!   for an unknown fluid id, `ERR_NULL_POINTER` for a required null output,
//!   `ERR_INVALID_ARGUMENT` for an out-of-range enumerator or a non-finite
//!   scalar, `ERR_UNSUPPORTED` for a state that the ABI cannot satisfy, e.g.
//!   re-enabling a GPU path that a latch already closed).
//!
//! The GPU switch has four levels, and only the first is reversible:
//!
//! | entry | scope | reversible |
//! | --- | --- | --- |
//! | `fluid_set_gpu_mode` | one fluid, this run | yes |
//! | `fluid_disable_gpu` | one fluid, rest of its life | no |
//! | `world_disable_fluid_gpu` | every fluid of a world, including later ones | no |
//! | `particle_pipeline_disable_gpu_globally` | the whole process | no |
//!
//! `RAPIER_GPU` does the same from the environment. A build without the `gpu`
//! cargo feature still answers every entry: the backend report then names
//! `MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED` and the step runs on the CPU.
//!
//! [`fluid_sph`]: crate::rapier::fluid_sph

use std::os::raw::c_char;

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_UNSUPPORTED, clear_error, ffi_guard,
    set_error,
};
use crate::rapier::ffi::types::{world_mut, world_ref};
use crate::rapier::ffi::{Bool, Vec3, WorldHandle, vec3_finite, vec3_from_rapier, vec3_to_rapier};
use rapier3d::prelude::fluid::FluidWorld;
use rapier3d::prelude::particle_pipeline::{
    BackendKind, DeviceClass, ForceFieldId, ForceFieldKind, ForcePersistence, GPU_DISABLE_ENV,
    GpuBackend, GpuMode, GpuPrecision, GpuUnavailable, ParticleBackend, SIMD_AVAILABLE, StackMode,
    disable_gpu_globally, gpu_globally_disabled, lane_width, parse_gpu_disable_env,
};

// ── Enumerators of the ABI ──────────────────────────────────────────────

/// Pair-stage traversal: one stack per particle (gather pass pushes the 27
/// neighbourhood cell slots, force pass pops them).
pub const MPS_FLUID_STACK_MODE_PER_PARTICLE: u32 = 0;
/// Pair-stage traversal: one parallel stack per cell (each particle is pushed
/// once, then popped to emit its pairs).
pub const MPS_FLUID_STACK_MODE_PER_CELL: u32 = 1;

/// GPU policy: probe a device when the build and the machine have one.
pub const MPS_FLUID_GPU_MODE_AUTO: u32 = 0;
/// GPU policy: never load a driver, never probe, never fall back to the GPU.
pub const MPS_FLUID_GPU_MODE_OFF: u32 = 1;

/// The last step ran on a GPU, so the `MPS_FLUID_GPU_UNAVAILABLE_*` codes do not
/// apply.
pub const MPS_FLUID_GPU_OK: u32 = 0;
/// GPU compute is disabled by the switch or by one of the latches.
pub const MPS_FLUID_GPU_UNAVAILABLE_DISABLED: u32 = 1;
/// This library was built without the `gpu` cargo feature.
pub const MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED: u32 = 2;
/// No adapter matched the configured policy.
pub const MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER: u32 = 3;
/// The platform cannot host a compute device.
pub const MPS_FLUID_GPU_UNAVAILABLE_UNSUPPORTED_PLATFORM: u32 = 4;
/// The `f64` build refused an `f32`-only device.
pub const MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH: u32 = 5;
/// Adapter or device initialisation failed.
pub const MPS_FLUID_GPU_UNAVAILABLE_INIT_FAILED: u32 = 6;
/// The device was lost, or a submission failed, after initialisation.
pub const MPS_FLUID_GPU_UNAVAILABLE_DEVICE_LOST: u32 = 7;
/// The cloud is below the configured `min_particles_for_gpu` threshold.
pub const MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES: u32 = 8;
/// The step needs more GPU working memory than the configured pair budget.
pub const MPS_FLUID_GPU_UNAVAILABLE_BUDGET_EXCEEDED: u32 = 9;
/// No GPU library is loaded: absent, unloadable, or rejected by the loader. This is
/// what a build without a GPU deployment reports; 2 keeps its old meaning (`no GPU
/// support compiled in`) and is never produced any more.
pub const MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING: u32 = 10;
/// A GPU library is loaded but this backend cannot run here: no driver, no CUDA
/// runtime, an unsupported device.
pub const MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE: u32 = 11;

/// Scalar CPU code, one thread.
pub const MPS_FLUID_BACKEND_CPU_SCALAR: u32 = 0;
/// Explicitly vectorised CPU code (4- or 8-wide lanes).
pub const MPS_FLUID_BACKEND_CPU_SIMD: u32 = 1;
/// CPU code parallelised over the worker threads.
pub const MPS_FLUID_BACKEND_CPU_PARALLEL: u32 = 2;
/// wgpu compute on a GPU adapter.
pub const MPS_FLUID_BACKEND_GPU: u32 = 3;

/// Vulkan.
pub const MPS_FLUID_GPU_API_VULKAN: u32 = 0;
/// Direct3D 12. Published; no backend reports it.
pub const MPS_FLUID_GPU_API_DX12: u32 = 1;
/// Metal. Published; no backend reports it.
pub const MPS_FLUID_GPU_API_METAL: u32 = 2;
/// OpenGL / OpenGL ES. Published; no backend reports it.
pub const MPS_FLUID_GPU_API_OPENGL: u32 = 3;
/// CUDA. Published; no backend reports it.
pub const MPS_FLUID_GPU_API_CUDA: u32 = 4;
/// CANN (Ascend NPU). Published; no backend reports it.
pub const MPS_FLUID_GPU_API_CANN: u32 = 5;
/// OpenCL. Published; no backend reports it.
pub const MPS_FLUID_GPU_API_OPENCL: u32 = 6;

/// A discrete GPU with its own memory.
pub const MPS_FLUID_DEVICE_CLASS_DISCRETE: u32 = 0;
/// A GPU sharing system memory.
pub const MPS_FLUID_DEVICE_CLASS_INTEGRATED: u32 = 1;
/// A GPU exposed by a virtualisation or remote-desktop layer.
pub const MPS_FLUID_DEVICE_CLASS_VIRTUAL: u32 = 2;
/// A CPU implementation of the graphics API (WARP, lavapipe, SwiftShader).
pub const MPS_FLUID_DEVICE_CLASS_SOFTWARE: u32 = 3;
/// The API did not report a class.
pub const MPS_FLUID_DEVICE_CLASS_UNKNOWN: u32 = 4;

/// The kernels run in 32-bit floats.
pub const MPS_FLUID_PRECISION_F32: u32 = 0;
/// The kernels run in 64-bit floats (reserved: no stock WebGPU device offers it).
pub const MPS_FLUID_PRECISION_F64: u32 = 1;

/// SoA attribute selector: world-space positions (vector).
pub const MPS_FLUID_SOA_POSITION: u32 = 0;
/// SoA attribute selector: velocities (vector).
pub const MPS_FLUID_SOA_VELOCITY: u32 = 1;
/// SoA attribute selector: acceleration of the last step (vector).
pub const MPS_FLUID_SOA_ACCELERATION: u32 = 2;
/// SoA attribute selector: masses (scalar).
pub const MPS_FLUID_SOA_MASS: u32 = 3;
/// SoA attribute selector: SPH density of the last step (scalar).
pub const MPS_FLUID_SOA_DENSITY: u32 = 4;
/// SoA attribute selector: SPH pressure of the last step (scalar).
pub const MPS_FLUID_SOA_PRESSURE: u32 = 5;

// ── Report structures ───────────────────────────────────────────────────

/// What the last step of one fluid did.
///
/// Every count is `u64` rather than `usize` so the layout is the same on a
/// 32-bit and a 64-bit host.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct FluidPipelineStats {
    /// Particles simulated by the last step.
    pub particles: u64,
    /// Unordered neighbour pairs the force kernel visited.
    pub pairs: u64,
    /// Stack pushes of the last step.
    pub stack_pushes: u64,
    /// Stack pops of the last step.
    pub stack_pops: u64,
    /// Stack slots that spilled into the overflow stack.
    ///
    /// Reserved and always `0` in the current fork: the pop path does not spill
    /// yet, so the field exists for the ABI's forward compatibility only.
    pub stack_overflows: u64,
    /// Occupied grid cells.
    pub cells: u64,
    /// Work items the parallel queue distributed (cells or particles).
    pub work_items: u64,
    /// Threads (CPU) or workgroups (GPU) that participated.
    pub lanes: u64,
    /// Neighbour pair evaluations, i.e. kernel calls.
    pub kernel_invocations: u64,
    /// Backend of the last step, one of [`MPS_FLUID_BACKEND_CPU_SCALAR`],
    /// [`MPS_FLUID_BACKEND_CPU_SIMD`], [`MPS_FLUID_BACKEND_CPU_PARALLEL`] or
    /// [`MPS_FLUID_BACKEND_GPU`].
    pub backend: u32,
    /// `Bool::TRUE` when the last step ran on a GPU.
    pub gpu: Bool,
}

/// Where the last step of one fluid ran, and why it did not run on a GPU.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct FluidBackendReport {
    /// Backend of the last step (same values as [`FluidPipelineStats::backend`]).
    pub backend: u32,
    /// `Bool::TRUE` when the last step ran on a GPU.
    pub gpu: Bool,
    /// Why it did not run on a GPU: [`MPS_FLUID_GPU_OK`] when it did,
    /// otherwise one of the `MPS_FLUID_GPU_UNAVAILABLE_*` codes.
    pub cpu_reason: u32,
    /// `Bool::TRUE` when a device identity is available, i.e.
    /// [`fluid_get_gpu_details`] and the two name copies succeed.
    pub has_device: Bool,
}

/// Identity and precision of the GPU a fluid currently runs on.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct FluidGpuDetails {
    /// Graphics API, one of `MPS_FLUID_GPU_API_*`.
    pub api: u32,
    /// Adapter class, one of `MPS_FLUID_DEVICE_CLASS_*`.
    pub device_class: u32,
    /// PCI/USB vendor id (`0x10DE` = NVIDIA, `0x1002` = AMD, `0x8086` = Intel).
    pub vendor: u32,
    /// Kernel precision, [`MPS_FLUID_PRECISION_F32`] or
    /// [`MPS_FLUID_PRECISION_F64`].
    pub precision: u32,
    /// Compute workgroup size the kernels were compiled with.
    pub workgroup_size: u32,
    /// Bytes [`fluid_copy_gpu_name`] needs, including the terminating NUL.
    pub name_bytes: u32,
    /// Bytes [`fluid_copy_gpu_driver`] needs, including the terminating NUL.
    pub driver_bytes: u32,
}

// ── Internal helpers ────────────────────────────────────────────────────

/// Resolve a fluid id with shared access, reporting `ERR_NOT_FOUND`.
fn fluid_ref<'a>(world: &'a WorldHandle, id: u32, message: &'static str) -> Option<&'a FluidWorld> {
    match world.inner.fluids.get(id as usize) {
        Some(fluid) => Some(fluid),
        None => {
            set_error(ERR_NOT_FOUND, message);
            None
        }
    }
}

/// Resolve a fluid id with exclusive access, reporting `ERR_NOT_FOUND`.
fn fluid_mut<'a>(
    world: &'a mut WorldHandle,
    id: u32,
    message: &'static str,
) -> Option<&'a mut FluidWorld> {
    match world.inner.fluids.get_mut(id as usize) {
        Some(fluid) => Some(fluid),
        None => {
            set_error(ERR_NOT_FOUND, message);
            None
        }
    }
}

/// `true` when a latch already closed the GPU path of this fluid.
///
/// The per-world latch, the per-fluid latch, the process-wide latch and
/// `RAPIER_GPU` all count: re-enabling the GPU is only possible when none of them
/// is set, which is what makes each of them one-way.
fn gpu_latched(world: &WorldHandle, id: u32) -> bool {
    if world.inner.fluid_gpu_world_disabled || world.inner.fluid_gpu_latched.contains(&id) {
        return true;
    }
    if gpu_globally_disabled() {
        return true;
    }
    parse_gpu_disable_env(std::env::var(GPU_DISABLE_ENV).ok().as_deref())
}

fn stack_mode_from_u32(mode: u32) -> Option<StackMode> {
    match mode {
        MPS_FLUID_STACK_MODE_PER_PARTICLE => Some(StackMode::PerParticle),
        MPS_FLUID_STACK_MODE_PER_CELL => Some(StackMode::PerCell),
        _ => None,
    }
}

fn stack_mode_to_u32(mode: StackMode) -> u32 {
    match mode {
        StackMode::PerParticle => MPS_FLUID_STACK_MODE_PER_PARTICLE,
        StackMode::PerCell => MPS_FLUID_STACK_MODE_PER_CELL,
    }
}

fn backend_kind_to_u32(kind: BackendKind) -> u32 {
    match kind {
        BackendKind::CpuScalar => MPS_FLUID_BACKEND_CPU_SCALAR,
        BackendKind::CpuSimd => MPS_FLUID_BACKEND_CPU_SIMD,
        BackendKind::CpuParallel => MPS_FLUID_BACKEND_CPU_PARALLEL,
        BackendKind::Gpu => MPS_FLUID_BACKEND_GPU,
    }
}

fn gpu_unavailable_to_u32(reason: &GpuUnavailable) -> u32 {
    match reason {
        GpuUnavailable::Disabled => MPS_FLUID_GPU_UNAVAILABLE_DISABLED,
        GpuUnavailable::FeatureNotEnabled => MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED,
        GpuUnavailable::NoAdapter => MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER,
        GpuUnavailable::LibraryMissing => MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING,
        GpuUnavailable::BackendUnavailable => MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE,
        GpuUnavailable::PrecisionMismatch => MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH,
        GpuUnavailable::InitFailed(_) => MPS_FLUID_GPU_UNAVAILABLE_INIT_FAILED,
        GpuUnavailable::DeviceLost(_) => MPS_FLUID_GPU_UNAVAILABLE_DEVICE_LOST,
        GpuUnavailable::TooFewParticles => MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES,
        GpuUnavailable::BudgetExceeded(_) => MPS_FLUID_GPU_UNAVAILABLE_BUDGET_EXCEEDED,
    }
}

fn gpu_api_to_u32(api: GpuBackend) -> u32 {
    match api {
        GpuBackend::Vulkan => MPS_FLUID_GPU_API_VULKAN,
        GpuBackend::Dx12 => MPS_FLUID_GPU_API_DX12,
        GpuBackend::Metal => MPS_FLUID_GPU_API_METAL,
        GpuBackend::Gl => MPS_FLUID_GPU_API_OPENGL,
        GpuBackend::Cuda => MPS_FLUID_GPU_API_CUDA,
        GpuBackend::Cann => MPS_FLUID_GPU_API_CANN,
        GpuBackend::OpenCl => MPS_FLUID_GPU_API_OPENCL,
    }
}

fn device_class_to_u32(class: DeviceClass) -> u32 {
    match class {
        DeviceClass::Discrete => MPS_FLUID_DEVICE_CLASS_DISCRETE,
        DeviceClass::Integrated => MPS_FLUID_DEVICE_CLASS_INTEGRATED,
        DeviceClass::Virtual => MPS_FLUID_DEVICE_CLASS_VIRTUAL,
        DeviceClass::Software => MPS_FLUID_DEVICE_CLASS_SOFTWARE,
        DeviceClass::Unknown => MPS_FLUID_DEVICE_CLASS_UNKNOWN,
    }
}

fn precision_to_u32(precision: GpuPrecision) -> u32 {
    match precision {
        GpuPrecision::F32 => MPS_FLUID_PRECISION_F32,
        GpuPrecision::F64 => MPS_FLUID_PRECISION_F64,
    }
}

fn persistence_from_bool(persistent: Bool) -> ForcePersistence {
    if persistent == Bool::TRUE {
        ForcePersistence::Persistent
    } else {
        ForcePersistence::Transient
    }
}

/// Copy `value` as a NUL-terminated string into `buf`, returning the byte count
/// the caller needs including the terminating NUL.
///
/// A short buffer is truncated (and still terminated); a null buffer or a zero
/// capacity only reports the required size, which is how a host sizes its buffer
/// without a second entry point.
fn copy_c_string(value: &str, buf: *mut c_char, capacity: u32) -> u32 {
    let bytes = value.as_bytes();
    let needed = bytes.len() as u32 + 1;
    if !buf.is_null() && capacity > 0 {
        let room = capacity as usize;
        let count = bytes.len().min(room - 1);
        // SAFETY: the caller contract of every entry using this helper is that
        // `buf` is writable for `capacity` bytes, and `count < room`.
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr() as *const c_char, buf, count);
            *buf.add(count) = 0;
        }
    }
    needed
}

/// The device identity of a fluid, when its last step ran on a GPU.
///
/// Returns `Err` with the error already reported when there is no device.
fn gpu_details(fluid: &FluidWorld) -> Result<rapier3d::prelude::particle_pipeline::GpuInfo, ()> {
    match fluid.backend().gpu_info() {
        Some(info) => Ok(info.clone()),
        None => {
            set_error(
                ERR_UNSUPPORTED,
                "the last fluid step did not run on a gpu, so it has no device identity",
            );
            Err(())
        }
    }
}

// ── Settings: stack mode, SIMD, parallelism, limits ─────────────────────

/// Select the pair-stage traversal mode of one fluid.
///
/// `mode` is [`MPS_FLUID_STACK_MODE_PER_PARTICLE`] (one stack per particle; the
/// gather pass pushes the 27 neighbourhood cell slots and the force pass pops
/// them) or [`MPS_FLUID_STACK_MODE_PER_CELL`] (one parallel stack per cell, each
/// particle pushed once). Both modes produce the same physics — each pair
/// contributes to both of its particles exactly once, in a fixed order — and
/// differ only in which thread does the work and how often a cell list is
/// re-read.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_set_stack_mode(world: *mut WorldHandle, id: u32, mode: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_set_stack_mode: world is null");
            return Bool::FALSE;
        };
        let Some(stack_mode) = stack_mode_from_u32(mode) else {
            set_error(ERR_INVALID_ARGUMENT, "fluid_set_stack_mode: unknown mode");
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_mut(world, id, "fluid_set_stack_mode: unknown fluid id") else {
            return Bool::FALSE;
        };
        fluid.pipeline_settings.options.stack_mode = stack_mode;
        clear_error();
        Bool::TRUE
    })
}

/// Read back the pair-stage traversal mode of one fluid
/// (`u32::MAX` for an unknown id).
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_get_stack_mode(world: *const WorldHandle, id: u32) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_get_stack_mode: world is null");
            return u32::MAX;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_get_stack_mode: unknown fluid id") else {
            return u32::MAX;
        };
        clear_error();
        stack_mode_to_u32(fluid.pipeline_settings.options.stack_mode)
    })
}

/// Set every per-step kernel option of one fluid at once.
///
/// * `stack_mode` — as [`fluid_set_stack_mode`].
/// * `cpu_simd` — use the explicit 4/8-wide kernels on the CPU path (default on).
/// * `cpu_parallel` — distribute the CPU pair stage over the worker threads
///   (default on); the result is bit-identical either way.
/// * `skip_containment` — skip the per-step non-finite sweep. Only for trusted
///   input: with it set, a `NaN` that enters the cloud is not quarantined.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_set_step_options(
    world: *mut WorldHandle,
    id: u32,
    stack_mode: u32,
    cpu_simd: Bool,
    cpu_parallel: Bool,
    skip_containment: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_set_step_options: world is null");
            return Bool::FALSE;
        };
        let Some(mode) = stack_mode_from_u32(stack_mode) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "fluid_set_step_options: unknown stack mode",
            );
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_mut(world, id, "fluid_set_step_options: unknown fluid id") else {
            return Bool::FALSE;
        };
        let options = &mut fluid.pipeline_settings.options;
        options.stack_mode = mode;
        options.cpu_simd = cpu_simd == Bool::TRUE;
        options.cpu_parallel = cpu_parallel == Bool::TRUE;
        options.skip_containment = skip_containment == Bool::TRUE;
        clear_error();
        Bool::TRUE
    })
}

/// Set the structural limits of one fluid's pipeline.
///
/// * `max_particles` — hard cap on the cloud size (any backend); `0` means "no
///   cap". A step whose cloud exceeds the cap is skipped instead of allocating.
/// * `max_cells_per_axis` — grid clamp per axis, so a single escaping particle
///   cannot allocate a huge grid. Must be `> 0`.
/// * `max_cells` — total grid cell cap. Must be `> 0`.
/// * `max_pairs` — pair-list cap of one step (one of the two GPU budget inputs).
///   Must be `> 0`.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_set_pipeline_limits(
    world: *mut WorldHandle,
    id: u32,
    max_particles: u32,
    max_cells_per_axis: u32,
    max_cells: u32,
    max_pairs: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_set_pipeline_limits: world is null");
            return Bool::FALSE;
        };
        if max_cells_per_axis == 0 || max_cells == 0 || max_pairs == 0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "fluid_set_pipeline_limits: a zero cell or pair limit cannot be honoured",
            );
            return Bool::FALSE;
        }
        let Some(fluid) = fluid_mut(world, id, "fluid_set_pipeline_limits: unknown fluid id")
        else {
            return Bool::FALSE;
        };
        let limits = &mut fluid.pipeline_settings.limits;
        limits.max_particles = max_particles as usize;
        limits.max_cells_per_axis = max_cells_per_axis;
        limits.max_cells = max_cells;
        limits.max_pairs = max_pairs;
        clear_error();
        Bool::TRUE
    })
}

// ── GPU switch and latches ──────────────────────────────────────────────

/// Set the GPU policy of one fluid: `MPS_FLUID_GPU_MODE_AUTO` probes a device on
/// the next step, `MPS_FLUID_GPU_MODE_OFF` never touches one.
///
/// Switching back to `AUTO` is refused with `ERR_UNSUPPORTED` once a latch has
/// closed the GPU path (a per-fluid `fluid_disable_gpu`, a
/// `world_disable_fluid_gpu`, `particle_pipeline_disable_gpu_globally`, or
/// `RAPIER_GPU`).
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_set_gpu_mode(world: *mut WorldHandle, id: u32, mode: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_set_gpu_mode: world is null");
            return Bool::FALSE;
        };
        let gpu_mode = match mode {
            MPS_FLUID_GPU_MODE_AUTO => GpuMode::Auto,
            MPS_FLUID_GPU_MODE_OFF => GpuMode::Off,
            _ => {
                set_error(ERR_INVALID_ARGUMENT, "fluid_set_gpu_mode: unknown mode");
                return Bool::FALSE;
            }
        };
        if gpu_mode == GpuMode::Auto && gpu_latched(world, id) {
            set_error(
                ERR_UNSUPPORTED,
                "fluid_set_gpu_mode: a latch already closed the gpu path for this fluid",
            );
            return Bool::FALSE;
        }
        let Some(fluid) = fluid_mut(world, id, "fluid_set_gpu_mode: unknown fluid id") else {
            return Bool::FALSE;
        };
        fluid.pipeline_settings.gpu.mode = gpu_mode;
        if gpu_mode == GpuMode::Off {
            // Release a device this fluid already holds, now rather than at the
            // next step, so a host that never steps again does not leak it.
            fluid.disable_gpu();
        }
        clear_error();
        Bool::TRUE
    })
}

/// Read back the GPU policy of one fluid (`u32::MAX` for an unknown id).
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_get_gpu_mode(world: *const WorldHandle, id: u32) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_get_gpu_mode: world is null");
            return u32::MAX;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_get_gpu_mode: unknown fluid id") else {
            return u32::MAX;
        };
        clear_error();
        match fluid.pipeline_settings.gpu.mode {
            GpuMode::Auto => MPS_FLUID_GPU_MODE_AUTO,
            GpuMode::Off => MPS_FLUID_GPU_MODE_OFF,
        }
    })
}

/// Set the particle count below which a fluid stays on the CPU even when a GPU is
/// available.
///
/// The test is `particles < min_particles_for_gpu`, so `0` disables the threshold
/// (a GPU is used at any size) and a value above the cloud keeps it on the CPU.
/// The default is 512: a dispatch plus read-back costs roughly 0.1 ms, which
/// dominates a tiny cloud. Below the threshold the backend report names
/// `MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES`.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_set_gpu_threshold(
    world: *mut WorldHandle,
    id: u32,
    min_particles_for_gpu: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_set_gpu_threshold: world is null");
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_mut(world, id, "fluid_set_gpu_threshold: unknown fluid id") else {
            return Bool::FALSE;
        };
        fluid.pipeline_settings.gpu.min_particles_for_gpu = min_particles_for_gpu as usize;
        clear_error();
        Bool::TRUE
    })
}

/// Set which adapters a fluid may select.
///
/// * `allow_software` — accept a software rasteriser (WARP, lavapipe,
///   SwiftShader). Off by default: they usually lose to the CPU SIMD path.
/// * `reject_virtual` — never select a virtualised adapter (VDI, remote
///   desktop). On by default: some of those drivers hang on compute dispatch.
/// * `allow_f32_on_f64` — accepted for source compatibility and ignored: the
///   contract has no `f32` path, so a device that cannot compute in `f64` is
///   refused instead of downgraded.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_set_gpu_adapter_policy(
    world: *mut WorldHandle,
    id: u32,
    allow_software: Bool,
    reject_virtual: Bool,
    allow_f32_on_f64: Bool,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "fluid_set_gpu_adapter_policy: world is null",
            );
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_mut(world, id, "fluid_set_gpu_adapter_policy: unknown fluid id")
        else {
            return Bool::FALSE;
        };
        let gpu = &mut fluid.pipeline_settings.gpu;
        gpu.allow_software_adapters = allow_software == Bool::TRUE;
        gpu.reject_virtual_adapters = reject_virtual == Bool::TRUE;
        gpu.allow_f32_on_f64 = allow_f32_on_f64 == Bool::TRUE;
        clear_error();
        Bool::TRUE
    })
}

/// Permanently move one fluid to the CPU and release its device now.
///
/// One-way: the latch is recorded on the world, so a later
/// [`fluid_set_gpu_mode`] with `MPS_FLUID_GPU_MODE_AUTO` is refused with
/// `ERR_UNSUPPORTED`.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_disable_gpu(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_disable_gpu: world is null");
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_mut(world, id, "fluid_disable_gpu: unknown fluid id") else {
            return Bool::FALSE;
        };
        fluid.disable_gpu();
        world.inner.fluid_gpu_latched.insert(id);
        clear_error();
        Bool::TRUE
    })
}

/// Permanently move every fluid of a world to the CPU, including fluids created
/// afterwards.
///
/// One-way, like [`fluid_disable_gpu`], and it also releases any device a fluid
/// already holds.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn world_disable_fluid_gpu(world: *mut WorldHandle) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world_disable_fluid_gpu: world is null");
            return Bool::FALSE;
        };
        world.inner.fluid_gpu_world_disabled = true;
        for fluid in &mut world.inner.fluids {
            fluid.disable_gpu();
        }
        clear_error();
        Bool::TRUE
    })
}

/// Permanently disable GPU compute for the rest of the process.
///
/// Idempotent, and there is deliberately no counterpart: a shipped simulation
/// must be able to trust that a stray configuration call cannot resurrect the GPU
/// path. Fluids already holding a device release it on their next step.
///
/// # Safety
///
/// No pointer parameters; safe to call from any thread.
#[unsafe(no_mangle)]
pub extern "C" fn particle_pipeline_disable_gpu_globally() {
    ffi_guard((), disable_gpu_globally);
}

/// `Bool::TRUE` when GPU compute has been disabled for this process.
///
/// # Safety
///
/// No pointer parameters; safe to call from any thread.
#[unsafe(no_mangle)]
pub extern "C" fn particle_pipeline_gpu_globally_disabled() -> Bool {
    ffi_guard(Bool::FALSE, || {
        if gpu_globally_disabled() {
            Bool::TRUE
        } else {
            Bool::FALSE
        }
    })
}

// ── Observation: kernels, backend, statistics ───────────────────────────

/// Lane width of the SIMD kernels in this build (4 or 8; 1 when the target
/// vectorises nothing).
///
/// # Safety
///
/// No pointer parameters; safe to call from any thread.
#[unsafe(no_mangle)]
pub extern "C" fn particle_pipeline_lane_width() -> u32 {
    ffi_guard(1, || lane_width() as u32)
}

/// `Bool::TRUE` when this build has the explicit SIMD kernels compiled in.
///
/// # Safety
///
/// No pointer parameters; safe to call from any thread.
#[unsafe(no_mangle)]
pub extern "C" fn particle_pipeline_simd_available() -> Bool {
    ffi_guard(Bool::FALSE, || {
        if SIMD_AVAILABLE {
            Bool::TRUE
        } else {
            Bool::FALSE
        }
    })
}

/// Fill `out` with the statistics of the fluid's last step.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable
/// space for one [`FluidPipelineStats`].
#[unsafe(no_mangle)]
pub extern "C" fn fluid_get_pipeline_stats(
    world: *const WorldHandle,
    id: u32,
    out: *mut FluidPipelineStats,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_get_pipeline_stats: world is null");
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_get_pipeline_stats: unknown fluid id") else {
            return Bool::FALSE;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "fluid_get_pipeline_stats: output is null");
            return Bool::FALSE;
        };
        let stats = fluid.stats();
        let gpu = fluid.is_gpu();
        *out = FluidPipelineStats {
            particles: stats.particles as u64,
            pairs: stats.pairs as u64,
            stack_pushes: stats.stack_pushes as u64,
            stack_pops: stats.stack_pops as u64,
            stack_overflows: stats.stack_overflows as u64,
            cells: stats.cells as u64,
            work_items: stats.work_items as u64,
            lanes: stats.lanes as u64,
            kernel_invocations: stats.kernel_invocations as u64,
            backend: backend_kind_to_u32(stats.backend),
            gpu: if gpu { Bool::TRUE } else { Bool::FALSE },
        };
        clear_error();
        Bool::TRUE
    })
}

/// Fill `out` with the backend of the fluid's last step and, when it was the CPU,
/// why it was not a GPU.
///
/// The statistics of a fluid that never stepped name the CPU with reason
/// [`MPS_FLUID_GPU_OK`]: nothing has been decided yet.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable
/// space for one [`FluidBackendReport`].
#[unsafe(no_mangle)]
pub extern "C" fn fluid_get_backend(
    world: *const WorldHandle,
    id: u32,
    out: *mut FluidBackendReport,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_get_backend: world is null");
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_get_backend: unknown fluid id") else {
            return Bool::FALSE;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "fluid_get_backend: output is null");
            return Bool::FALSE;
        };
        let backend = fluid.backend();
        let reason = match backend {
            ParticleBackend::Cpu(reason) => reason.as_ref().map(gpu_unavailable_to_u32),
            ParticleBackend::Gpu(_) => None,
        };
        *out = FluidBackendReport {
            backend: backend_kind_to_u32(backend.kind()),
            gpu: if backend.is_gpu() {
                Bool::TRUE
            } else {
                Bool::FALSE
            },
            cpu_reason: reason.unwrap_or(MPS_FLUID_GPU_OK),
            has_device: if backend.gpu_info().is_some() {
                Bool::TRUE
            } else {
                Bool::FALSE
            },
        };
        clear_error();
        Bool::TRUE
    })
}

/// Fill `out` with the identity of the GPU the fluid runs on.
///
/// Returns `Bool::FALSE` with `ERR_UNSUPPORTED` when the last step did not run on
/// a GPU; the reasons are in [`fluid_get_backend`].
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must point to writable
/// space for one [`FluidGpuDetails`].
#[unsafe(no_mangle)]
pub extern "C" fn fluid_get_gpu_details(
    world: *const WorldHandle,
    id: u32,
    out: *mut FluidGpuDetails,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_get_gpu_details: world is null");
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_get_gpu_details: unknown fluid id") else {
            return Bool::FALSE;
        };
        let Ok(info) = gpu_details(fluid) else {
            return Bool::FALSE;
        };
        let Some(out) = (unsafe { out.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "fluid_get_gpu_details: output is null");
            return Bool::FALSE;
        };
        *out = FluidGpuDetails {
            api: gpu_api_to_u32(info.backend),
            device_class: device_class_to_u32(info.class),
            vendor: info.vendor,
            precision: precision_to_u32(info.precision),
            workgroup_size: info.workgroup_size,
            name_bytes: info.name.len() as u32 + 1,
            driver_bytes: info.driver.len() as u32 + 1,
        };
        clear_error();
        Bool::TRUE
    })
}

/// Copy the adapter name of the GPU the fluid runs on into `buf`.
///
/// Returns the number of bytes the caller needs including the terminating NUL
/// (a short buffer is truncated and still terminated), or `0` with
/// `ERR_UNSUPPORTED` when the fluid has no device.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `buf` must be null or writable
/// for `capacity` bytes.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_copy_gpu_name(
    world: *const WorldHandle,
    id: u32,
    buf: *mut c_char,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_copy_gpu_name: world is null");
            return 0;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_copy_gpu_name: unknown fluid id") else {
            return 0;
        };
        let Ok(info) = gpu_details(fluid) else {
            return 0;
        };
        clear_error();
        copy_c_string(&info.name, buf, capacity)
    })
}

/// Copy the driver description of the GPU the fluid runs on into `buf`, with the
/// same contract as [`fluid_copy_gpu_name`].
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `buf` must be null or writable
/// for `capacity` bytes.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_copy_gpu_driver(
    world: *const WorldHandle,
    id: u32,
    buf: *mut c_char,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_copy_gpu_driver: world is null");
            return 0;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_copy_gpu_driver: unknown fluid id") else {
            return 0;
        };
        let Ok(info) = gpu_details(fluid) else {
            return 0;
        };
        clear_error();
        copy_c_string(&info.driver, buf, capacity)
    })
}

/// Copy the human-readable reason of the fluid's CPU fallback into `buf`, with
/// the same contract as [`fluid_copy_gpu_name`].
///
/// The text is empty (byte count 1) when the last step ran on a GPU or has not
/// happened yet.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `buf` must be null or writable
/// for `capacity` bytes.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_copy_cpu_reason(
    world: *const WorldHandle,
    id: u32,
    buf: *mut c_char,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_copy_cpu_reason: world is null");
            return 0;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_copy_cpu_reason: unknown fluid id") else {
            return 0;
        };
        let text = match fluid.backend().cpu_reason() {
            Some(reason) => reason.to_string(),
            None => String::new(),
        };
        clear_error();
        copy_c_string(&text, buf, capacity)
    })
}

// ── Observation: particle and SoA read-back ─────────────────────────────

/// Read the density and pressure of one particle alongside its pose.
///
/// This is the same particle `fluid_get_particle` reads (the authoritative
/// array-of-structures cloud), plus the pressure that the SoA stage computes.
/// Any output pointer may be null to skip that value.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; every `out_*` pointer must be
/// null or point to writable space for its documented type.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_read_particle_state(
    world: *const WorldHandle,
    id: u32,
    index: u32,
    out_pos: *mut Vec3,
    out_vel: *mut Vec3,
    out_density: *mut f64,
    out_pressure: *mut f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_read_particle_state: world is null");
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_read_particle_state: unknown fluid id")
        else {
            return Bool::FALSE;
        };
        let Some(particle) = fluid.particles.get(index as usize) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "fluid_read_particle_state: particle index out of range",
            );
            return Bool::FALSE;
        };
        if let Some(out) = unsafe { out_pos.as_mut() } {
            *out = vec3_from_rapier(particle.pos);
        }
        if let Some(out) = unsafe { out_vel.as_mut() } {
            *out = vec3_from_rapier(particle.vel);
        }
        if let Some(out) = unsafe { out_density.as_mut() } {
            *out = particle.density;
        }
        if let Some(out) = unsafe { out_pressure.as_mut() } {
            *out = particle.pressure;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Copy one vector attribute of the SoA cloud into `out_xyz`.
///
/// `attribute` selects the column: [`MPS_FLUID_SOA_POSITION`],
/// [`MPS_FLUID_SOA_VELOCITY`] or [`MPS_FLUID_SOA_ACCELERATION`]. `out_xyz`
/// receives `3 * n` interleaved `f64` values (`x0, y0, z0, x1, ...`) where `n` is
/// the return value, i.e. `min(particle count, capacity)`.
///
/// The SoA buffers are the pipeline's canonical storage: a host that wants the
/// whole cloud in one linear read (the one-dimensional streaming layout) reads
/// positions with this entry and the scalar columns with
/// [`fluid_read_soa_scalar`].
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out_xyz` must be null or
/// writable for `3 * capacity` `f64` values.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_read_soa_vector(
    world: *const WorldHandle,
    id: u32,
    attribute: u32,
    out_xyz: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_read_soa_vector: world is null");
            return 0;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_read_soa_vector: unknown fluid id") else {
            return 0;
        };
        let cloud = fluid.soa();
        let column = match attribute {
            MPS_FLUID_SOA_POSITION => &cloud.pos,
            MPS_FLUID_SOA_VELOCITY => &cloud.vel,
            MPS_FLUID_SOA_ACCELERATION => &cloud.accel,
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "fluid_read_soa_vector: attribute is not a vector column",
                );
                return 0;
            }
        };
        let count = cloud.len().min(capacity as usize);
        if count == 0 {
            clear_error();
            return 0;
        }
        if out_xyz.is_null() {
            set_error(ERR_NULL_POINTER, "fluid_read_soa_vector: output is null");
            return 0;
        }
        for i in 0..count {
            let value = column.get(i);
            // SAFETY: the caller contract reserves `3 * capacity` values and
            // `i < count <= capacity`.
            unsafe {
                *out_xyz.add(3 * i) = value.x;
                *out_xyz.add(3 * i + 1) = value.y;
                *out_xyz.add(3 * i + 2) = value.z;
            }
        }
        clear_error();
        count as u32
    })
}

/// Copy one scalar attribute of the SoA cloud into `out`.
///
/// `attribute` selects the column: [`MPS_FLUID_SOA_MASS`],
/// [`MPS_FLUID_SOA_DENSITY`] or [`MPS_FLUID_SOA_PRESSURE`]. Returns
/// `min(particle count, capacity)`.
///
/// The SoA cloud has a fourth scalar column (`neighbors`, the per-particle
/// neighbour count) that the current fork never fills — the count lives in the
/// pass output instead — so it has no selector here: a column that always reads
/// zero would be a plausible placeholder, not an answer.
///
/// # Safety
///
/// `world` must be a valid world pointer or null; `out` must be null or writable
/// for `capacity` `f64` values.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_read_soa_scalar(
    world: *const WorldHandle,
    id: u32,
    attribute: u32,
    out: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_read_soa_scalar: world is null");
            return 0;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_read_soa_scalar: unknown fluid id") else {
            return 0;
        };
        let cloud = fluid.soa();
        let column = match attribute {
            MPS_FLUID_SOA_MASS => &cloud.mass,
            MPS_FLUID_SOA_DENSITY => &cloud.density,
            MPS_FLUID_SOA_PRESSURE => &cloud.pressure,
            _ => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "fluid_read_soa_scalar: attribute is not a scalar column",
                );
                return 0;
            }
        };
        let count = cloud.len().min(capacity as usize);
        if count == 0 {
            clear_error();
            return 0;
        }
        if out.is_null() {
            set_error(ERR_NULL_POINTER, "fluid_read_soa_scalar: output is null");
            return 0;
        }
        // SAFETY: both buffers hold at least `count` `f64` values: the source is
        // the column's own slice, the destination is the caller's `capacity`.
        unsafe {
            std::ptr::copy_nonoverlapping(column.as_slice().as_ptr(), out, count);
        }
        clear_error();
        count as u32
    })
}

// ── Persistent force fields ─────────────────────────────────────────────

/// Register a uniform acceleration on one fluid (world gravity, a conveyor, a
/// bobbing wind) and return its field id.
///
/// `persistent` = `Bool::TRUE` re-applies the field every step until it is
/// removed; `Bool::FALSE` applies it once and drops it at the end of that step
/// (an explosion impulse, an event-driven gust).
///
/// Returns `u64::MAX` on error.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_add_uniform(
    world: *mut WorldHandle,
    id: u32,
    acceleration: Vec3,
    persistent: Bool,
) -> u64 {
    ffi_guard(u64::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "fluid_force_field_add_uniform: world is null",
            );
            return u64::MAX;
        };
        if !vec3_finite(acceleration) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "fluid_force_field_add_uniform: acceleration is not finite",
            );
            return u64::MAX;
        }
        let Some(fluid) = fluid_mut(world, id, "fluid_force_field_add_uniform: unknown fluid id")
        else {
            return u64::MAX;
        };
        let field = fluid.fields_mut().add(
            ForceFieldKind::Uniform(vec3_to_rapier(acceleration)),
            persistence_from_bool(persistent),
        );
        clear_error();
        field.0
    })
}

/// Register a velocity-target (wind / drag) field on one fluid and return its
/// field id.
///
/// `rate` is the first-order approach rate in `1/s` (`>= 0`, `0` disables the
/// field). `persistent` behaves as in [`fluid_force_field_add_uniform`].
///
/// Returns `u64::MAX` on error.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_add_wind(
    world: *mut WorldHandle,
    id: u32,
    velocity: Vec3,
    rate: f64,
    persistent: Bool,
) -> u64 {
    ffi_guard(u64::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "fluid_force_field_add_wind: world is null",
            );
            return u64::MAX;
        };
        if !vec3_finite(velocity) || !rate.is_finite() || rate < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "fluid_force_field_add_wind: bad velocity or rate",
            );
            return u64::MAX;
        }
        let Some(fluid) = fluid_mut(world, id, "fluid_force_field_add_wind: unknown fluid id")
        else {
            return u64::MAX;
        };
        let field = fluid.fields_mut().add(
            ForceFieldKind::VelocityTarget {
                velocity: vec3_to_rapier(velocity),
                rate,
            },
            persistence_from_bool(persistent),
        );
        clear_error();
        field.0
    })
}

/// Register a point attractor on one fluid and return its field id.
///
/// `strength > 0` attracts; `softening` is the radius that removes the
/// singularity at the centre (`>= 0`, clamped to `1e-6` by the field). A negative
/// `strength` repels. `persistent` behaves as in
/// [`fluid_force_field_add_uniform`].
///
/// Returns `u64::MAX` on error.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_add_point_gravity(
    world: *mut WorldHandle,
    id: u32,
    center: Vec3,
    strength: f64,
    softening: f64,
    persistent: Bool,
) -> u64 {
    ffi_guard(u64::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "fluid_force_field_add_point_gravity: world is null",
            );
            return u64::MAX;
        };
        if !vec3_finite(center)
            || !strength.is_finite()
            || !softening.is_finite()
            || softening < 0.0
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "fluid_force_field_add_point_gravity: bad centre, strength or softening",
            );
            return u64::MAX;
        }
        let Some(fluid) = fluid_mut(
            world,
            id,
            "fluid_force_field_add_point_gravity: unknown fluid id",
        ) else {
            return u64::MAX;
        };
        let field = fluid.fields_mut().add(
            ForceFieldKind::PointGravity {
                center: vec3_to_rapier(center),
                strength,
                softening: softening.max(1.0e-6),
            },
            persistence_from_bool(persistent),
        );
        clear_error();
        field.0
    })
}

/// Register a vortex (swirl / tornado) on one fluid and return its field id.
///
/// `axis` need not be normalised (a zero axis makes the field inert);
/// `strength` is the angular rate in `1/s`. `persistent` behaves as in
/// [`fluid_force_field_add_uniform`].
///
/// Returns `u64::MAX` on error.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_add_vortex(
    world: *mut WorldHandle,
    id: u32,
    center: Vec3,
    axis: Vec3,
    strength: f64,
    persistent: Bool,
) -> u64 {
    ffi_guard(u64::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "fluid_force_field_add_vortex: world is null",
            );
            return u64::MAX;
        };
        if !vec3_finite(center) || !vec3_finite(axis) || !strength.is_finite() {
            set_error(
                ERR_INVALID_ARGUMENT,
                "fluid_force_field_add_vortex: bad centre, axis or strength",
            );
            return u64::MAX;
        }
        let Some(fluid) = fluid_mut(world, id, "fluid_force_field_add_vortex: unknown fluid id")
        else {
            return u64::MAX;
        };
        let field = fluid.fields_mut().add(
            ForceFieldKind::Vortex {
                center: vec3_to_rapier(center),
                axis: vec3_to_rapier(axis),
                strength,
            },
            persistence_from_bool(persistent),
        );
        clear_error();
        field.0
    })
}

/// Remove one field from a fluid by id.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_remove(world: *mut WorldHandle, id: u32, field: u64) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_force_field_remove: world is null");
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_mut(world, id, "fluid_force_field_remove: unknown fluid id") else {
            return Bool::FALSE;
        };
        if !fluid.fields_mut().remove(ForceFieldId(field)) {
            set_error(
                ERR_NOT_FOUND,
                "fluid_force_field_remove: unknown field id for this fluid",
            );
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Remove every field of a fluid, persistent ones included.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_clear(world: *mut WorldHandle, id: u32) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_force_field_clear: world is null");
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_mut(world, id, "fluid_force_field_clear: unknown fluid id") else {
            return Bool::FALSE;
        };
        fluid.fields_mut().clear();
        clear_error();
        Bool::TRUE
    })
}

/// Number of fields currently registered on a fluid (`u32::MAX` for an unknown
/// id).
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_count(world: *const WorldHandle, id: u32) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "fluid_force_field_count: world is null");
            return u32::MAX;
        };
        let Some(fluid) = fluid_ref(world, id, "fluid_force_field_count: unknown fluid id") else {
            return u32::MAX;
        };
        clear_error();
        fluid.fields().len() as u32
    })
}

/// Number of transient fields that will act on the next step
/// (`u32::MAX` for an unknown id).
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_transient_count(world: *const WorldHandle, id: u32) -> u32 {
    ffi_guard(u32::MAX, || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "fluid_force_field_transient_count: world is null",
            );
            return u32::MAX;
        };
        let Some(fluid) = fluid_ref(
            world,
            id,
            "fluid_force_field_transient_count: unknown fluid id",
        ) else {
            return u32::MAX;
        };
        clear_error();
        fluid.fields().transient_len() as u32
    })
}

/// Restrict a field to the particles whose bit is set in `mask`.
///
/// Bit `i % 32` of word `i / 32` is particle `i`, so one call addresses 32
/// particles; there is no multi-word mask in this ABI.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_set_mask(
    world: *mut WorldHandle,
    id: u32,
    field: u64,
    mask: u32,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "fluid_force_field_set_mask: world is null",
            );
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_mut(world, id, "fluid_force_field_set_mask: unknown fluid id")
        else {
            return Bool::FALSE;
        };
        if !fluid.fields_mut().set_mask(ForceFieldId(field), Some(mask)) {
            set_error(
                ERR_NOT_FOUND,
                "fluid_force_field_set_mask: unknown field id for this fluid",
            );
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}

/// Drop the mask of a field, so it acts on every particle again.
///
/// # Safety
///
/// `world` must be a valid world pointer or null.
#[unsafe(no_mangle)]
pub extern "C" fn fluid_force_field_clear_mask(
    world: *mut WorldHandle,
    id: u32,
    field: u64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(
                ERR_NULL_POINTER,
                "fluid_force_field_clear_mask: world is null",
            );
            return Bool::FALSE;
        };
        let Some(fluid) = fluid_mut(world, id, "fluid_force_field_clear_mask: unknown fluid id")
        else {
            return Bool::FALSE;
        };
        if !fluid.fields_mut().set_mask(ForceFieldId(field), None) {
            set_error(
                ERR_NOT_FOUND,
                "fluid_force_field_clear_mask: unknown field id for this fluid",
            );
            return Bool::FALSE;
        }
        clear_error();
        Bool::TRUE
    })
}
