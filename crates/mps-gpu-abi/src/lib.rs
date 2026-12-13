//! The C contract between the mps host library and the loadable GPU backends.
//!
//! # Why this crate exists
//!
//! The engine ships one host library (`mps` for the JVM, `mps_ffm` for the
//! foreign-function probe) that must run on machines with and without a usable
//! device. Instead of deciding at build time, every GPU implementation lives in
//! its own shared library and the host opens it at run time:
//!
//! ```text
//! mps-core (host) --dlopen--> mps-gpu (dispatcher) --dlopen--> mps-wgpu
//!                                                    \-------> mps-cuda
//! ```
//!
//! Neither side may name a crate of the other's world, so all three share this
//! module: plain `#[repr(C)]` data, integer status codes, and the names of the
//! exported symbols. It has no dependencies, no allocation, and no behaviour
//! beyond a handful of helpers, so it can be statically linked into the host and
//! into every backend without dragging anything along.
//!
//! # Rules
//!
//! - Every struct is `#[repr(C)]`, every field is a fixed-width integer, `f32`,
//!   or a raw pointer. No `usize`, no `String`, no `bool` (a `bool` is not
//!   ABI-stable), no Rust enum.
//! - Text crosses as a fixed-size `NUL`-padded byte buffer that the callee
//!   fills, never as a Rust string, so neither side owns the other's allocator.
//! - Handles are `*mut c_void` owned by the library that created them. The host
//!   may only pass them back to that same library.
//! - Adding a field or a symbol is not allowed in place: bump [`ABI_VERSION`]
//!   and add `_v2` names, so a stale library is refused instead of misread.
//!
//! # Determinism
//!
//! The device computes in `f32` while the host may compute in `f64`. The
//! conversions, the ordering of every accumulation, and all statistics stay
//! host-side; a backend receives already-packed arrays and returns already
//! packed results. The preconditions a backend may rely on are part of each
//! input struct's documentation, because it can no longer check them itself.

/// Layout and symbol-set version of this contract.
///
/// A library whose `mps_gpu_abi_version_v1` answers anything else is refused
/// before a single other symbol is used.
pub const ABI_VERSION: u32 = 1;

/// The library name stems the host looks for, without platform decoration.
pub const NAME_DISPATCHER: &str = "mps-gpu";
/// The wgpu backend's library name stem.
pub const NAME_WGPU: &str = "mps-wgpu";
/// The CUDA backend's library name stem.
pub const NAME_CUDA: &str = "mps-cuda";
/// The Ascend NPU backend's library name stem (CANN / AscendCL).
pub const NAME_CANN: &str = "mps-cann";
/// The OpenCL backend's library name stem (Kirin and Maleoon GPUs, and any other
/// OpenCL 1.2+ device).
pub const NAME_OPENCL: &str = "mps-opencl";

// ── Status codes ────────────────────────────────────────────────────────────
//
// These are the same numbers the published `MPS_FLUID_GPU_UNAVAILABLE_*` and
// `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_*` constants use, so the host maps a
// status onto a reason code by a single cast instead of a table.

/// The operation completed.
pub const STATUS_OK: i32 = 0;
/// The policy says the device must not be touched.
pub const STATUS_DISABLED: i32 = 1;
/// Reserved: "this build has no GPU support". The loadable-library design makes
/// the case unrepresentable, so nothing produces it any more.
pub const STATUS_FEATURE_NOT_ENABLED: i32 = 2;
/// No adapter matched the policy.
pub const STATUS_NO_ADAPTER: i32 = 3;
/// Reserved: the platform offers no backend at all.
pub const STATUS_UNSUPPORTED_PLATFORM: i32 = 4;
/// The host computes in a wider float than the device can.
pub const STATUS_PRECISION_MISMATCH: i32 = 5;
/// An adapter existed but a device could not be created on it.
pub const STATUS_INIT_FAILED: i32 = 6;
/// A device that had worked stopped working.
pub const STATUS_DEVICE_LOST: i32 = 7;
/// The work is below the configured threshold.
pub const STATUS_TOO_FEW: i32 = 8;
/// The work does not fit the device budget for this step.
pub const STATUS_BUDGET_EXCEEDED: i32 = 9;
/// No GPU library is loaded: absent, unloadable, or rejected by the loader.
pub const STATUS_LIBRARY_MISSING: i32 = 10;
/// The library is loaded but this backend cannot run here (no driver, no
/// runtime, an unsupported device).
pub const STATUS_BACKEND_UNAVAILABLE: i32 = 11;
/// A caller passed an inconsistent argument (a null pointer, a wrong stride).
pub const STATUS_INVALID_ARGUMENT: i32 = 12;
/// A panic was caught at the boundary and turned into a status.
pub const STATUS_INTERNAL: i32 = 13;

// ── Layout constants ────────────────────────────────────────────────────────

// ── Graphics API codes ──────────────────────────────────────────────────────
//
// `MpsGpuInfoV1::backend` answers with one of these, so a report and the host's
// own `GpuBackend` agree on what "which API" means without sharing a type.

/// Vulkan.
pub const API_VULKAN: u32 = 0;
/// Direct3D 12.
pub const API_DX12: u32 = 1;
/// Metal.
pub const API_METAL: u32 = 2;
/// OpenGL or OpenGL ES.
pub const API_GL: u32 = 3;
/// CUDA.
pub const API_CUDA: u32 = 4;
/// CANN, i.e. an Ascend NPU reached through AscendCL.
pub const API_CANN: u32 = 5;
/// OpenCL.
pub const API_OPENCL: u32 = 6;

// ── Precision codes ─────────────────────────────────────────────────────────
//
// `MpsGpuInfoV1::precision` answers with one of these, so a report and the host's
// own `GpuPrecision` agree on which float the kernels compute in without sharing
// a type.

/// The kernels compute in 32-bit floats, which is every stock WebGPU device.
pub const PRECISION_F32: u32 = 0;
/// The kernels compute in 64-bit floats.
pub const PRECISION_F64: u32 = 1;

// ── Device class codes ──────────────────────────────────────────────────────
//
// `MpsGpuInfoV1::class` answers with one of these, so a report and the host's
// own `DeviceClass` agree on what kind of adapter produced the numbers without
// sharing a type. The numbers are the published `MPS_FLUID_DEVICE_CLASS_*`
// values, which is what lets the host map a code onto its own enum by a cast.
//
// The five classes are the ones the engine models. There is deliberately no
// separate "NPU" or "CPU" code: a backend whose device is an accelerator that
// owns its memory (an Ascend NPU, an OpenCL FPGA) answers
// [`DEVICE_CLASS_DISCRETE`], and a device that is the CPU itself answers
// [`DEVICE_CLASS_SOFTWARE`], which is the class the wgpu backend reports for
// `wgpu::DeviceType::Cpu`. A backend must not invent a code outside this set:
// the host answers [`DEVICE_CLASS_UNKNOWN`] for anything else, and a report
// that said "unknown adapter" for a device the user owns would be a bug.

/// A discrete accelerator with its own memory: a discrete GPU, or an NPU.
pub const DEVICE_CLASS_DISCRETE: u32 = 0;
/// An integrated GPU sharing system memory (an Intel iGPU, an Apple M-series).
pub const DEVICE_CLASS_INTEGRATED: u32 = 1;
/// A GPU exposed by a virtualisation / remote-desktop layer.
pub const DEVICE_CLASS_VIRTUAL: u32 = 2;
/// A CPU implementation of the API, i.e. the CPU is the compute device.
pub const DEVICE_CLASS_SOFTWARE: u32 = 3;
/// The API did not report a class.
pub const DEVICE_CLASS_UNKNOWN: u32 = 4;

/// Neighbour cells a particle can touch (`3 x 3 x 3`).
pub const NEIGHBOR_CELLS: u32 = 27;
/// Stride of the fluid input's cell table: the 27 slots plus one pad word.
pub const CELLS_STRIDE: u32 = 28;
/// Reals per particle in the fluid output buffer (`3 x vec4`).
pub const FLUID_OUT_REALS: u32 = 12;
/// Reals per particle in the fluid density buffer (`vec4`).
pub const FLUID_RHO_REALS: u32 = 4;
/// Reals per soft particle on the device (`vec4`, fourth lane unused).
pub const SOFT_POSITION_REALS: u32 = 4;
/// `vec4` rows per rigid body on the device.
pub const RIGID_BODY_ROWS: u32 = 6;
/// `vec4` rows per contact point on the device.
pub const RIGID_POINT_ROWS: u32 = 4;
/// Workgroup size every backend uses, so the published `workgroup_size` field
/// has one meaning.
pub const WORKGROUP_SIZE: u32 = 64;
/// Capacity of the text fields in [`MpsGpuInfoV1`].
pub const TEXT_NAME: usize = 128;
/// Capacity of the driver field in [`MpsGpuInfoV1`].
pub const TEXT_DRIVER: usize = 192;
/// Capacity of the vendor field in [`MpsGpuInfoV1`].
pub const TEXT_VENDOR: usize = 64;

// ── Error kinds ─────────────────────────────────────────────────────────────

/// The GPU mode mirror (`GpuMode`).
pub const MODE_AUTO: u32 = 0;
/// The GPU mode mirror (`GpuMode::Off`).
pub const MODE_OFF: u32 = 1;

/// The policy the host applies to one device creation.
///
/// This is a flattened mirror of the fork's `GpuConfig`; the host fills it, a
/// backend reads it, and neither needs the other's type.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct MpsGpuPolicyV1 {
    /// [`MODE_AUTO`] or [`MODE_OFF`]. A backend must refuse [`MODE_OFF`] with
    /// [`STATUS_DISABLED`] *before* it touches a driver.
    pub mode: u32,
    /// Backend preference: `0` portable, `1` Direct3D 12, `2` Metal, `3` OpenGL.
    /// A backend whose own API is not the preferred one still gets selected: the
    /// value is a ranking hint, not a filter.
    pub backend: u32,
    /// Rank discrete adapters ahead of integrated ones.
    pub prefer_discrete: u32,
    /// Accept a software adapter (SwiftShader, WARP, llvmpipe).
    pub allow_software_adapters: u32,
    /// Reject a virtual adapter (a passthrough GPU in a VM).
    pub reject_virtual_adapters: u32,
    /// Accept a device that computes in `f32` while the host uses `f64`.
    pub allow_f32_on_f64: u32,
    /// How many bytes the host's `Real` occupies: `4` or `8`. A backend uses it
    /// to decide whether the precision gate applies.
    pub host_real_bytes: u32,
    /// Must be zero.
    pub reserved: u32,
}

/// One device's identity, filled by a backend.
///
/// Every text field is a `NUL`-padded, `NUL`-terminated byte buffer; a backend
/// that has nothing to say leaves it all zero. No pointer into library memory
/// crosses, so unloading a library can never dangle a host string.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpsGpuInfoV1 {
    /// Adapter name, e.g. `NVIDIA GeForce GTX 1060`.
    pub name: [u8; TEXT_NAME],
    /// Driver description, e.g. `NVIDIA 32.0.15.8228`.
    pub driver: [u8; TEXT_DRIVER],
    /// Vendor name derived from the PCI id, e.g. `NVIDIA`.
    pub vendor_name: [u8; TEXT_VENDOR],
    /// The graphics API actually in use (`GpuBackend` discriminant).
    pub backend: u32,
    /// The adapter class, one of [`DEVICE_CLASS_DISCRETE`],
    /// [`DEVICE_CLASS_INTEGRATED`], [`DEVICE_CLASS_VIRTUAL`],
    /// [`DEVICE_CLASS_SOFTWARE`] or [`DEVICE_CLASS_UNKNOWN`].
    pub class: u32,
    /// The vendor's PCI id, or `0` when unknown.
    pub vendor: u32,
    /// The precision the device computes in, [`PRECISION_F32`] or
    /// [`PRECISION_F64`] (`GpuPrecision` discriminant).
    pub precision: u32,
    /// The workgroup size the kernels were built for.
    pub workgroup_size: u32,
}

impl Default for MpsGpuInfoV1 {
    fn default() -> Self {
        Self {
            name: [0; TEXT_NAME],
            driver: [0; TEXT_DRIVER],
            vendor_name: [0; TEXT_VENDOR],
            backend: 0,
            class: 0,
            vendor: 0,
            precision: PRECISION_F32,
            workgroup_size: WORKGROUP_SIZE,
        }
    }
}

/// The SPH kernel constants, one uniform buffer's worth.
///
/// The field order and the 48-byte size are the device layout; changing them
/// changes the shaders, so the host copies field by field and never casts.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, bytemuck::Pod, bytemuck::Zeroable)]
pub struct MpsKernelParamsV1 {
    /// Smoothing length.
    pub h: f32,
    /// `h * h`.
    pub h2: f32,
    /// Poly6 coefficient.
    pub poly6_k: f32,
    /// Spiky-gradient coefficient.
    pub spiky_k: f32,
    /// Viscosity coefficient.
    pub visc_k: f32,
    /// Gas constant of the equation of state.
    pub gas_constant: f32,
    /// Rest density.
    pub rest_density: f32,
    /// Particle count.
    pub count: u32,
    /// Offset applied to the third axis when two particles coincide.
    pub coincident_epsilon: f32,
    /// Padding to the 48-byte uniform stride.
    pub pad: [f32; 3],
}

/// The fluid pair stage's input: the host's already ordered particle cloud.
///
/// Preconditions, because a backend cannot check them:
///
/// - the cloud is in cell-slot order (the host reorders it before the call);
/// - `offsets[i + 1] - offsets[i]` is the exact number of neighbour slots
///   particle `i` may write, which is what lets the gather run without atomics;
/// - `cells` holds `count * 28` words, 27 neighbour cell slots per particle with
///   `u32::MAX` for an empty one;
/// - the byte ranges behind every pointer are distinct and valid for the whole
///   call.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpsFluidStepV1 {
    /// Particle count (`n`).
    pub count: u32,
    /// Words per particle in `cells`: [`CELLS_STRIDE`].
    pub cells_stride: u32,
    /// Neighbour slots reserved by the host, i.e. `offsets[n]`.
    pub bucket_total: u32,
    /// Number of occupied cells, i.e. `cell_starts` has `cell_count + 1` words.
    pub cell_count: u32,
    /// `count * 4` reals: `x, y, z, mass`.
    pub pos_mass: *const f32,
    /// `count * 4` reals: `vx, vy, vz, 0`.
    pub vel: *const f32,
    /// `count * cells_stride` words.
    pub cells: *const u32,
    /// `count + 1` words: the bucket prefix sum.
    pub offsets: *const u32,
    /// `cell_count + 1` words: the first slot of every occupied cell.
    pub cell_starts: *const u32,
    /// The kernel constants and the particle count.
    pub params: MpsKernelParamsV1,
}

/// The fluid pair stage's output.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpsFluidOutV1 {
    /// `count * 4` reals: `density, pressure, 0, 0`.
    pub rho_pres: *mut f32,
    /// `count * 12` reals, three `vec4` lanes per particle in this order:
    /// `pressure_force.xyz + neighbours`, `viscosity.xyz + 0`, `centroid.xyz + 0`.
    pub acc: *mut f32,
}

/// The soft strain limiter's input.
///
/// Preconditions: the incidence lists are ascending per particle, which is the
/// order the accumulation uses, and every `positions` row is `vec4` padded.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpsSoftStepV1 {
    /// Particle count.
    pub particle_count: u32,
    /// Edge count.
    pub edge_count: u32,
    /// Total incident-entry count.
    pub incidence_count: u32,
    /// Iterations to run on the device (the host currently passes 1).
    pub iterations: u32,
    /// Over-relaxation factor, already clamped by the host.
    pub omega: f32,
    /// The strain limit as a ratio.
    pub limit: f32,
    /// `particle_count * 4` reals: `x, y, z, 0`.
    pub positions: *const f32,
    /// `particle_count` reals.
    pub inv_mass: *const f32,
    /// `edge_count * 2` words: the two particle slots of each edge.
    pub edge_ends: *const u32,
    /// `edge_count` reals: the rest length of each edge.
    pub edge_rest: *const f32,
    /// `particle_count + 1` words.
    pub incidence_starts: *const u32,
    /// `incidence_count` words.
    pub incidence_entries: *const u32,
}

/// The soft strain limiter's output: the projected positions.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpsSoftOutV1 {
    /// `particle_count * 4` reals written by the backend.
    pub positions: *mut f32,
}

/// The rigid contact relaxation's input.
///
/// Preconditions: `csr_offsets` is the counting-sort prefix sum over bodies and
/// `csr_entries` lists `(point, side)` pairs with `side` 0 for body A and 1 for
/// body B; that order is what defines the device's float-sum order.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpsRigidStepV1 {
    /// Body count.
    pub body_count: u32,
    /// Contact point count.
    pub point_count: u32,
    /// Incidence entry count.
    pub entry_count: u32,
    /// Iterations to run on the device.
    pub iterations: u32,
    /// Over-relaxation factor, already clamped by the host.
    pub omega: f32,
    /// Must be zero.
    pub reserved: u32,
    /// `body_count * 24` reals: six `vec4` rows per body (`linear`, `angular`,
    /// inverse mass, then the three inverse-inertia rows).
    pub body_rows: *const f32,
    /// `point_count * 16` reals: four `vec4` rows per point (`normal` plus the
    /// effective inverse mass, the two arms, and the bias).
    pub point_geo: *const f32,
    /// `point_count * 2` words: the two body slots of each point.
    pub point_ids: *const u32,
    /// `body_count + 1` words.
    pub csr_offsets: *const u32,
    /// `entry_count * 2` words.
    pub csr_entries: *const u32,
}

/// The rigid contact relaxation's output.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct MpsRigidOutV1 {
    /// `body_count * 4` reals: the relaxed linear velocity per body.
    pub linear: *mut f32,
    /// `body_count * 4` reals: the relaxed angular velocity per body.
    pub angular: *mut f32,
}

// ── Symbol names ────────────────────────────────────────────────────────────

/// `fn() -> u32`. The first lookup; a mismatch refuses the library.
pub const SYM_ABI_VERSION: &str = "mps_gpu_abi_version_v1";
/// `fn(*const MpsGpuPolicyV1, *mut MpsGpuInfoV1, *mut *mut c_void) -> i32`.
pub const SYM_PROBE: &str = "mps_gpu_probe_v1";
/// `fn(*mut c_void) -> *mut c_void`.
pub const SYM_RETAIN: &str = "mps_gpu_retain_v1";
/// `fn(*mut c_void)`.
pub const SYM_RELEASE: &str = "mps_gpu_release_v1";
/// `fn(*const c_void, *mut MpsGpuInfoV1) -> i32`.
pub const SYM_INFO: &str = "mps_gpu_info_v1";
/// `fn(*const c_void) -> i32` — `1` while the device has never failed.
pub const SYM_HEALTHY: &str = "mps_gpu_healthy_v1";
/// `fn(*const c_void, *mut u8, usize) -> i64` — two-call copy of the last error.
pub const SYM_LAST_ERROR: &str = "mps_gpu_last_error_v1";
/// `fn(*mut c_void, *const MpsFluidStepV1, *mut MpsFluidOutV1) -> i32`.
pub const SYM_FLUID_STEP: &str = "mps_gpu_fluid_step_v1";
/// `fn(*mut c_void, *const MpsSoftStepV1, *mut MpsSoftOutV1) -> i32`.
pub const SYM_SOFT_STEP: &str = "mps_gpu_soft_step_v1";
/// `fn(*mut c_void, *const MpsRigidStepV1, *mut MpsRigidOutV1) -> i32`.
pub const SYM_RIGID_STEP: &str = "mps_gpu_rigid_step_v1";
/// `fn(*mut u8, usize) -> i64` — the backend's own display name.
pub const SYM_BACKEND_NAME: &str = "mps_gpu_backend_name_v1";
/// `fn() -> u32` — how many candidates the dispatcher can offer.
pub const SYM_BACKEND_COUNT: &str = "mps_gpu_backend_count_v1";
/// `fn(u32, *mut u8, usize) -> i64` — the name of candidate `index`.
pub const SYM_BACKEND_AT: &str = "mps_gpu_backend_at_v1";
/// `fn(*const u8, usize) -> i32` — force a candidate by name, `""` clears.
pub const SYM_SELECT_BACKEND: &str = "mps_gpu_select_backend_v1";

/// Every symbol a loadable GPU library must export.
///
/// The loader resolves all of them up front: a library missing even one is
/// refused as a whole, so a partially upgraded backend can never be used by
/// accident.
pub const DEVICE_SYMBOLS: [&str; 12] = [
    SYM_ABI_VERSION,
    SYM_PROBE,
    SYM_RETAIN,
    SYM_RELEASE,
    SYM_INFO,
    SYM_HEALTHY,
    SYM_LAST_ERROR,
    SYM_FLUID_STEP,
    SYM_SOFT_STEP,
    SYM_RIGID_STEP,
    SYM_BACKEND_NAME,
    SYM_BACKEND_COUNT,
];

/// What a dispatcher additionally exports, so the host can name and force a
/// candidate backend.
pub const DISPATCHER_SYMBOLS: [&str; 2] = [SYM_BACKEND_AT, SYM_SELECT_BACKEND];

// ── Function types ──────────────────────────────────────────────────────────

/// An opaque device handle. Only the library that produced it may touch it.
pub type DeviceHandle = *mut core::ffi::c_void;

/// [`SYM_ABI_VERSION`].
pub type AbiVersionFn = unsafe extern "C" fn() -> u32;
/// [`SYM_PROBE`].
pub type ProbeFn =
    unsafe extern "C" fn(*const MpsGpuPolicyV1, *mut MpsGpuInfoV1, *mut DeviceHandle) -> i32;
/// [`SYM_RETAIN`].
pub type RetainFn = unsafe extern "C" fn(DeviceHandle) -> DeviceHandle;
/// [`SYM_RELEASE`].
pub type ReleaseFn = unsafe extern "C" fn(DeviceHandle);
/// [`SYM_INFO`].
pub type InfoFn = unsafe extern "C" fn(*const core::ffi::c_void, *mut MpsGpuInfoV1) -> i32;
/// [`SYM_HEALTHY`].
pub type HealthyFn = unsafe extern "C" fn(*const core::ffi::c_void) -> i32;
/// [`SYM_LAST_ERROR`].
pub type LastErrorFn = unsafe extern "C" fn(*const core::ffi::c_void, *mut u8, usize) -> i64;
/// [`SYM_FLUID_STEP`].
pub type FluidStepFn =
    unsafe extern "C" fn(DeviceHandle, *const MpsFluidStepV1, *mut MpsFluidOutV1) -> i32;
/// [`SYM_SOFT_STEP`].
pub type SoftStepFn =
    unsafe extern "C" fn(DeviceHandle, *const MpsSoftStepV1, *mut MpsSoftOutV1) -> i32;
/// [`SYM_RIGID_STEP`].
pub type RigidStepFn =
    unsafe extern "C" fn(DeviceHandle, *const MpsRigidStepV1, *mut MpsRigidOutV1) -> i32;
/// [`SYM_BACKEND_NAME`].
pub type BackendNameFn = unsafe extern "C" fn(*mut u8, usize) -> i64;
/// [`SYM_BACKEND_COUNT`].
pub type BackendCountFn = unsafe extern "C" fn() -> u32;
/// [`SYM_BACKEND_AT`].
pub type BackendAtFn = unsafe extern "C" fn(u32, *mut u8, usize) -> i64;
/// [`SYM_SELECT_BACKEND`].
pub type SelectBackendFn = unsafe extern "C" fn(*const u8, usize) -> i32;

// ── Helpers ─────────────────────────────────────────────────────────────────

/// Copy `text` into a fixed ABI text field, `NUL`-padded and `NUL`-terminated.
///
/// Truncation is at a byte boundary, which can split a multi-byte character; a
/// device name is display text, so that is acceptable and never unsafe.
pub fn write_text(dst: &mut [u8], text: &str) {
    dst.fill(0);
    if dst.is_empty() {
        return;
    }
    let room = dst.len() - 1;
    let bytes = text.as_bytes();
    let take = room.min(bytes.len());
    dst[..take].copy_from_slice(&bytes[..take]);
}

/// Read a fixed ABI text field as a `&str`, up to the first `NUL`.
pub fn read_text(src: &[u8]) -> &str {
    let end = src.iter().position(|b| *b == 0).unwrap_or(src.len());
    core::str::from_utf8(&src[..end]).unwrap_or("")
}

/// Copy a message into a caller buffer using the two-call protocol: a `cap` of
/// zero reports the required length (including the `NUL`), a positive `cap`
/// copies and truncates.
///
/// Returns the number of bytes the message needs, or `-1` when `buf` is null
/// and `cap` is non-zero.
// The pointer pairs follow the two-call convention the host uses everywhere; the
// caller owns both buffers, so there is nothing this function could validate beyond
// null.
#[allow(clippy::not_unsafe_ptr_arg_deref)]
pub fn copy_message(message: &str, buf: *mut u8, cap: usize) -> i64 {
    let needed = message.len() + 1;
    if cap == 0 {
        return needed as i64;
    }
    if buf.is_null() {
        return -1;
    }
    let dst = unsafe { core::slice::from_raw_parts_mut(buf, cap) };
    write_text(dst, message);
    needed as i64
}

/// The panic barrier every exported symbol runs inside.
///
/// A backend computes on caller memory and must never unwind across the C ABI:
/// the host is a JVM library whose `ffi_guard` depends on panics unwinding
/// *inside* a Rust frame, not through it. A caught panic becomes
/// [`STATUS_INTERNAL`], which the host reports as a device failure and latches.
pub fn guard_status<F>(f: F) -> i32
where
    F: FnOnce() -> i32 + std::panic::UnwindSafe,
{
    match std::panic::catch_unwind(f) {
        Ok(status) => status,
        Err(_) => STATUS_INTERNAL,
    }
}

/// [`guard_status`] for the copy helpers, which answer a length instead.
pub fn guard_len<F>(f: F) -> i64
where
    F: FnOnce() -> i64 + std::panic::UnwindSafe,
{
    std::panic::catch_unwind(f).unwrap_or(-1)
}

// The device layout of the parameter block is part of the contract, so a silent
// change is a compile error rather than a wrong read on the other side.
const _: () = assert!(core::mem::size_of::<MpsKernelParamsV1>() == 48);
