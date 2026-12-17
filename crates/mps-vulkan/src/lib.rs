//! The Vulkan backend: the engine's only loadable GPU device library.
//!
//! # What this library is
//!
//! `mps-gpu` opens this shared library at run time and forwards every device
//! call to it. The contract between them is `mps-gpu-abi` version 2: `#[repr(C)]`
//! structs, integer status codes and the eleven symbols in
//! [`abi::DEVICE_SYMBOLS`]. The device computes in `f64`, the same width the host
//! and the CPU reference use, so every array crosses without a conversion and
//! the only difference from the CPU path is the engine that executes the same
//! arithmetic.
//!
//! # Why the code is split this way
//!
//! * `device` owns the driver: instance, physical device, device, queue, command
//!   buffer, fence, descriptor pool, buffers and pipelines.
//! * `fluid` runs the three SPH passes (`gather`, `density`, `force`) over the
//!   host's already ordered particle cloud.
//! * `soft` runs the two strain-limit sweeps (`measure_edges`,
//!   `project_particles`).
//! * `kernels` holds the WGSL sources and the in-process SPIR-V compiler.
//!
//! There is no shader toolchain and no `.spv` file: the shaders are Rust string
//! literals, compiled by `naga` when a stage is built, and the driver receives
//! the words directly.
//!
//! # Failure policy
//!
//! Every failure is a status plus a message: no loader, no adapter, an adapter
//! without `shaderFloat64`, a device that could not be created, a lost device.
//! The message is kept in `Device::last_error` for the host to read; the host
//! owns the one-way latch, so this library only reports health, it does not
//! decide what the session does next.
//!
//! # Threading
//!
//! The host serialises every device call behind its own lock, and one device is
//! shared by the pipeline clones a session makes. `Device` therefore carries
//! the reference count and the health flag atomically and is declared `Send` and
//! `Sync` with that contract as the justification (see the impl block).

mod device;
mod fluid;
mod kernels;
mod soft;

use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use mps_gpu_abi as abi;

/// The backend's own display name, as the dispatcher and the host report it.
const NAME: &str = "vulkan";

/// The handle the host holds.
///
/// The fields are the ABI's description of the device, the health and error
/// state the host polls, and the Vulkan objects themselves.
///
/// The two stages are declared before the context on purpose: a field is dropped
/// in declaration order, so the buffers and pipelines are destroyed while the
/// context that created them is still alive, and the context destroys the driver
/// objects last.
struct Device {
    /// Reference count, because the host shares one device across pipeline
    /// clones.
    refs: AtomicUsize,
    /// `false` once a device failure has been seen.
    healthy: AtomicBool,
    /// The last failure's message, for [`mps_gpu_last_error_v1`].
    last_error: Mutex<String>,
    /// The description handed back to the host.
    info: abi::MpsGpuInfoV1,
    /// The fluid pair stage, built by the probe.
    fluid: fluid::FluidStage,
    /// The soft-body stage, built on first use.
    soft: Option<soft::SoftStage>,
    /// The driver objects, destroyed after both stages.
    context: device::Context,
}

// The host runs every device call behind its own lock and passes the handle
// between threads; the only fields it touches without that lock are the atomic
// reference count and the health flag. The driver objects are not internally
// synchronised, which is exactly why the host must keep serialising access.
unsafe impl Send for Device {}
unsafe impl Sync for Device {}

impl Device {
    /// Record a failure: keep the message and latch the health flag.
    fn fail(&self, status: i32, message: String) -> i32 {
        if let Ok(mut slot) = self.last_error.lock() {
            *slot = message;
        }
        if status == abi::STATUS_DEVICE_LOST || status == abi::STATUS_INTERNAL {
            self.healthy.store(false, Ordering::Relaxed);
        }
        status
    }
}

/// Borrow the device behind a handle.
///
/// # Safety
///
/// `handle` must be a live handle this library produced.
unsafe fn device<'a>(handle: abi::DeviceHandle) -> Option<&'a Device> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: the caller guarantees the handle is live.
    Some(unsafe { &*(handle as *const Device) })
}

/// Borrow the device mutably, for a step.
///
/// # Safety
///
/// `handle` must be a live handle this library produced, and the caller must
/// hold it exclusively for the call - which the host guarantees by running every
/// step behind its own lock.
unsafe fn device_mut<'a>(handle: abi::DeviceHandle) -> Option<&'a mut Device> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: the caller guarantees the handle is live and exclusive.
    Some(unsafe { &mut *(handle as *mut Device) })
}

/// The ABI version this library was built against.
///
/// `guard_len` answers `-1` if the panic barrier ever fires, which as a `u32` is
/// far past [`abi::ABI_VERSION`]: a version that cannot be computed refuses the
/// library instead of claiming to be current.
#[unsafe(no_mangle)]
pub extern "C" fn mps_gpu_abi_version_v1() -> u32 {
    abi::guard_len(|| i64::from(abi::ABI_VERSION)) as u32
}

/// Open a device, describe it and build the fluid stage.
///
/// # Safety
///
/// `policy` must be readable, `info` writable, and `out` a writable handle slot.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_probe_v1(
    policy: *const abi::MpsGpuPolicyV1,
    info: *mut abi::MpsGpuInfoV1,
    out: *mut abi::DeviceHandle,
) -> i32 {
    abi::guard_status(|| {
        if policy.is_null() || info.is_null() || out.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        // SAFETY: the caller guarantees the policy is readable for the call.
        let policy = unsafe { *policy };
        let (context, described) = match device::probe(&policy) {
            Ok(opened) => opened,
            // The probe has no device to hang the message on; the status is the
            // answer the dispatcher and the host turn into their own report.
            Err((status, _message)) => return status,
        };
        // The fluid stage is the one nearly every session uses, so a shader or
        // pipeline problem belongs in the probe, not in the first frame.
        let fluid = match fluid::FluidStage::create(&context) {
            Ok(stage) => stage,
            Err((status, _message)) => return status,
        };
        let device = Box::new(Device {
            refs: AtomicUsize::new(1),
            healthy: AtomicBool::new(true),
            last_error: Mutex::new(String::new()),
            info: described,
            fluid,
            soft: None,
            context,
        });
        // SAFETY: the caller supplied writable out pointers for this call.
        unsafe { *info = described };
        // SAFETY: as above; the box is leaked into the caller's handle and
        // reclaimed by `mps_gpu_release_v1`.
        unsafe { *out = Box::into_raw(device) as abi::DeviceHandle };
        abi::STATUS_OK
    })
}

/// Bump the reference count.
///
/// # Safety
///
/// `handle` must be a live handle this library produced.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_retain_v1(handle: abi::DeviceHandle) -> abi::DeviceHandle {
    // Guarded like every other export: a panic must not unwind into the host,
    // and the counter it would have bumped is not worth crashing it for.
    abi::guard_status(|| {
        if let Some(device) = unsafe { device(handle) } {
            device.refs.fetch_add(1, Ordering::AcqRel);
        }
        abi::STATUS_OK
    });
    handle
}

/// Drop one reference, destroying the device at zero.
///
/// # Safety
///
/// `handle` must be a handle this library produced, with one reference owned by
/// the caller.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_release_v1(handle: abi::DeviceHandle) {
    // Guarded like every other export: `Drop` runs the whole device teardown
    // here, and a panic inside it must not cross the C ABI.
    abi::guard_status(|| {
        let Some(device) = (unsafe { device(handle) }) else {
            return abi::STATUS_OK;
        };
        if device.refs.fetch_sub(1, Ordering::AcqRel) == 1 {
            // SAFETY: the reference count reached zero, so no other handle to
            // this allocation exists and the box can be reclaimed.
            unsafe { drop(Box::from_raw(handle as *mut Device)) };
        }
        abi::STATUS_OK
    });
}

/// Describe the device again.
///
/// # Safety
///
/// `handle` must be live and `info` writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_info_v1(
    handle: *const std::ffi::c_void,
    info: *mut abi::MpsGpuInfoV1,
) -> i32 {
    abi::guard_status(|| {
        let Some(device) = (unsafe { device(handle as abi::DeviceHandle) }) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        if info.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        // SAFETY: the caller supplied a writable slot for this call.
        unsafe { *info = device.info };
        abi::STATUS_OK
    })
}

/// `1` while no device failure has been seen, `0` afterwards.
///
/// # Safety
///
/// `handle` must be live.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_healthy_v1(handle: *const std::ffi::c_void) -> i32 {
    abi::guard_status(|| match unsafe { device(handle as abi::DeviceHandle) } {
        Some(device) => i32::from(device.healthy.load(Ordering::Relaxed)),
        None => 0,
    })
}

/// Copy the last failure message (two-call protocol: `cap == 0` reports the
/// size).
///
/// # Safety
///
/// `handle` must be live; `buf`/`cap` must describe a writable region.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_last_error_v1(
    handle: *const std::ffi::c_void,
    buf: *mut u8,
    cap: usize,
) -> i64 {
    abi::guard_len(|| {
        let message = match unsafe { device(handle as abi::DeviceHandle) } {
            Some(device) => device
                .last_error
                .lock()
                .map(|slot| slot.clone())
                .unwrap_or_default(),
            None => String::new(),
        };
        abi::copy_message(&message, buf, cap)
    })
}

/// The library's own name.
///
/// # Safety
///
/// `buf`/`cap` must describe a writable region.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_backend_name_v1(buf: *mut u8, cap: usize) -> i64 {
    abi::guard_len(|| abi::copy_message(NAME, buf, cap))
}

/// A single-backend library offers exactly one candidate.
///
/// `guard_len` answers `-1` if the panic barrier ever fires, which as a `u32`
/// reports no candidate at all rather than a count the host cannot trust.
#[unsafe(no_mangle)]
pub extern "C" fn mps_gpu_backend_count_v1() -> u32 {
    abi::guard_len(|| 1) as u32
}

/// Run the fluid pair stage.
///
/// # Safety
///
/// `handle` must be live, and `step`/`out` must be pointer-valid with the buffers
/// they describe for the duration of the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_fluid_step_v2(
    handle: abi::DeviceHandle,
    step: *const abi::MpsFluidStepV2,
    out: *mut abi::MpsFluidOutV2,
) -> i32 {
    abi::guard_status(|| {
        let Some(device) = (unsafe { device_mut(handle) }) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        if step.is_null() || out.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        // SAFETY: the caller supplied readable and writable structs for the
        // call, and the ranges behind their pointers are documented in the ABI.
        let step = unsafe { &*step };
        // SAFETY: as above.
        let out = unsafe { &*out };
        match unsafe { device.fluid.step(&mut device.context, step, out) } {
            Ok(()) => abi::STATUS_OK,
            Err((status, message)) => device.fail(status, message),
        }
    })
}

/// Run the soft strain limiter.
///
/// # Safety
///
/// `handle` must be live, and `step`/`out` must be pointer-valid with the buffers
/// they describe for the duration of the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_soft_step_v2(
    handle: abi::DeviceHandle,
    step: *const abi::MpsSoftStepV2,
    out: *mut abi::MpsSoftOutV2,
) -> i32 {
    abi::guard_status(|| {
        let Some(device) = (unsafe { device_mut(handle) }) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        if step.is_null() || out.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        // The soft stage is built on first use: a session that never applies the
        // limit never pays for these two pipelines.
        if device.soft.is_none() {
            match soft::SoftStage::create(&device.context) {
                Ok(stage) => device.soft = Some(stage),
                Err((status, message)) => return device.fail(status, message),
            }
        }
        let Some(stage) = device.soft.as_mut() else {
            return abi::STATUS_INTERNAL;
        };
        // SAFETY: the caller supplied readable and writable structs for the
        // call, and the ranges behind their pointers are documented in the ABI.
        let step = unsafe { &*step };
        // SAFETY: as above.
        let out = unsafe { &*out };
        match unsafe { stage.step(&mut device.context, step, out) } {
            Ok(()) => abi::STATUS_OK,
            Err((status, message)) => device.fail(status, message),
        }
    })
}
