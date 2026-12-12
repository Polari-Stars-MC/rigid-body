//! The CUDA backend: one shared library that runs the fluid pair stage, the
//! soft-body strain limiter and the rigid contact relaxation on an NVIDIA GPU.
//!
//! # What lives here
//!
//! Only device work. The host builds the grid and plans the buckets, packs the
//! edges and the contact CSR, owns the latches and every threshold, and unpacks
//! the results. What crosses is a flat description of already-packed `f32`/`u32`
//! arrays, so this library needs no rapier type and no `f64` type: it sees the
//! same data structs the dispatcher and the host compile against.
//!
//! # Nothing CUDA is linked
//!
//! The crate builds on a machine with no CUDA toolkit and no `nvcc`. The driver
//! ([`driver`]) and the run-time compiler ([`nvrtc`]) are opened by name through
//! `libloading` when the host probes the device, and the kernels are CUDA C
//! strings ([`kernels`]) compiled to PTX at that same moment. A machine without
//! either library, or without a device, answers
//! [`mps_gpu_abi::STATUS_BACKEND_UNAVAILABLE`] and the message names what is
//! missing - that is the expected answer there, not a failure.
//!
//! # One device, three stages
//!
//! [`mps_gpu_probe_v1`] is the only place a device is opened: it opens and
//! describes it, publishes it in the process-wide slot ([`driver`]), and builds
//! all three kernel sets from it - the fluid pair stage, the soft strain limiter
//! and the rigid contact relaxation.
//!
//! The two later stages used to be built on their first step, which put an NVRTC
//! compile - and, because the probe never published its device, a second driver
//! load and `cuInit` - in the middle of a simulation step. Paying it at probe
//! time is a deliberate trade: a session that never relaxes a contact still
//! compiles those two kernel sets once, and a machine whose NVRTC cannot compile
//! one of them is refused at probe time, where the dispatcher can fall through to
//! the next backend, instead of failing the first step that needs it.
//!
//! # Failure policy
//!
//! Every failure is a status plus a message: a missing library, no device, a
//! driver that refuses a call, a lost device, a mismatched stride. The host turns
//! that into its own one-way latch, which is why this library keeps the message
//! but no latch of its own beyond the health flag.

mod device;
mod driver;
mod fluid_stage;
mod kernels;
mod nvrtc;
mod rigid_stage;
mod soft_stage;

// The classification is pure and reviewable on its own, so the mirror in
// `mps-test` pins it row by row without a GPU (POA s208). Rust-visible only:
// no new C symbol, and the published ABI is untouched.
pub use driver::{RESULT_STATUS, status_of};

use std::sync::Arc;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use mps_gpu_abi as abi;

use crate::device::Status;

/// The backend's own display name.
const NAME: &str = "cuda";

/// The reason the last [`mps_gpu_probe_v1`] was refused.
///
/// A failed probe produces no handle, so there is nothing to hang the message on.
/// [`mps_gpu_last_error_v1`] answers it when it is called with a null handle,
/// which is exactly what the dispatcher asks after a library refused to probe:
/// that is how "no NVRTC library here" reaches the host's report.
static LAST_PROBE_ERROR: Mutex<String> = Mutex::new(String::new());

/// The handle the host holds: the described device, the three stages, and the
/// state a step failure is reported through.
struct CudaDevice {
    /// The described device.
    info: abi::MpsGpuInfoV1,
    /// The pair stage, built by the probe.
    fluid: fluid_stage::FluidDevice,
    /// The soft-body stage, built by the probe.
    soft: soft_stage::SoftDevice,
    /// The contact stage, built by the probe.
    rigid: rigid_stage::RigidDevice,
    /// The last failure's message, for [`mps_gpu_last_error_v1`].
    last_error: Mutex<String>,
    /// `false` once a device failure has been seen.
    healthy: AtomicBool,
    /// Reference count, because the host shares one device across pipeline clones.
    refs: AtomicUsize,
}

// The host serialises access to a device behind its own lock; the only shared
// state here is the reference count and the health flag. Everything CUDA-side is
// reached through the primary context, which the driver allows from any thread.
unsafe impl Send for CudaDevice {}
unsafe impl Sync for CudaDevice {}

impl CudaDevice {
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
unsafe fn device<'a>(handle: abi::DeviceHandle) -> Option<&'a CudaDevice> {
    if handle.is_null() {
        return None;
    }
    Some(unsafe { &*(handle as *const CudaDevice) })
}

/// Borrow the device mutably, for a step.
///
/// # Safety
///
/// `handle` must be a live handle this library produced, and the caller must hold
/// it exclusively for the call - which the host guarantees by running every step
/// behind its own lock.
unsafe fn device_mut<'a>(handle: abi::DeviceHandle) -> Option<&'a mut CudaDevice> {
    if handle.is_null() {
        return None;
    }
    Some(unsafe { &mut *(handle as *mut CudaDevice) })
}

/// Turn a stage result into a status, recording the message on failure.
fn finish(device: &CudaDevice, result: Result<(), Status>) -> i32 {
    match result {
        Ok(()) => abi::STATUS_OK,
        Err((status, message)) => device.fail(status, message),
    }
}

/// Keep a refused probe's message for [`mps_gpu_last_error_v1`] and answer the
/// status.
fn recorded_probe_failure(status: i32, message: String) -> i32 {
    if let Ok(mut slot) = LAST_PROBE_ERROR.lock() {
        *slot = message;
    }
    status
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

/// Open a device and describe it.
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
        let policy = unsafe { *policy };
        let runtime = match device::Runtime::probe(&policy) {
            Ok(runtime) => Arc::new(runtime),
            Err((status, message)) => return recorded_probe_failure(status, message),
        };
        // Publish the device before the first stage is built: the stages take it
        // from the process-wide slot, so this probe is the only place a device is
        // opened for this handle.
        driver::publish_runtime(&runtime);
        let described = runtime.info();
        let fluid = match fluid_stage::FluidDevice::with_runtime(Arc::clone(&runtime)) {
            Ok(stage) => stage,
            Err((status, message)) => return recorded_probe_failure(status, message),
        };
        // The soft and rigid kernel sets are built here rather than on their first
        // step: the NVRTC compile belongs to the probe, which can be refused and
        // fall through to the next backend, not to a step that was supposed to
        // advance the simulation.
        let soft = match soft_stage::SoftDevice::create(&policy) {
            Ok(stage) => stage,
            Err((status, message)) => return recorded_probe_failure(status, message),
        };
        let rigid = match rigid_stage::RigidDevice::create(&policy) {
            Ok(stage) => stage,
            Err((status, message)) => return recorded_probe_failure(status, message),
        };
        let handle = Box::new(CudaDevice {
            info: described,
            fluid,
            soft,
            rigid,
            last_error: Mutex::new(String::new()),
            healthy: AtomicBool::new(true),
            refs: AtomicUsize::new(1),
        });
        unsafe { *info = described };
        unsafe { *out = Box::into_raw(handle) as abi::DeviceHandle };
        if let Ok(mut slot) = LAST_PROBE_ERROR.lock() {
            slot.clear();
        }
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
/// `handle` must be a handle this library produced with one reference owned by
/// the caller.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_release_v1(handle: abi::DeviceHandle) {
    // Guarded like every other export: `Drop` runs device teardown here, and a
    // panic inside it must not cross the C ABI.
    abi::guard_status(|| {
        let Some(device) = (unsafe { device(handle) }) else {
            return abi::STATUS_OK;
        };
        if device.refs.fetch_sub(1, Ordering::AcqRel) == 1 {
            unsafe { drop(Box::from_raw(handle as *mut CudaDevice)) };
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

/// Copy the last failure message (two-call protocol: `cap == 0` reports the size).
///
/// A null handle answers the reason the last probe was refused, so a host that
/// never received a device can still report why.
///
/// # Safety
///
/// `handle` must be live or null; `buf`/`cap` must describe a writable region.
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
            None => LAST_PROBE_ERROR
                .lock()
                .map(|slot| slot.clone())
                .unwrap_or_default(),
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

/// A single-backend library offers one candidate.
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
pub unsafe extern "C" fn mps_gpu_fluid_step_v1(
    handle: abi::DeviceHandle,
    step: *const abi::MpsFluidStepV1,
    out: *mut abi::MpsFluidOutV1,
) -> i32 {
    abi::guard_status(|| {
        let Some(device) = (unsafe { device_mut(handle) }) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        if step.is_null() || out.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        let step = unsafe { *step };
        let out = unsafe { *out };
        let result = unsafe { device.fluid.step(&step, &out) };
        finish(device, result)
    })
}

/// Run the soft strain limiter.
///
/// # Safety
///
/// `handle` must be live, and `step`/`out` must be pointer-valid with the buffers
/// they describe for the duration of the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_soft_step_v1(
    handle: abi::DeviceHandle,
    step: *const abi::MpsSoftStepV1,
    out: *mut abi::MpsSoftOutV1,
) -> i32 {
    abi::guard_status(|| {
        let Some(device) = (unsafe { device_mut(handle) }) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        if step.is_null() || out.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        let step = unsafe { *step };
        let out = unsafe { *out };
        let result = unsafe { device.soft.step(&step, &out) };
        finish(device, result)
    })
}

/// Run the rigid contact relaxation.
///
/// # Safety
///
/// `handle` must be live, and `step`/`out` must be pointer-valid with the buffers
/// they describe for the duration of the call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_rigid_step_v1(
    handle: abi::DeviceHandle,
    step: *const abi::MpsRigidStepV1,
    out: *mut abi::MpsRigidOutV1,
) -> i32 {
    abi::guard_status(|| {
        let Some(device) = (unsafe { device_mut(handle) }) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        if step.is_null() || out.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        let step = unsafe { *step };
        let out = unsafe { *out };
        let result = unsafe { device.rigid.step(&step, &out) };
        finish(device, result)
    })
}
