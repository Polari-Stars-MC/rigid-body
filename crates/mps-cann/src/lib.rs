//! The Ascend NPU backend: one shared library that runs the fluid pair stage, the
//! soft-body strain limiter and the rigid contact relaxation through CANN /
//! AscendCL.
//!
//! # What lives here
//!
//! Only device work. The host builds the grid and plans the buckets, packs the
//! edges and the contact CSR, owns the latches and every threshold, and unpacks
//! the results. What crosses is a flat description of already-packed `f32`/`u32`
//! arrays, so this library needs no rapier type and no `f64` type: it sees the
//! same data structs the dispatcher and the host compile against.
//!
//! # Nothing CANN is linked
//!
//! The crate builds on a machine with no CANN toolkit, no Ascend hardware and no
//! `/usr/local/Ascend`. The runtime libraries are opened by name at run time
//! ([`acl`]) and every entry point of the C API is resolved from them; the kernel
//! binaries come either from `MPS_CANN_KERNEL` or from the images `build.rs`
//! compiled and embedded ([`binary`]). A machine without either answers
//! [`mps_gpu_abi::STATUS_BACKEND_UNAVAILABLE`] and the message names exactly what
//! is missing - that is the expected answer there, not a failure.
//!
//! # One device, three stages
//!
//! [`mps_gpu_probe_v1`] opens the device once, describes it, and loads the fluid
//! kernels, because that is the stage almost every deployment uses. The soft and
//! rigid stages are loaded on their first step - a CANN session that never relaxes
//! contacts never pays for their binaries, and there is no run-time compiler that
//! could move that cost into the probe - but they reuse the device the probe
//! opened rather than opening a second one: there is exactly one
//! [`device::Runtime`] per handle, and every handle shares the process-wide
//! initialisation [`acl`] performs.
//!
//! # One initialisation per process
//!
//! `aclInit` is process-wide and `aclFinalize` tears down every context and
//! stream the process created, so the backend initialises CANN on the first probe
//! and never finalises it per handle: releasing a handle closes its own context
//! and stream and leaves the other handles - and the process-wide runtime - alone.
//! That ownership lives in [`acl`], next to the two entry points.
//!
//! # Failure policy
//!
//! Every failure is a status plus a message: a missing library, a missing symbol,
//! no device, no kernel binary, a runtime that refuses a call, a lost device, a
//! mismatched stride. The host turns that into its own one-way latch, which is why
//! this library keeps the message but no latch of its own beyond the health flag.

mod acl;
mod binary;
mod device;
mod fluid_stage;
mod rigid_stage;
mod soft_stage;

use std::sync::Arc;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use mps_gpu_abi as abi;

use crate::device::Status;

/// The backend's own display name.
const NAME: &str = "cann";

/// The reason the last [`mps_gpu_probe_v1`] was refused.
///
/// A failed probe produces no handle, so there is nothing to hang the message on.
/// [`mps_gpu_last_error_v1`] answers it when it is called with a null handle,
/// which is exactly what the dispatcher asks after a library refused to probe:
/// that is how "no libruntime.so here" or "no CANN kernel binary" reaches the
/// host's report.
static LAST_PROBE_ERROR: Mutex<String> = Mutex::new(String::new());

/// The handle the host holds: the described device, the three stages, and the
/// state a step failure is reported through.
struct CannDevice {
    /// The device and its context. The stages hold the same one, which is why a
    /// later stage needs no policy: the device rules were applied when it opened.
    runtime: Arc<device::Runtime>,
    /// The described device.
    info: abi::MpsGpuInfoV1,
    /// The fluid stage, loaded by the probe.
    fluid: fluid_stage::FluidDevice,
    /// The soft-body stage, loaded on first use.
    soft: Option<soft_stage::SoftDevice>,
    /// The contact stage, loaded on first use.
    rigid: Option<rigid_stage::RigidDevice>,
    /// The last failure's message, for [`mps_gpu_last_error_v1`].
    last_error: Mutex<String>,
    /// `false` once a device failure has been seen.
    healthy: AtomicBool,
    /// Reference count, because the host shares one device across pipeline clones.
    refs: AtomicUsize,
}

// The host serialises access to a device behind its own lock; the only shared
// state here is the reference count and the health flag. Everything AscendCL-side
// is reached through the one runtime context and stream, which the runtime
// addresses from any thread.
unsafe impl Send for CannDevice {}
unsafe impl Sync for CannDevice {}

impl CannDevice {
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
unsafe fn device<'a>(handle: abi::DeviceHandle) -> Option<&'a CannDevice> {
    if handle.is_null() {
        return None;
    }
    Some(unsafe { &*(handle as *const CannDevice) })
}

/// Borrow the device mutably, for a step.
///
/// # Safety
///
/// `handle` must be a live handle this library produced, and the caller must hold
/// it exclusively for the call - which the host guarantees by running every step
/// behind its own lock.
unsafe fn device_mut<'a>(handle: abi::DeviceHandle) -> Option<&'a mut CannDevice> {
    if handle.is_null() {
        return None;
    }
    Some(unsafe { &mut *(handle as *mut CannDevice) })
}

/// Turn a stage result into a status, recording the message on failure.
fn finish(device: &CannDevice, result: Result<(), Status>) -> i32 {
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
///
/// # Safety
///
/// No argument is dereferenced; the function is `unsafe` because every symbol in
/// this contract is resolved by the loader and called from C.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_abi_version_v1() -> u32 {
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
        let described = runtime.info();
        let fluid = match fluid_stage::FluidDevice::with_runtime(Arc::clone(&runtime)) {
            Ok(stage) => stage,
            Err((status, message)) => return recorded_probe_failure(status, message),
        };
        let handle = Box::new(CannDevice {
            runtime,
            info: described,
            fluid,
            soft: None,
            rigid: None,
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
            unsafe { drop(Box::from_raw(handle as *mut CannDevice)) };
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
///
/// # Safety
///
/// No argument is dereferenced; the function is `unsafe` because every symbol in
/// this contract is resolved by the loader and called from C.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_backend_count_v1() -> u32 {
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
        if device.soft.is_none() {
            let runtime = Arc::clone(&device.runtime);
            match soft_stage::SoftDevice::with_runtime(runtime) {
                Ok(stage) => device.soft = Some(stage),
                Err((status, message)) => return device.fail(status, message),
            }
        }
        let step = unsafe { *step };
        let out = unsafe { *out };
        let Some(stage) = device.soft.as_mut() else {
            return abi::STATUS_INTERNAL;
        };
        let result = unsafe { stage.step(&step, &out) };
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
        if device.rigid.is_none() {
            let runtime = Arc::clone(&device.runtime);
            match rigid_stage::RigidDevice::with_runtime(runtime) {
                Ok(stage) => device.rigid = Some(stage),
                Err((status, message)) => return device.fail(status, message),
            }
        }
        let step = unsafe { *step };
        let out = unsafe { *out };
        let Some(stage) = device.rigid.as_mut() else {
            return abi::STATUS_INTERNAL;
        };
        let result = unsafe { stage.step(&step, &out) };
        finish(device, result)
    })
}
