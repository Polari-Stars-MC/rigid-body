//! The OpenCL backend: one shared library that runs the fluid pair stage, the
//! soft-body strain limiter and the rigid contact relaxation on an OpenCL 1.2+
//! device.
//!
//! # What lives here
//!
//! Only device work. The host builds the grid and plans the buckets, packs the
//! edges and the contact CSR, owns the latches and every threshold, and unpacks
//! the results. What crosses is a flat description of already-packed `f32`/`u32`
//! arrays, so this library needs no rapier type and no `f64` type: it sees the
//! same data structs the dispatcher and the host compile against.
//!
//! # Why OpenCL
//!
//! It is how the engine reaches Huawei Kirin and Maleoon GPUs, whose drivers
//! expose OpenCL and nothing the other backends can use, and, as a side effect,
//! any older device whose vendor stack offers only OpenCL. It is the last
//! candidate the dispatcher tries, because it has the weakest determinism story
//! of the four: the driver, not the engine, decides how a work-group is scheduled.
//!
//! # Nothing OpenCL is linked
//!
//! The crate builds on a machine with no OpenCL SDK and no headers. The loader
//! ([`driver`]) is opened by name through `libloading` when the host probes the
//! device, and the kernels are OpenCL C strings ([`kernels`]) compiled by the
//! device at that same moment. A machine without a loader, without a platform, or
//! without a device answers [`mps_gpu_abi::STATUS_BACKEND_UNAVAILABLE`] and the
//! message names what is missing - that is the expected answer there, not a
//! failure.
//!
//! # One device, three stages
//!
//! [`mps_gpu_probe_v1`] opens the device once, describes it, and builds all three
//! programs from it - the fluid pair stage, the soft strain limiter and the rigid
//! contact relaxation.
//!
//! The two later stages used to be built on their first step, which put a
//! `clBuildProgram` - the device-side compile, the expensive and failure-prone
//! half - in the middle of a simulation step. Paying it at probe time is a
//! deliberate trade: a session that never relaxes a contact still builds those two
//! programs once, and a device whose compiler refuses one of them is refused at
//! probe time, where the dispatcher can fall through to the next backend, instead
//! of failing the first step that needs it.
//!
//! # Failure policy
//!
//! Every failure is a status plus a message: a missing loader, no platform, no
//! device, a driver that refuses a call, a build that fails (with the device's own
//! build log), a mismatched stride. The host turns that into its own one-way
//! latch, which is why this library keeps the message but no latch of its own
//! beyond the health flag.

mod device;
mod driver;
mod fluid_stage;
mod kernels;
mod rigid_stage;
mod soft_stage;

// The result-code classification is behaviour, not an implementation detail: the
// host latches a device unhealthy on a *loss* and retries on a budget, so which
// status a driver code becomes decides whether the device is closed for the rest
// of the process. `mps-test` pins it in
// `crates/mps-test/tests/opencl_contract.rs`, an integration test that links this
// crate alone - the four backends export the same twelve `mps_gpu_*_v1` symbols,
// so a second backend in that binary would not link. Naming the two items here is
// the narrowest surface that lets the pin exist; the rest of the driver stays
// private, and no `extern "C"` entry or published C ABI changes.
pub use crate::driver::{RESULT_STATUS, status_of};

use std::sync::Arc;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use mps_gpu_abi as abi;

use crate::device::Status;

/// The backend's own display name.
///
/// It is the short candidate name the dispatcher lists beside
/// [`abi::NAME_OPENCL`]'s library stem, not the stem itself: a report reads
/// `opencl`, the same way the CUDA backend reports `cuda`.
const NAME: &str = "opencl";

/// The reason the last [`mps_gpu_probe_v1`] was refused.
///
/// A failed probe produces no handle, so there is nothing to hang the message on.
/// [`mps_gpu_last_error_v1`] answers it when it is called with a null handle,
/// which is exactly what the dispatcher asks after a library refused to probe:
/// that is how "no OpenCL loader here" reaches the host's report.
static LAST_PROBE_ERROR: Mutex<String> = Mutex::new(String::new());

/// The handle the host holds: the described device, the three stages, and the
/// state a step failure is reported through.
struct OpenClDevice {
    /// The described device.
    info: abi::MpsGpuInfoV1,
    /// The pair stage, built by the probe. Every stage holds the `Arc` of the one
    /// runtime they share, so the handle does not keep a fourth reference.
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
// state here is the reference count and the health flag. Everything OpenCL-side
// is reached through one reference-counted context and an in-order queue, which
// the API allows from any thread.
unsafe impl Send for OpenClDevice {}
unsafe impl Sync for OpenClDevice {}

impl OpenClDevice {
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
unsafe fn device<'a>(handle: abi::DeviceHandle) -> Option<&'a OpenClDevice> {
    if handle.is_null() {
        return None;
    }
    Some(unsafe { &*(handle as *const OpenClDevice) })
}

/// Borrow the device mutably, for a step.
///
/// # Safety
///
/// `handle` must be a live handle this library produced, and the caller must hold
/// it exclusively for the call - which the host guarantees by running every step
/// behind its own lock.
unsafe fn device_mut<'a>(handle: abi::DeviceHandle) -> Option<&'a mut OpenClDevice> {
    if handle.is_null() {
        return None;
    }
    Some(unsafe { &mut *(handle as *mut OpenClDevice) })
}

/// Turn a stage result into a status, recording the message on failure.
fn finish(device: &OpenClDevice, result: Result<(), Status>) -> i32 {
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
        let described = runtime.info();
        let fluid = match fluid_stage::FluidDevice::with_runtime(Arc::clone(&runtime)) {
            Ok(stage) => stage,
            Err((status, message)) => return recorded_probe_failure(status, message),
        };
        // The soft and rigid programs are built here rather than on their first
        // step: `clBuildProgram` belongs to the probe, which can be refused and
        // fall through to the next backend, not to a step that was supposed to
        // advance the simulation.
        let soft = match soft_stage::SoftDevice::create(&policy, Arc::clone(&runtime)) {
            Ok(stage) => stage,
            Err((status, message)) => return recorded_probe_failure(status, message),
        };
        let rigid = match rigid_stage::RigidDevice::create(&policy, Arc::clone(&runtime)) {
            Ok(stage) => stage,
            Err((status, message)) => return recorded_probe_failure(status, message),
        };
        let handle = Box::new(OpenClDevice {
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
            unsafe { drop(Box::from_raw(handle as *mut OpenClDevice)) };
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
