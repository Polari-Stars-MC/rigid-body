//! The GPU dispatcher: one stable address for the host to open, whichever
//! device backend a machine can actually run.
//!
//! # Position in the stack
//!
//! ```text
//! mps-core --dlopen--> mps-gpu (this library) --dlopen--> mps-wgpu
//!                                              \---------> mps-cuda
//! ```
//!
//! The host knows nothing about adapters, drivers or graphics APIs. It opens
//! this library, calls `mps_gpu_probe_v1`, and from then on talks to whatever
//! device came back. This library knows nothing about rapier, `f64` host data or
//! step policy; it forwards the same `mps_gpu_*_v1` names a backend exports.
//!
//! # Why the extra hop is worth it
//!
//! The alternative - the host opening whichever backend it guesses - puts the
//! candidate order, the fallback on a refused device, and the "which library did
//! I actually get" report into the host, where every new vendor would touch code
//! that also owns shaders and buffers. Here, a new backend is one entry in
//! [`backend::CANDIDATES`] and nothing else changes.
//!
//! # Selection
//!
//! 1. An explicit selection (`mps_gpu_select_backend_v1`) wins: a candidate name
//!    or a path to one library.
//! 2. Otherwise `MPS_GPU_BACKEND` (names, comma separated) orders the
//!    candidates, then the default order: CANN, CUDA, wgpu, OpenCL.
//! 3. Each candidate is tried in turn; a library that will not load, or a probe
//!    that reports no usable adapter, moves on to the next one.
//!
//! A pinned selection does not fall back: asking for a backend and silently
//! getting another one is exactly the kind of guess this design refuses to make.

mod backend;

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

use mps_gpu_abi as abi;

/// Error text, kept as an owned string because it is produced on the library
/// side and read by the host through the two-call protocol.
type Text = String;

/// Process-wide selection state.
struct Registry {
    /// A pinned backend, from `mps_gpu_select_backend_v1`.
    forced: Option<Arc<backend::Backend>>,
    /// The backend that last produced a device, for the report.
    selected: Option<Arc<backend::Backend>>,
    /// Why the last probe failed, for the report.
    last_error: Text,
}

/// The process-wide selection state.
static REGISTRY: OnceLock<Mutex<Registry>> = OnceLock::new();

/// Lock the registry.
fn registry() -> impl std::ops::DerefMut<Target = Registry> {
    REGISTRY
        .get_or_init(|| {
            Mutex::new(Registry {
                forced: None,
                selected: None,
                last_error: Text::new(),
            })
        })
        .lock()
        .expect("the registry is only touched in panic-free sections")
}

/// One device: the backend that owns it, the handle it gave us, and our own
/// reference count, because the host's pipelines share one device across clones.
struct Device {
    backend: Arc<backend::Backend>,
    inner: abi::DeviceHandle,
    refs: AtomicUsize,
    last_error: Mutex<Text>,
}

// The host serialises access to a device behind its own lock and the backend
// owns everything that is not atomic; the handle itself only carries the
// reference count as shared state.
unsafe impl Send for Device {}
unsafe impl Sync for Device {}

impl Device {
    /// Copy the backend's last error into our own text.
    fn refresh_error(&self) {
        let needed = unsafe { self.backend.last_error(self.inner, std::ptr::null_mut(), 0) };
        let message = if needed > 1 {
            let mut buf = vec![0u8; needed as usize];
            let written = unsafe {
                self.backend
                    .last_error(self.inner, buf.as_mut_ptr(), buf.len())
            };
            if written > 0 {
                abi::read_text(&buf).to_string()
            } else {
                Text::new()
            }
        } else {
            Text::new()
        };
        if let Ok(mut slot) = self.last_error.lock() {
            *slot = message;
        }
    }

    /// Keep the backend's message for a failing status.
    fn status(&self, raw: i32) -> i32 {
        if raw != abi::STATUS_OK {
            self.refresh_error();
        }
        raw
    }
}

/// Borrow the device behind a raw handle.
///
/// # Safety
///
/// `handle` must be a live handle this library produced.
unsafe fn device<'a>(handle: abi::DeviceHandle) -> Option<&'a Device> {
    if handle.is_null() {
        return None;
    }
    Some(unsafe { &*(handle as *const Device) })
}

/// The default text of an empty report.
const NO_BACKEND: &str = "mps-gpu (no backend loaded)";

/// The library's own version marker.
///
/// `guard_len` answers `-1` if the panic barrier ever fires, which as a `u32` is
/// far past [`abi::ABI_VERSION`]: a version that cannot be computed refuses the
/// library instead of claiming to be current.
#[unsafe(no_mangle)]
pub extern "C" fn mps_gpu_abi_version_v1() -> u32 {
    abi::guard_len(|| i64::from(abi::ABI_VERSION)) as u32
}

/// Create a device and describe it.
///
/// # Safety
///
/// `policy` must point at a live [`abi::MpsGpuPolicyV1`], `info` at a writable
/// [`abi::MpsGpuInfoV1`], and `out` at a writable handle slot.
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
        // The policy says the device must not be touched: answer before a driver
        // is even searched for, so `GpuMode::Off` keeps its guarantee.
        if policy.mode == abi::MODE_OFF {
            return abi::STATUS_DISABLED;
        }

        let forced = registry().forced.clone();

        let mut last_status = abi::STATUS_LIBRARY_MISSING;
        let mut last_error = Text::new();

        let attempts: Vec<Result<Arc<backend::Backend>, String>> = match forced {
            Some(forced) => vec![Ok(forced)],
            None => backend::candidate_order()
                .into_iter()
                .map(|(name, stem)| backend::open_candidate(&name, &stem))
                .collect(),
        };

        for attempt in attempts {
            let opened = match attempt {
                Ok(opened) => opened,
                Err(error) => {
                    last_error = error;
                    last_status = abi::STATUS_LIBRARY_MISSING;
                    continue;
                }
            };

            let mut handle: abi::DeviceHandle = std::ptr::null_mut();
            let mut described = abi::MpsGpuInfoV1::default();
            let raw = unsafe { opened.probe(&policy, &mut described, &mut handle) };
            if raw == abi::STATUS_OK && !handle.is_null() {
                unsafe { *info = described };
                let device = Box::new(Device {
                    backend: Arc::clone(&opened),
                    inner: handle,
                    refs: AtomicUsize::new(1),
                    last_error: Mutex::new(Text::new()),
                });
                unsafe { *out = Box::into_raw(device) as abi::DeviceHandle };
                let mut state = registry();
                state.selected = Some(opened);
                state.last_error.clear();
                return abi::STATUS_OK;
            }

            // A missing adapter or an unusable driver is the next candidate's
            // business; anything else is a decision, so it stops the search.
            last_status = if raw == abi::STATUS_OK {
                abi::STATUS_INIT_FAILED
            } else {
                raw
            };
            last_error = format!(
                "{} ({}) refused the probe with status {last_status}",
                opened.display,
                opened.path.display()
            );
            if !matches!(
                last_status,
                abi::STATUS_NO_ADAPTER
                    | abi::STATUS_INIT_FAILED
                    | abi::STATUS_BACKEND_UNAVAILABLE
                    | abi::STATUS_LIBRARY_MISSING
                    | abi::STATUS_PRECISION_MISMATCH
            ) {
                break;
            }
        }

        registry().last_error = last_error;
        last_status
    })
}

/// Bump a device's reference count and return the same handle.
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

/// Drop one reference; the device is destroyed at zero.
///
/// # Safety
///
/// `handle` must be a handle this library produced, and the caller must own one
/// reference to it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_release_v1(handle: abi::DeviceHandle) {
    // Guarded like every other export: `Drop` runs the backend's device teardown
    // here, and a panic inside it must not cross the C ABI.
    abi::guard_status(|| {
        let Some(device) = (unsafe { device(handle) }) else {
            return abi::STATUS_OK;
        };
        if device.refs.fetch_sub(1, Ordering::AcqRel) == 1 {
            let backend = Arc::clone(&device.backend);
            let inner = device.inner;
            unsafe { drop(Box::from_raw(handle as *mut Device)) };
            unsafe { backend.release(inner) };
        }
        abi::STATUS_OK
    });
}

/// Describe a live device.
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
        let raw = unsafe { device.backend.info(device.inner, info) };
        device.status(raw)
    })
}

/// `1` while the device has never failed, `0` after it latched a failure.
///
/// # Safety
///
/// `handle` must be live.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_healthy_v1(handle: *const std::ffi::c_void) -> i32 {
    abi::guard_status(|| match unsafe { device(handle as abi::DeviceHandle) } {
        Some(device) => unsafe { device.backend.healthy(device.inner) },
        None => 0,
    })
}

/// Copy the last error message (two-call protocol: `cap == 0` reports the size).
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
        let text = match unsafe { device(handle as abi::DeviceHandle) } {
            Some(device) => device
                .last_error
                .lock()
                .map(|slot| slot.clone())
                .unwrap_or_default(),
            None => registry().last_error.clone(),
        };
        abi::copy_message(&text, buf, cap)
    })
}

/// Run the fluid pair stage on the device.
///
/// # Safety
///
/// `handle` must be live; `step` and `out` must be pointer-valid with the
/// buffers they describe, which the host guarantees for the duration of the
/// call.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_fluid_step_v1(
    handle: abi::DeviceHandle,
    step: *const abi::MpsFluidStepV1,
    out: *mut abi::MpsFluidOutV1,
) -> i32 {
    abi::guard_status(|| {
        let Some(device) = (unsafe { device(handle) }) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        if step.is_null() || out.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        let raw = unsafe { device.backend.fluid_step(device.inner, step, out) };
        device.status(raw)
    })
}

/// Run the soft strain limiter on the device.
///
/// # Safety
///
/// `handle` must be live; `step` and `out` must be pointer-valid with the
/// buffers they describe.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_soft_step_v1(
    handle: abi::DeviceHandle,
    step: *const abi::MpsSoftStepV1,
    out: *mut abi::MpsSoftOutV1,
) -> i32 {
    abi::guard_status(|| {
        let Some(device) = (unsafe { device(handle) }) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        if step.is_null() || out.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        let raw = unsafe { device.backend.soft_step(device.inner, step, out) };
        device.status(raw)
    })
}

/// Run the rigid contact relaxation on the device.
///
/// # Safety
///
/// `handle` must be live; `step` and `out` must be pointer-valid with the
/// buffers they describe.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_rigid_step_v1(
    handle: abi::DeviceHandle,
    step: *const abi::MpsRigidStepV1,
    out: *mut abi::MpsRigidOutV1,
) -> i32 {
    abi::guard_status(|| {
        let Some(device) = (unsafe { device(handle) }) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        if step.is_null() || out.is_null() {
            return abi::STATUS_INVALID_ARGUMENT;
        }
        let raw = unsafe { device.backend.rigid_step(device.inner, step, out) };
        device.status(raw)
    })
}

/// The name of the backend in use, or the "nothing loaded" marker.
///
/// # Safety
///
/// `buf`/`cap` must describe a writable region.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_backend_name_v1(buf: *mut u8, cap: usize) -> i64 {
    abi::guard_len(|| {
        let name = match registry().selected.as_ref() {
            Some(backend) => backend.display.clone(),
            None => NO_BACKEND.to_string(),
        };
        abi::copy_message(&name, buf, cap)
    })
}

/// How many candidate backends this build can offer.
///
/// `guard_len` answers `-1` if the panic barrier ever fires, which as a `u32`
/// reports no candidate at all rather than a count the host cannot trust.
#[unsafe(no_mangle)]
pub extern "C" fn mps_gpu_backend_count_v1() -> u32 {
    abi::guard_len(|| backend::candidate_order().len() as i64) as u32
}

/// The name of candidate `index`.
///
/// # Safety
///
/// `buf`/`cap` must describe a writable region.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_backend_at_v1(index: u32, buf: *mut u8, cap: usize) -> i64 {
    abi::guard_len(|| {
        let order = backend::candidate_order();
        let Some((name, _)) = order.get(index as usize) else {
            return -1;
        };
        abi::copy_message(name, buf, cap)
    })
}

/// Pin a backend: a candidate name (`cuda`, `wgpu`), a path to one library, or
/// an empty string to clear the pin.
///
/// # Safety
///
/// `name`/`len` must describe a readable UTF-8 region, or `name` may be null
/// when `len` is zero.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn mps_gpu_select_backend_v1(name: *const u8, len: usize) -> i32 {
    abi::guard_status(|| {
        if len == 0 || name.is_null() {
            registry().forced = None;
            return abi::STATUS_OK;
        }
        let bytes = unsafe { std::slice::from_raw_parts(name, len) };
        let Ok(text) = std::str::from_utf8(bytes) else {
            return abi::STATUS_INVALID_ARGUMENT;
        };
        let text = text.trim();
        if text.is_empty() {
            registry().forced = None;
            return abi::STATUS_OK;
        }

        let opened = match backend::CANDIDATES
            .iter()
            .find(|(candidate, _)| candidate.eq_ignore_ascii_case(text))
        {
            Some((candidate, stem)) => backend::open_candidate(candidate, stem),
            None => {
                let path = std::path::Path::new(text);
                if !looks_like_path(text) || !path.is_file() {
                    return abi::STATUS_INVALID_ARGUMENT;
                }
                unsafe { backend::open(path) }.map(Arc::new)
            }
        };

        match opened {
            Ok(opened) => {
                let mut state = registry();
                state.forced = Some(opened);
                state.last_error.clear();
                abi::STATUS_OK
            }
            Err(error) => {
                registry().last_error = error;
                abi::STATUS_LIBRARY_MISSING
            }
        }
    })
}

/// Whether a selection string is a filesystem path rather than a candidate name.
fn looks_like_path(text: &str) -> bool {
    text.contains('/')
        || text.contains('\\')
        || text.ends_with(".dll")
        || text.ends_with(".so")
        || text.ends_with(".dylib")
}
