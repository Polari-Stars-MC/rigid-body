//! The CUDA driver: the shared library opened at run time, the entry points
//! resolved from it, and the device objects the stages allocate on it.
//!
//! # Nothing is linked
//!
//! This crate is built on machines that have no CUDA toolkit, so not one CUDA
//! symbol is linked and no build script or `#[link]` attribute exists. The driver
//! library is opened by name at run time and every entry point is resolved with
//! `libloading`; a machine without `nvcuda` still builds and loads this library,
//! it just answers [`abi::STATUS_BACKEND_UNAVAILABLE`] and says which library is
//! missing.
//!
//! # The subset that is bound
//!
//! Only what the three stages use: initialisation, the single device, its primary
//! context, host/device memory transfers, the module loader and the launcher. The
//! runtime API (`cudaMalloc`, `cudaMemcpy`) is deliberately not used - the driver
//! API is what a library that must coexist with a host process should touch, and
//! it needs no `cudart`.
//!
//! # Context discipline
//!
//! The primary context of device 0 is retained once per [`Context`] and made
//! current whenever an operation needs it, so the library works from whichever
//! host thread the caller uses. Every allocation, module and kernel holds an
//! `Arc<Context>`, which guarantees the context outlives its objects no matter in
//! which order a stage's fields are dropped.

use std::ffi::{CStr, c_char, c_void};
use std::sync::{Arc, Mutex, Weak};

use libloading::Library;
use mps_gpu_abi as abi;

use crate::device::{Runtime, Status, unavailable};

/// `CUresult`: the driver's status code.
pub type CuResult = i32;
/// `CUdevice`: an ordinal, not a pointer.
pub type CuDevice = i32;
/// `CUcontext`: the primary context of the selected device.
pub type CuContext = *mut c_void;
/// `CUmodule`: a loaded PTX module.
pub type CuModule = *mut c_void;
/// `CUfunction`: one kernel of a module.
pub type CuFunction = *mut c_void;
/// `CUdeviceptr`: a device address, widened to 64 bits by the driver API.
pub type CuDevicePtr = u64;
/// `CUstream`: the default stream, which is `0`.
pub type CuStream = *mut c_void;

/// `CUDA_SUCCESS`.
const CUDA_SUCCESS: CuResult = 0;

/// `CUDA_ERROR_OUT_OF_MEMORY`: the driver could not reserve the bytes asked
/// for.
const CUDA_ERROR_OUT_OF_MEMORY: CuResult = 2;
/// `CUDA_ERROR_NOT_INITIALIZED`: no context has been initialised yet.
const CUDA_ERROR_NOT_INITIALIZED: CuResult = 3;
/// `CUDA_ERROR_DEINITIALIZED`: the context was already shut down.
const CUDA_ERROR_DEINITIALIZED: CuResult = 4;
/// `CUDA_ERROR_NO_DEVICE`: no device this driver can use.
const CUDA_ERROR_NO_DEVICE: CuResult = 100;
/// `CUDA_ERROR_INVALID_DEVICE`: the device ordinal does not exist.
const CUDA_ERROR_INVALID_DEVICE: CuResult = 101;
/// `CUDA_ERROR_INVALID_CONTEXT`: the context is not usable any more.
const CUDA_ERROR_INVALID_CONTEXT: CuResult = 201;
/// `CUDA_ERROR_ECC_UNCORRECTABLE`: an uncorrectable memory fault on the device.
const CUDA_ERROR_ECC_UNCORRECTABLE: CuResult = 212;
/// `CUDA_ERROR_CONTEXT_IS_DESTROYED`: the context was destroyed.
const CUDA_ERROR_CONTEXT_IS_DESTROYED: CuResult = 218;

// ── Result classification ────────────────────────────────────────────────────
//
// The host latches a device unhealthy on a *loss* (`STATUS_DEVICE_LOST`, and
// `STATUS_INTERNAL`, which it maps onto the same reason) and keeps it on a
// budget, so what a driver failure is *classified* as is behaviour, not
// cosmetics: an out-of-memory grow that answered "device lost" would refuse every
// later step, smaller ones included, on a device that is perfectly alive. The
// three classes below are the three answers a driver failure can honestly get.

/// The status every classified driver result code maps to.
///
/// * a memory exhaustion is a **budget**: the device is alive, a smaller step
///   still runs, and it must not close the device for good;
/// * a context that was never initialised, or already shut down, is an
///   **initialisation** answer: the library is being used outside its lifetime;
/// * only a device that stopped existing - no device, an ordinal that does not
///   exist, a context that was destroyed, an uncorrectable ECC fault - is a
///   **loss**, which is the one class the host turns into a one-way latch.
///
/// A code outside this table is a call the driver refused for a reason this
/// table does not name; [`status_of`] answers it with the catch-all documented
/// there, which is deliberately *not* a loss.
pub const RESULT_STATUS: &[(CuResult, i32)] = &[
    // Out of device memory: the answer is a budget, not a loss. `cuMemAlloc`
    // answers this when a grow does not fit, and the host's latch turns on the
    // difference between this code and a loss.
    (CUDA_ERROR_OUT_OF_MEMORY, abi::STATUS_BUDGET_EXCEEDED),
    // A context that is not (or no longer) initialised.
    (CUDA_ERROR_NOT_INITIALIZED, abi::STATUS_INIT_FAILED),
    (CUDA_ERROR_DEINITIALIZED, abi::STATUS_INIT_FAILED),
    // A device that stopped existing: the one class that is a real loss.
    (CUDA_ERROR_NO_DEVICE, abi::STATUS_DEVICE_LOST),
    (CUDA_ERROR_INVALID_DEVICE, abi::STATUS_DEVICE_LOST),
    (CUDA_ERROR_INVALID_CONTEXT, abi::STATUS_DEVICE_LOST),
    (CUDA_ERROR_CONTEXT_IS_DESTROYED, abi::STATUS_DEVICE_LOST),
    (CUDA_ERROR_ECC_UNCORRECTABLE, abi::STATUS_DEVICE_LOST),
];

/// The status one driver result code means.
///
/// A pure function of the code - no driver, no context - so the mapping can be
/// pinned and reviewed on its own: the mirror in `mps-test` pins this table row
/// by row, because a host that read an out-of-memory grow as a lost device
/// would refuse the next, smaller step.
///
/// # The catch-all
///
/// A code the table does not name answers [`abi::STATUS_BUDGET_EXCEEDED`], like an
/// allocation that did not fit. The table above names every code that *is* a loss,
/// so an unclassified one has no evidence behind a claim that the device is gone;
/// and a loss is exactly the class the host turns into a one-way latch, which would
/// close a live device for the rest of the process on nothing more than an unknown
/// number. A budget is the one answer the host keeps the device for: the step falls
/// back to the CPU and the next one is free to try the driver again.
///
/// The cost is stated rather than hidden: a device that is genuinely gone answers a
/// budget on each step - one refused call, one warning, a CPU step - instead of
/// latching once. That is a deliberate trade, and it is the same one `mps-cann`
/// makes for every code it cannot classify: only a code this crate has verified to
/// mean "the device is gone" may close it.
pub fn status_of(code: CuResult) -> i32 {
    if code == CUDA_SUCCESS {
        return abi::STATUS_OK;
    }
    RESULT_STATUS
        .iter()
        .find(|(classified, _)| *classified == code)
        .map(|(_, status)| *status)
        .unwrap_or(abi::STATUS_BUDGET_EXCEEDED)
}

// ── The device the stages share ──────────────────────────────────────────────

/// The device the probe opened, published for the stages built from it.
///
/// The probe is the only place a device is opened: it describes it, publishes it
/// here, and then hands it to the three stages - the fluid stage takes the `Arc`
/// directly, the soft and rigid stages ask for it through [`shared_runtime`].
/// Without this, a stage built after the probe found the slot empty and opened a
/// second device under its own policy, which meant a second driver load,
/// `cuInit` and NVRTC open on the same machine before the first contact step
/// could run.
///
/// The slot is weak on purpose: the device dies with the last stage that holds
/// it, and a probe after that opens the next one. A later probe replaces the
/// value, so the slot always names the most recently opened device.
static STAGE_RUNTIME: Mutex<Option<Weak<Runtime>>> = Mutex::new(None);

/// The device in the slot, or `None` when it is empty or its last owner went
/// away.
fn staged_runtime() -> Option<Arc<Runtime>> {
    STAGE_RUNTIME.lock().ok()?.as_ref().and_then(Weak::upgrade)
}

/// Publish the device a probe just opened, so the stages it builds reuse it.
///
/// This is the probe's half of the sharing, and it has to run before the first
/// stage is built: a stage that found an empty slot would open a second device
/// under the policy it was given instead of the one the probe validated.
pub fn publish_runtime(runtime: &Arc<Runtime>) {
    if let Ok(mut live) = STAGE_RUNTIME.lock() {
        *live = Some(Arc::downgrade(runtime));
    }
}

/// The device the stages share, opened on the first call and reused after it.
///
/// The stage constructors call this, and the probe has normally published
/// already, so the answer is the device the probe described rather than a second
/// one. `policy` is the one the probe was given, and it applies only when this
/// call has to open the device itself; a live device was already gated by the
/// probe that opened it, under its own caller's policy.
pub fn shared_runtime(policy: &abi::MpsGpuPolicyV1) -> Result<Arc<Runtime>, Status> {
    if let Some(live) = staged_runtime() {
        return Ok(live);
    }
    let runtime = Arc::new(Runtime::probe(policy)?);
    publish_runtime(&runtime);
    Ok(runtime)
}

/// `CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR`.
const ATTR_COMPUTE_CAPABILITY_MAJOR: i32 = 75;
/// `CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR`.
const ATTR_COMPUTE_CAPABILITY_MINOR: i32 = 76;

// ── Entry point signatures ────────────────────────────────────────────────────
//
// Hand-written `extern "system"` signatures, one type alias per call, so the
// `libloading` lookup is typed at compile time instead of cast at every use.

type CuInitFn = unsafe extern "system" fn(u32) -> CuResult;
type CuDeviceGetCountFn = unsafe extern "system" fn(*mut i32) -> CuResult;
type CuDeviceGetFn = unsafe extern "system" fn(*mut CuDevice, i32) -> CuResult;
type CuDeviceGetNameFn = unsafe extern "system" fn(*mut c_char, i32, CuDevice) -> CuResult;
type CuDeviceGetAttributeFn = unsafe extern "system" fn(*mut i32, i32, CuDevice) -> CuResult;
type CuDriverGetVersionFn = unsafe extern "system" fn(*mut i32) -> CuResult;
type CuDevicePrimaryCtxRetainFn = unsafe extern "system" fn(*mut CuContext, CuDevice) -> CuResult;
type CuDevicePrimaryCtxReleaseFn = unsafe extern "system" fn(CuDevice) -> CuResult;
type CuCtxSetCurrentFn = unsafe extern "system" fn(CuContext) -> CuResult;
type CuCtxSynchronizeFn = unsafe extern "system" fn() -> CuResult;
type CuMemAllocFn = unsafe extern "system" fn(*mut CuDevicePtr, usize) -> CuResult;
type CuMemFreeFn = unsafe extern "system" fn(CuDevicePtr) -> CuResult;
type CuMemcpyHtoDFn = unsafe extern "system" fn(CuDevicePtr, *const c_void, usize) -> CuResult;
type CuMemcpyDtoHFn = unsafe extern "system" fn(*mut c_void, CuDevicePtr, usize) -> CuResult;
type CuModuleLoadDataExFn = unsafe extern "system" fn(
    *mut CuModule,
    *const c_void,
    u32,
    *mut i32,
    *mut *mut c_void,
) -> CuResult;
type CuModuleUnloadFn = unsafe extern "system" fn(CuModule) -> CuResult;
type CuModuleGetFunctionFn =
    unsafe extern "system" fn(*mut CuFunction, CuModule, *const c_char) -> CuResult;
type CuLaunchKernelFn = unsafe extern "system" fn(
    CuFunction,
    u32,
    u32,
    u32,
    u32,
    u32,
    u32,
    u32,
    CuStream,
    *mut *mut c_void,
    *mut *mut c_void,
) -> CuResult;
type CuGetErrorNameFn = unsafe extern "system" fn(CuResult, *mut *const c_char) -> CuResult;
type CuGetErrorStringFn = unsafe extern "system" fn(CuResult, *mut *const c_char) -> CuResult;

/// The loaded driver library plus every entry point this backend calls.
///
/// The `Library` is kept only to keep the code pages mapped: the function
/// pointers below point into it, so the library must outlive the `Driver`.
pub struct Driver {
    /// Keeps the driver's code loaded for as long as any pointer below is used.
    _library: Library,
    cu_init: CuInitFn,
    cu_device_get_count: CuDeviceGetCountFn,
    cu_device_get: CuDeviceGetFn,
    cu_device_get_name: CuDeviceGetNameFn,
    cu_device_get_attribute: CuDeviceGetAttributeFn,
    cu_driver_get_version: CuDriverGetVersionFn,
    cu_device_primary_ctx_retain: CuDevicePrimaryCtxRetainFn,
    cu_device_primary_ctx_release: CuDevicePrimaryCtxReleaseFn,
    cu_ctx_set_current: CuCtxSetCurrentFn,
    cu_ctx_synchronize: CuCtxSynchronizeFn,
    cu_mem_alloc: CuMemAllocFn,
    cu_mem_free: CuMemFreeFn,
    cu_memcpy_hto_d: CuMemcpyHtoDFn,
    cu_memcpy_dto_h: CuMemcpyDtoHFn,
    cu_module_load_data_ex: CuModuleLoadDataExFn,
    cu_module_unload: CuModuleUnloadFn,
    cu_module_get_function: CuModuleGetFunctionFn,
    cu_launch_kernel: CuLaunchKernelFn,
    cu_get_error_name: CuGetErrorNameFn,
    cu_get_error_string: CuGetErrorStringFn,
}

// A loaded driver is safe to share: the driver API is thread-safe per context,
// every function pointer is immutable, and the host serialises its own calls.
unsafe impl Send for Driver {}
unsafe impl Sync for Driver {}

impl Driver {
    /// Open the driver library, resolve every entry point, and initialise it.
    ///
    /// Every failure is [`abi::STATUS_BACKEND_UNAVAILABLE`] with a message that
    /// names the missing library or the driver call that refused, because on a
    /// machine without CUDA this is the expected answer, not an error to latch.
    pub fn open() -> Result<Self, Status> {
        let library =
            open_library(driver_names(), "the CUDA driver library").map_err(unavailable)?;
        let missing = |symbol: &str| {
            unavailable(format!(
                "the CUDA driver library has no `{symbol}` entry point"
            ))
        };
        let cu_init = bind(&library, &[b"cuInit\0"]).ok_or_else(|| missing("cuInit"))?;
        let cu_device_get_count =
            bind(&library, &[b"cuDeviceGetCount\0"]).ok_or_else(|| missing("cuDeviceGetCount"))?;
        let cu_device_get =
            bind(&library, &[b"cuDeviceGet\0"]).ok_or_else(|| missing("cuDeviceGet"))?;
        let cu_device_get_name =
            bind(&library, &[b"cuDeviceGetName\0"]).ok_or_else(|| missing("cuDeviceGetName"))?;
        let cu_device_get_attribute = bind(&library, &[b"cuDeviceGetAttribute\0"])
            .ok_or_else(|| missing("cuDeviceGetAttribute"))?;
        let cu_driver_get_version = bind(&library, &[b"cuDriverGetVersion\0"])
            .ok_or_else(|| missing("cuDriverGetVersion"))?;
        let cu_device_primary_ctx_retain = bind(&library, &[b"cuDevicePrimaryCtxRetain\0"])
            .ok_or_else(|| missing("cuDevicePrimaryCtxRetain"))?;
        let cu_device_primary_ctx_release = bind(
            &library,
            &[
                b"cuDevicePrimaryCtxRelease_v2\0",
                b"cuDevicePrimaryCtxRelease\0",
            ],
        )
        .ok_or_else(|| missing("cuDevicePrimaryCtxRelease"))?;
        let cu_ctx_set_current =
            bind(&library, &[b"cuCtxSetCurrent\0"]).ok_or_else(|| missing("cuCtxSetCurrent"))?;
        let cu_ctx_synchronize =
            bind(&library, &[b"cuCtxSynchronize\0"]).ok_or_else(|| missing("cuCtxSynchronize"))?;
        // The `_v2` forms are the ones every driver since CUDA 3.2 exports; the
        // unsuffixed names are only reached on a driver old enough to be unlikely
        // but cheap to support.
        let cu_mem_alloc = bind(&library, &[b"cuMemAlloc_v2\0", b"cuMemAlloc\0"])
            .ok_or_else(|| missing("cuMemAlloc"))?;
        let cu_mem_free = bind(&library, &[b"cuMemFree_v2\0", b"cuMemFree\0"])
            .ok_or_else(|| missing("cuMemFree"))?;
        let cu_memcpy_hto_d = bind(&library, &[b"cuMemcpyHtoD_v2\0", b"cuMemcpyHtoD\0"])
            .ok_or_else(|| missing("cuMemcpyHtoD"))?;
        let cu_memcpy_dto_h = bind(&library, &[b"cuMemcpyDtoH_v2\0", b"cuMemcpyDtoH\0"])
            .ok_or_else(|| missing("cuMemcpyDtoH"))?;
        let cu_module_load_data_ex = bind(&library, &[b"cuModuleLoadDataEx\0"])
            .ok_or_else(|| missing("cuModuleLoadDataEx"))?;
        let cu_module_unload =
            bind(&library, &[b"cuModuleUnload\0"]).ok_or_else(|| missing("cuModuleUnload"))?;
        let cu_module_get_function = bind(&library, &[b"cuModuleGetFunction\0"])
            .ok_or_else(|| missing("cuModuleGetFunction"))?;
        let cu_launch_kernel =
            bind(&library, &[b"cuLaunchKernel\0"]).ok_or_else(|| missing("cuLaunchKernel"))?;
        let cu_get_error_name =
            bind(&library, &[b"cuGetErrorName\0"]).ok_or_else(|| missing("cuGetErrorName"))?;
        let cu_get_error_string =
            bind(&library, &[b"cuGetErrorString\0"]).ok_or_else(|| missing("cuGetErrorString"))?;

        let driver = Self {
            _library: library,
            cu_init,
            cu_device_get_count,
            cu_device_get,
            cu_device_get_name,
            cu_device_get_attribute,
            cu_driver_get_version,
            cu_device_primary_ctx_retain,
            cu_device_primary_ctx_release,
            cu_ctx_set_current,
            cu_ctx_synchronize,
            cu_mem_alloc,
            cu_mem_free,
            cu_memcpy_hto_d,
            cu_memcpy_dto_h,
            cu_module_load_data_ex,
            cu_module_unload,
            cu_module_get_function,
            cu_launch_kernel,
            cu_get_error_name,
            cu_get_error_string,
        };
        // `cuInit` also reports "no device" and "driver too old", which are
        // availability answers rather than device failures.
        let status = unsafe { (driver.cu_init)(0) };
        if status != CUDA_SUCCESS {
            return Err(unavailable(format!(
                "cuInit failed: {}",
                driver.text(status)
            )));
        }
        Ok(driver)
    }

    /// The driver's own text for a result code.
    pub fn text(&self, code: CuResult) -> String {
        let mut name: *const c_char = std::ptr::null();
        let mut message: *const c_char = std::ptr::null();
        unsafe { (self.cu_get_error_name)(code, &mut name) };
        unsafe { (self.cu_get_error_string)(code, &mut message) };
        let name = if name.is_null() {
            format!("CUresult {code}")
        } else {
            unsafe { CStr::from_ptr(name) }
                .to_string_lossy()
                .into_owned()
        };
        if message.is_null() {
            name
        } else {
            let message = unsafe { CStr::from_ptr(message) };
            format!("{name} ({})", message.to_string_lossy())
        }
    }
}

/// Resolve the first name that exists in the library.
pub(crate) fn bind<T: Copy>(library: &Library, names: &[&[u8]]) -> Option<T> {
    for name in names {
        if let Ok(symbol) = unsafe { library.get::<T>(name) } {
            return Some(*symbol);
        }
    }
    None
}

/// Open the first library name that loads, naming every name that was tried.
///
/// The last error is the platform's own text (`LoadLibraryExW failed` on
/// Windows), which is short but at least says the file was not found rather than
/// that it was rejected.
pub(crate) fn open_library(names: &[&str], what: &str) -> Result<Library, String> {
    let mut reported = String::new();
    for name in names {
        match unsafe { Library::new(name) } {
            Ok(library) => return Ok(library),
            Err(error) => {
                if reported.is_empty() {
                    reported = error.to_string();
                }
            }
        }
    }
    Err(format!(
        "{what} could not be loaded (tried {}): {reported}",
        names.join(", ")
    ))
}

/// The driver library names to try, most specific first.
#[cfg(target_os = "windows")]
fn driver_names() -> &'static [&'static str] {
    &["nvcuda.dll"]
}

/// The driver library names to try, most specific first.
#[cfg(not(target_os = "windows"))]
fn driver_names() -> &'static [&'static str] {
    &["libcuda.so.1", "libcuda.so"]
}

/// The primary context of device 0, retained for the lifetime of this value.
pub struct Context {
    driver: Arc<Driver>,
    raw: CuContext,
    device: CuDevice,
}

// A primary context may be made current on any thread; the driver serialises the
// work itself and the host runs every step behind its own lock. The raw handle is
// immutable, so sharing it is safe.
unsafe impl Send for Context {}
unsafe impl Sync for Context {}

impl Context {
    /// Take device 0 and make its primary context current.
    ///
    /// A machine with the driver installed but no visible device is
    /// [`abi::STATUS_BACKEND_UNAVAILABLE`], like a missing library: nothing on
    /// the host can use this backend there.
    pub fn open(driver: Arc<Driver>) -> Result<Arc<Self>, Status> {
        let mut count: i32 = 0;
        let status = unsafe { (driver.cu_device_get_count)(&mut count) };
        if status != CUDA_SUCCESS {
            return Err(unavailable(format!(
                "cuDeviceGetCount failed: {}",
                driver.text(status)
            )));
        }
        if count <= 0 {
            return Err(unavailable(
                "the CUDA driver reports no device (cuDeviceGetCount returned 0)".to_string(),
            ));
        }
        let mut device: CuDevice = 0;
        let status = unsafe { (driver.cu_device_get)(&mut device, 0) };
        if status != CUDA_SUCCESS {
            return Err(unavailable(format!(
                "cuDeviceGet failed: {}",
                driver.text(status)
            )));
        }
        let mut raw: CuContext = std::ptr::null_mut();
        let status = unsafe { (driver.cu_device_primary_ctx_retain)(&mut raw, device) };
        if status != CUDA_SUCCESS || raw.is_null() {
            return Err(unavailable(format!(
                "cuDevicePrimaryCtxRetain failed: {}",
                driver.text(status)
            )));
        }
        let context = Arc::new(Self {
            driver,
            raw,
            device,
        });
        context.make_current()?;
        Ok(context)
    }

    /// Make this context current on the calling thread.
    pub fn make_current(&self) -> Result<(), Status> {
        let status = unsafe { (self.driver.cu_ctx_set_current)(self.raw) };
        self.check(status, "cuCtxSetCurrent")
    }

    /// The device's marketing name, e.g. `NVIDIA GeForce GTX 1060`.
    pub fn device_name(&self) -> Result<String, Status> {
        let mut buffer = [0u8; 256];
        let status = unsafe {
            (self.driver.cu_device_get_name)(
                buffer.as_mut_ptr().cast::<c_char>(),
                buffer.len() as i32,
                self.device,
            )
        };
        self.check(status, "cuDeviceGetName")?;
        let end = buffer.iter().position(|b| *b == 0).unwrap_or(buffer.len());
        Ok(String::from_utf8_lossy(&buffer[..end]).into_owned())
    }

    /// The driver's version as `(major, minor)`, from `cuDriverGetVersion`.
    pub fn driver_version(&self) -> Result<(i32, i32), Status> {
        let mut version: i32 = 0;
        let status = unsafe { (self.driver.cu_driver_get_version)(&mut version) };
        self.check(status, "cuDriverGetVersion")?;
        Ok((version / 1000, (version % 1000) / 10))
    }

    /// The device's compute capability, when the driver reports it.
    ///
    /// Used to pick the NVRTC architecture option; `None` just means the kernels
    /// are compiled with NVRTC's default instead.
    pub fn compute_capability(&self) -> Option<(i32, i32)> {
        let major = self.attribute(ATTR_COMPUTE_CAPABILITY_MAJOR)?;
        let minor = self.attribute(ATTR_COMPUTE_CAPABILITY_MINOR)?;
        Some((major, minor))
    }

    /// One device attribute, or `None` when the driver refuses the query.
    fn attribute(&self, name: i32) -> Option<i32> {
        let mut value: i32 = 0;
        let status =
            unsafe { (self.driver.cu_device_get_attribute)(&mut value, name, self.device) };
        if status == CUDA_SUCCESS {
            Some(value)
        } else {
            None
        }
    }

    /// Block until every queued kernel has finished.
    pub fn synchronize(&self) -> Result<(), Status> {
        self.make_current()?;
        let status = unsafe { (self.driver.cu_ctx_synchronize)() };
        self.check(status, "cuCtxSynchronize")
    }

    /// Reserve `bytes` of device memory.
    fn allocate(&self, bytes: u64) -> Result<CuDevicePtr, Status> {
        self.make_current()?;
        let mut ptr: CuDevicePtr = 0;
        let status = unsafe { (self.driver.cu_mem_alloc)(&mut ptr, bytes as usize) };
        self.check(status, "cuMemAlloc")?;
        Ok(ptr)
    }

    /// Return device memory to the driver.
    fn release(&self, ptr: CuDevicePtr) {
        if ptr == 0 {
            return;
        }
        let _ = self.make_current();
        let _ = unsafe { (self.driver.cu_mem_free)(ptr) };
    }

    /// Copy host bytes to the device.
    pub fn upload(&self, dst: CuDevicePtr, data: &[u8]) -> Result<(), Status> {
        if data.is_empty() {
            return Ok(());
        }
        self.make_current()?;
        let status = unsafe {
            (self.driver.cu_memcpy_hto_d)(dst, data.as_ptr().cast::<c_void>(), data.len())
        };
        self.check(status, "cuMemcpyHtoD")
    }

    /// Copy device bytes to the host.
    pub fn download(&self, dst: &mut [u8], src: CuDevicePtr) -> Result<(), Status> {
        if dst.is_empty() {
            return Ok(());
        }
        self.make_current()?;
        let status = unsafe {
            (self.driver.cu_memcpy_dto_h)(dst.as_mut_ptr().cast::<c_void>(), src, dst.len())
        };
        self.check(status, "cuMemcpyDtoH")
    }

    /// Load a PTX module's text into the context.
    fn load_module(&self, ptx: &[u8]) -> Result<CuModule, Status> {
        self.make_current()?;
        let mut module: CuModule = std::ptr::null_mut();
        let status = unsafe {
            (self.driver.cu_module_load_data_ex)(
                &mut module,
                ptx.as_ptr().cast::<c_void>(),
                0,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            )
        };
        self.check(status, "cuModuleLoadDataEx")?;
        Ok(module)
    }

    /// Unload a module; its kernel functions become invalid.
    fn unload_module(&self, module: CuModule) {
        if module.is_null() {
            return;
        }
        let _ = self.make_current();
        let _ = unsafe { (self.driver.cu_module_unload)(module) };
    }

    /// Turn a driver result into a status, with the driver's own text.
    ///
    /// The status comes from [`status_of`], not from one blanket code: a driver
    /// that could not reserve the bytes answers a budget, one that was never
    /// initialised answers an initialisation failure, and only a device that
    /// stopped existing answers a loss - which is the one class the caller
    /// latches the device unhealthy for.
    pub fn check(&self, code: CuResult, what: &str) -> Result<(), Status> {
        if code == CUDA_SUCCESS {
            return Ok(());
        }
        Err((
            status_of(code),
            format!("{what} failed: {}", self.driver.text(code)),
        ))
    }
}

impl Drop for Context {
    fn drop(&mut self) {
        // Clearing the current context first means a later `cuDevicePrimaryCtxRelease`
        // cannot leave a dangling current context on this thread.
        let _ = unsafe { (self.driver.cu_ctx_set_current)(std::ptr::null_mut()) };
        let _ = unsafe { (self.driver.cu_device_primary_ctx_release)(self.device) };
    }
}

/// One device allocation that grows but never shrinks.
///
/// The policy is the one `mps-wgpu`'s `Buffer::ensure` follows: at least four
/// bytes, rounded up to `next_power_of_two`, at least 64, and a grown buffer
/// replaces the old one (its contents are always re-uploaded or fully rewritten).
pub struct Buffer {
    context: Arc<Context>,
    ptr: CuDevicePtr,
    capacity: u64,
}

impl Buffer {
    /// An empty buffer; the first [`Buffer::ensure`] allocates it.
    pub fn new(context: &Arc<Context>) -> Self {
        Self {
            context: Arc::clone(context),
            ptr: 0,
            capacity: 0,
        }
    }

    /// Grow to hold `bytes`, and report whether a new allocation was made.
    pub fn ensure(&mut self, bytes: u64) -> Result<bool, Status> {
        let wanted = bytes.max(4);
        if self.ptr != 0 && wanted <= self.capacity {
            return Ok(false);
        }
        let grown = wanted.next_power_of_two().max(64);
        let fresh = self.context.allocate(grown)?;
        self.context.release(self.ptr);
        self.ptr = fresh;
        self.capacity = grown;
        Ok(true)
    }

    /// The device address, for a kernel argument or a transfer.
    pub fn ptr(&self) -> CuDevicePtr {
        self.ptr
    }

    /// Copy host bytes into the front of the buffer.
    pub fn upload(&self, data: &[u8]) -> Result<(), Status> {
        self.context.upload(self.ptr, data)
    }
}

impl Drop for Buffer {
    fn drop(&mut self) {
        self.context.release(self.ptr);
    }
}

/// A loaded PTX module.
pub struct Module {
    context: Arc<Context>,
    raw: CuModule,
}

impl Module {
    /// Load the module text NVRTC produced.
    pub fn load(context: &Arc<Context>, ptx: &[u8]) -> Result<Self, Status> {
        let raw = context.load_module(ptx)?;
        Ok(Self {
            context: Arc::clone(context),
            raw,
        })
    }

    /// Look one kernel up by the name it was declared with.
    pub fn kernel(&self, name: &str) -> Result<Kernel, Status> {
        let mut symbol = Vec::with_capacity(name.len() + 1);
        symbol.extend_from_slice(name.as_bytes());
        symbol.push(0);
        self.context.make_current()?;
        let mut function: CuFunction = std::ptr::null_mut();
        let status = unsafe {
            (self.context.driver.cu_module_get_function)(
                &mut function,
                self.raw,
                symbol.as_ptr().cast::<c_char>(),
            )
        };
        self.context.check(status, "cuModuleGetFunction")?;
        Ok(Kernel {
            context: Arc::clone(&self.context),
            function,
        })
    }
}

impl Drop for Module {
    fn drop(&mut self) {
        self.context.unload_module(self.raw);
    }
}

/// One kernel of a loaded module.
pub struct Kernel {
    context: Arc<Context>,
    function: CuFunction,
}

impl Kernel {
    /// Launch one thread per item, in blocks of the ABI's workgroup size.
    ///
    /// `args` are pointers to the arguments, in declaration order, exactly as
    /// `cuLaunchKernel` expects them; the caller keeps them alive for the call.
    pub fn launch(&self, items: u32, args: &mut [*mut c_void]) -> Result<(), Status> {
        let block = abi::WORKGROUP_SIZE;
        let grid = items.div_ceil(block).max(1);
        self.context.make_current()?;
        let status = unsafe {
            (self.context.driver.cu_launch_kernel)(
                self.function,
                grid,
                1,
                1,
                block,
                1,
                1,
                0,
                std::ptr::null_mut(),
                args.as_mut_ptr(),
                std::ptr::null_mut(),
            )
        };
        self.context.check(status, "cuLaunchKernel")
    }
}

// ── Caller-memory helpers ─────────────────────────────────────────────────────

/// Borrow a caller slice of `f32` without copying.
///
/// # Safety
///
/// `ptr`/`len` must describe a live, aligned `f32` region for the duration of the
/// call.
pub unsafe fn floats<'a>(ptr: *const f32, len: usize) -> &'a [f32] {
    if ptr.is_null() || len == 0 {
        return &[];
    }
    unsafe { std::slice::from_raw_parts(ptr, len) }
}

/// Borrow a caller slice of `u32` without copying.
///
/// # Safety
///
/// `ptr`/`len` must describe a live, aligned `u32` region for the duration of the
/// call.
pub unsafe fn words<'a>(ptr: *const u32, len: usize) -> &'a [u32] {
    if ptr.is_null() || len == 0 {
        return &[];
    }
    unsafe { std::slice::from_raw_parts(ptr, len) }
}

/// Write a caller slice of `f32` without copying.
///
/// # Safety
///
/// `ptr`/`len` must describe a live, aligned, writable `f32` region.
pub unsafe fn floats_mut<'a>(ptr: *mut f32, len: usize) -> &'a mut [f32] {
    if ptr.is_null() || len == 0 {
        return &mut [];
    }
    unsafe { std::slice::from_raw_parts_mut(ptr, len) }
}

/// Borrow caller memory as writable bytes, for a download straight into it.
///
/// # Safety
///
/// `ptr` must be valid for `len` writable bytes for the duration of the call.
pub unsafe fn bytes_mut<'a>(ptr: *mut u8, len: usize) -> &'a mut [u8] {
    if ptr.is_null() || len == 0 {
        return &mut [];
    }
    unsafe { std::slice::from_raw_parts_mut(ptr, len) }
}

/// The address of one kernel argument, as `cuLaunchKernel` wants it.
///
/// A kernel argument is a *pointer to the value*, so this is the address of a
/// local that holds the parameter or the device pointer itself.
pub fn arg_ptr<T>(value: &mut T) -> *mut c_void {
    (value as *mut T).cast::<c_void>()
}

/// View `f32` values as the bytes that cross to the device.
pub fn float_bytes(values: &[f32]) -> &[u8] {
    let len = core::mem::size_of_val(values);
    unsafe { std::slice::from_raw_parts(values.as_ptr().cast::<u8>(), len) }
}

/// View `u32` values as the bytes that cross to the device.
pub fn word_bytes(values: &[u32]) -> &[u8] {
    let len = core::mem::size_of_val(values);
    unsafe { std::slice::from_raw_parts(values.as_ptr().cast::<u8>(), len) }
}

/// View `f32` values as writable bytes, for a download straight into them.
pub fn float_bytes_mut(values: &mut [f32]) -> &mut [u8] {
    let len = core::mem::size_of_val(values);
    unsafe { std::slice::from_raw_parts_mut(values.as_mut_ptr().cast::<u8>(), len) }
}
