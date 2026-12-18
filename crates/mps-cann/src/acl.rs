//! AscendCL: the CANN runtime opened at run time, the entry points resolved from
//! it, and the device objects the stages allocate on it.
//!
//! # Nothing is linked
//!
//! This crate is built on machines that have no CANN toolkit and no Ascend
//! hardware, so not one `acl*` symbol is linked: there is no `#[link]` attribute,
//! no bindgen step and no header file. The runtime libraries are opened by name
//! with `libloading` when the host probes the device, and every entry point is
//! resolved from the loaded image. A machine without them still builds and loads
//! this library - it answers [`abi::STATUS_BACKEND_UNAVAILABLE`] and says which
//! file could not be found.
//!
//! # Two libraries, one table
//!
//! CANN splits its C API over `libruntime.so` (the `aclrt*` device and memory
//! calls) and `libascendcl.so` (initialisation, the binary loader and the
//! diagnostics), and which of the two exports a given name has moved between
//! releases. Both are opened and every name is resolved from whichever one
//! exports it, so a release that keeps `aclrtMemset` next door still works. When
//! neither exports a name the backend is refused with that name in the message,
//! which is never a crash: "this CANN version cannot run this backend".
//!
//! # Process-wide initialisation
//!
//! `aclInit` is a process-wide one-shot call and `aclFinalize` tears down every
//! context and stream the process created, so neither may be tied to a device
//! handle. [`Acl::open`] initialises CANN once and every handle shares that one
//! runtime through a cheap [`Acl`] value, while releasing a handle closes only
//! its own context and stream. The finalise happens with the shared runtime
//! itself - at process teardown, or at an explicit shutdown - and never in a
//! handle's `Drop`, which is what used to invalidate every other handle's context
//! and stream.
//!
//! # Context discipline
//!
//! Device 0 is set once per [`Context`], which also owns the runtime context and
//! the one stream every stage queues onto. Every allocation, module and kernel
//! holds an `Arc<Context>`, so the context outlives its objects no matter in which
//! order a stage's fields are dropped.

use std::ffi::{CStr, CString, c_char, c_void};
use std::ops::Deref;
use std::sync::{Arc, OnceLock};

use libloading::Library;
use mps_gpu_abi as abi;

use crate::binary::KernelBinary;
use crate::device::{Status, unavailable};

/// `aclError`: AscendCL's status code, `0` on success.
pub type AclError = i32;
/// `aclrtStream`: one queue of device work.
pub type AclrtStream = *mut c_void;
/// `aclrtContext`: the runtime state one device was set up with.
pub type AclrtContext = *mut c_void;
/// `aclrtBinHandle`: one kernel binary loaded on the device.
pub type AclrtBinHandle = *mut c_void;
/// `aclrtFuncHandle`: one kernel of a loaded binary.
pub type AclrtFuncHandle = *mut c_void;

/// `ACL_SUCCESS`.
const ACL_SUCCESS: AclError = 0;
/// `ACL_MEM_MALLOC_HUGE_FIRST`, the allocation policy every stage buffer uses.
const MEM_MALLOC_HUGE_FIRST: i32 = 0;
/// `ACL_MEMCPY_HOST_TO_DEVICE`.
const MEMCPY_HOST_TO_DEVICE: i32 = 1;
/// `ACL_MEMCPY_DEVICE_TO_HOST`.
const MEMCPY_DEVICE_TO_HOST: i32 = 2;
/// The device every stage runs on.
const DEVICE_ID: i32 = 0;

// ── Entry point signatures ────────────────────────────────────────────────────
//
// Hand-written `extern "C"` signatures, one type alias per call, so the
// `libloading` lookup is typed at compile time instead of cast at every use.
//
// The binary-loading and launch forms below follow the CANN 6.x headers
// (`acl/acl_rt.h`): `aclrtBinaryLoadFromData(data, length, option, handle)`,
// `aclrtBinaryGetFunction(handle, kernelName, funcHandle)` and
// `aclrtLaunchKernel(funcHandle, blockDim, args, argsSize, cfg, stream)`. That is
// the contract this crate is written against and the one a real Ascend machine
// has to confirm; the launch argument block is built by [`Args`], so a release
// whose `aclrtLaunchKernel` takes an `aclrtArgsHandle` instead needs this file and
// that one builder changed, and nothing else.

type AclInitFn = unsafe extern "C" fn(*const c_char) -> AclError;
type AclFinalizeFn = unsafe extern "C" fn() -> AclError;
type AclrtGetDeviceCountFn = unsafe extern "C" fn(*mut u32) -> AclError;
type AclrtSetDeviceFn = unsafe extern "C" fn(i32) -> AclError;
type AclrtResetDeviceFn = unsafe extern "C" fn(i32) -> AclError;
type AclrtCreateContextFn = unsafe extern "C" fn(*mut AclrtContext, i32) -> AclError;
type AclrtDestroyContextFn = unsafe extern "C" fn(AclrtContext) -> AclError;
type AclrtMallocFn = unsafe extern "C" fn(*mut *mut c_void, usize, i32) -> AclError;
type AclrtFreeFn = unsafe extern "C" fn(*mut c_void) -> AclError;
type AclrtMemcpyFn =
    unsafe extern "C" fn(*mut c_void, usize, *const c_void, usize, i32) -> AclError;
type AclrtMemsetFn = unsafe extern "C" fn(*mut c_void, usize, i32, usize) -> AclError;
type AclrtCreateStreamFn = unsafe extern "C" fn(*mut AclrtStream) -> AclError;
type AclrtDestroyStreamFn = unsafe extern "C" fn(AclrtStream) -> AclError;
type AclrtSynchronizeStreamFn = unsafe extern "C" fn(AclrtStream) -> AclError;
type AclrtGetSocNameFn = unsafe extern "C" fn() -> *const c_char;
type AclrtBinaryLoadFromDataFn =
    unsafe extern "C" fn(*const c_void, usize, *const c_void, *mut AclrtBinHandle) -> AclError;
type AclrtBinaryLoadFn =
    unsafe extern "C" fn(*const c_char, *mut c_void, *mut AclrtBinHandle) -> AclError;
type AclrtBinaryUnLoadFn = unsafe extern "C" fn(AclrtBinHandle) -> AclError;
type AclrtBinaryGetFunctionFn =
    unsafe extern "C" fn(AclrtBinHandle, *const c_char, *mut AclrtFuncHandle) -> AclError;
type AclrtLaunchKernelFn = unsafe extern "C" fn(
    AclrtFuncHandle,
    u32,
    *mut c_void,
    usize,
    *mut c_void,
    AclrtStream,
) -> AclError;
type AclGetCannVersionFn = unsafe extern "C" fn() -> *const c_char;
type AclGetRecentErrMsgFn = unsafe extern "C" fn() -> *const c_char;

/// The process-wide AscendCL runtime: the loaded libraries, every entry point
/// this backend calls, and the one `aclInit` the process performs.
///
/// Public only so [`Acl`]'s `Deref` can name it: the `acl` module itself is
/// private, so this type is not part of the crate's surface.
///
/// The `Library` values are kept only to keep the code pages mapped: the function
/// pointers below point into them, so the libraries must outlive this value.
pub struct AclLibrary {
    /// Keeps both libraries mapped for as long as any pointer below is used.
    _libraries: Vec<Library>,
    acl_init: AclInitFn,
    acl_finalize: AclFinalizeFn,
    get_device_count: AclrtGetDeviceCountFn,
    set_device: AclrtSetDeviceFn,
    reset_device: AclrtResetDeviceFn,
    create_context: AclrtCreateContextFn,
    destroy_context: AclrtDestroyContextFn,
    malloc: AclrtMallocFn,
    free: AclrtFreeFn,
    memcpy: AclrtMemcpyFn,
    memset: AclrtMemsetFn,
    create_stream: AclrtCreateStreamFn,
    destroy_stream: AclrtDestroyStreamFn,
    synchronize_stream: AclrtSynchronizeStreamFn,
    get_soc_name: AclrtGetSocNameFn,
    unload_binary: AclrtBinaryUnLoadFn,
    get_function: AclrtBinaryGetFunctionFn,
    launch_kernel: AclrtLaunchKernelFn,
    /// `aclrtBinaryLoadFromData`, when this CANN release exports it.
    binary_load_from_data: Option<AclrtBinaryLoadFromDataFn>,
    /// `aclrtBinaryLoad`, when this CANN release exports it instead.
    binary_load: Option<AclrtBinaryLoadFn>,
    /// `aclGetCannVersion`, when this CANN release exports it.
    cann_version: Option<AclGetCannVersionFn>,
    /// `aclGetRecentErrMsg`: the runtime's own text for the last failure.
    recent_error: Option<AclGetRecentErrMsgFn>,
}

// A loaded runtime is safe to share: every function pointer is immutable, the
// runtime serialises its own work per context, and the host runs every step
// behind its own lock.
unsafe impl Send for AclLibrary {}
unsafe impl Sync for AclLibrary {}

/// A handle to the process-wide AscendCL runtime.
///
/// `aclInit` is one-shot per process and `aclFinalize` destroys every context and
/// stream in the process, so neither is tied to one device handle: releasing
/// handle A must not take handle B's context with it. The value is therefore a
/// cheap reference to the one [`AclLibrary`] - the first [`Acl::open`] loads the
/// libraries and initialises CANN, and every later open, and every [`Context`]
/// built by any handle, shares exactly that state.
///
/// Dropping a handle releases nothing CANN-side. The runtime is finalised from
/// [`AclLibrary`]'s own `Drop`, which runs when the shared runtime as a whole is
/// released - process teardown, or an explicit shutdown, which no ABI export
/// performs today - and never when one device handle goes away.
pub struct Acl(Arc<AclLibrary>);

impl Deref for Acl {
    type Target = AclLibrary;

    fn deref(&self) -> &Self::Target {
        self.0.as_ref()
    }
}

/// The one AscendCL runtime of this process.
///
/// A refused open is kept too: CANN cannot appear in a process that could not
/// find it, and re-running the loader on every probe would report a different
/// reason each time for the same missing install.
static PROCESS_ACL: OnceLock<Result<Arc<AclLibrary>, Status>> = OnceLock::new();

impl Acl {
    /// Open the process-wide runtime and initialise CANN, once per process.
    ///
    /// Every failure is [`abi::STATUS_BACKEND_UNAVAILABLE`] with a message that
    /// names the missing file or the missing symbol, because on a machine without
    /// CANN this is the expected answer rather than an error to latch.
    pub fn open() -> Result<Self, Status> {
        match PROCESS_ACL.get_or_init(|| AclLibrary::open().map(Arc::new)) {
            Ok(shared) => Ok(Self(Arc::clone(shared))),
            // The cached failure is cloned out, so two handles probing on a
            // machine without CANN each get the whole reason, not a borrowed
            // one that dies with the first.
            Err((status, message)) => Err((*status, message.clone())),
        }
    }
}

impl AclLibrary {
    /// Load the runtime libraries, resolve every entry point, and initialise
    /// CANN.
    fn open() -> Result<Self, Status> {
        let libraries = open_libraries()?;
        let missing = |symbol: &str| {
            unavailable(format!(
                "the CANN runtime has no `{symbol}` entry point, so this CANN version cannot run the Ascend backend"
            ))
        };
        let acl_init = bind(&libraries, &[b"aclInit\0"]).ok_or_else(|| missing("aclInit"))?;
        let acl_finalize =
            bind(&libraries, &[b"aclFinalize\0"]).ok_or_else(|| missing("aclFinalize"))?;
        let get_device_count = bind(&libraries, &[b"aclrtGetDeviceCount\0"])
            .ok_or_else(|| missing("aclrtGetDeviceCount"))?;
        let set_device =
            bind(&libraries, &[b"aclrtSetDevice\0"]).ok_or_else(|| missing("aclrtSetDevice"))?;
        let reset_device = bind(&libraries, &[b"aclrtResetDevice\0"])
            .ok_or_else(|| missing("aclrtResetDevice"))?;
        let create_context = bind(&libraries, &[b"aclrtCreateContext\0"])
            .ok_or_else(|| missing("aclrtCreateContext"))?;
        let destroy_context = bind(&libraries, &[b"aclrtDestroyContext\0"])
            .ok_or_else(|| missing("aclrtDestroyContext"))?;
        let malloc = bind(&libraries, &[b"aclrtMalloc\0"]).ok_or_else(|| missing("aclrtMalloc"))?;
        let free = bind(&libraries, &[b"aclrtFree\0"]).ok_or_else(|| missing("aclrtFree"))?;
        let memcpy = bind(&libraries, &[b"aclrtMemcpy\0"]).ok_or_else(|| missing("aclrtMemcpy"))?;
        let memset = bind(&libraries, &[b"aclrtMemset\0"]).ok_or_else(|| missing("aclrtMemset"))?;
        let create_stream = bind(&libraries, &[b"aclrtCreateStream\0"])
            .ok_or_else(|| missing("aclrtCreateStream"))?;
        let destroy_stream = bind(&libraries, &[b"aclrtDestroyStream\0"])
            .ok_or_else(|| missing("aclrtDestroyStream"))?;
        let synchronize_stream = bind(&libraries, &[b"aclrtSynchronizeStream\0"])
            .ok_or_else(|| missing("aclrtSynchronizeStream"))?;
        let get_soc_name =
            bind(&libraries, &[b"aclrtGetSocName\0"]).ok_or_else(|| missing("aclrtGetSocName"))?;
        let unload_binary = bind(&libraries, &[b"aclrtBinaryUnLoad\0"])
            .ok_or_else(|| missing("aclrtBinaryUnLoad"))?;
        let get_function = bind(&libraries, &[b"aclrtBinaryGetFunction\0"])
            .ok_or_else(|| missing("aclrtBinaryGetFunction"))?;
        let launch_kernel = bind(&libraries, &[b"aclrtLaunchKernel\0"])
            .ok_or_else(|| missing("aclrtLaunchKernel"))?;

        // A kernel cannot be loaded by either route on a runtime that exports
        // neither, so the backend cannot run there whatever the rest looks like.
        let binary_load_from_data = bind(&libraries, &[b"aclrtBinaryLoadFromData\0"]);
        let binary_load = bind(&libraries, &[b"aclrtBinaryLoad\0"]);
        if binary_load_from_data.is_none() && binary_load.is_none() {
            return Err(missing("aclrtBinaryLoadFromData"));
        }
        // Diagnostics are not required: a release without them still runs, it
        // just reports a bare status code and leaves the driver field empty.
        let cann_version = bind(&libraries, &[b"aclGetCannVersion\0"]);
        let recent_error = bind(&libraries, &[b"aclGetRecentErrMsg\0"]);

        let acl = Self {
            _libraries: libraries,
            acl_init,
            acl_finalize,
            get_device_count,
            set_device,
            reset_device,
            create_context,
            destroy_context,
            malloc,
            free,
            memcpy,
            memset,
            create_stream,
            destroy_stream,
            synchronize_stream,
            get_soc_name,
            unload_binary,
            get_function,
            launch_kernel,
            binary_load_from_data,
            binary_load,
            cann_version,
            recent_error,
        };
        // `aclInit(NULL)` reads the default configuration; it also reports a
        // broken install and a driver that is absent, which are availability
        // answers rather than device failures.
        let status = unsafe { (acl.acl_init)(std::ptr::null()) };
        if status != ACL_SUCCESS {
            return Err(unavailable(format!("aclInit failed: {}", acl.text(status))));
        }
        Ok(acl)
    }

    /// The runtime's own text for a result code.
    ///
    /// `aclGetRecentErrMsg` is a thread-local description of the last failing
    /// call, which is the only place CANN writes *why* it refused.
    pub fn text(&self, code: AclError) -> String {
        let Some(recent) = self.recent_error else {
            return format!("aclError {code}");
        };
        let text = unsafe { recent() };
        if text.is_null() {
            return format!("aclError {code}");
        }
        let text = unsafe { CStr::from_ptr(text) };
        let text = text.to_string_lossy();
        let text = text.trim();
        if text.is_empty() {
            format!("aclError {code}")
        } else {
            format!("{text} (aclError {code})")
        }
    }

    /// The CANN version as `(major, minor)`, when this release reports one.
    ///
    /// The symbol is optional and its text is a release tag (`8.0.RC1`), so only
    /// the leading `major.minor` is read.
    pub fn version(&self) -> Option<(u32, u32)> {
        let version = self.cann_version?;
        let text = unsafe { version() };
        if text.is_null() {
            return None;
        }
        let text = unsafe { CStr::from_ptr(text) };
        parse_version(&text.to_string_lossy())
    }
}

impl Drop for AclLibrary {
    fn drop(&mut self) {
        // Finalised once, with the process-wide runtime, and never with a device
        // handle: `aclFinalize` destroys every context and stream in the process,
        // so calling it per handle would tear down the other handles' devices.
        // Nothing in this crate drops the shared runtime, so the C ABI's life
        // ends without this call; an explicit shutdown would run it here.
        let _ = unsafe { (self.acl_finalize)() };
    }
}

/// Resolve the first name that exists in the library.
pub(crate) fn bind<T: Copy>(libraries: &[Library], names: &[&[u8]]) -> Option<T> {
    for library in libraries {
        for name in names {
            if let Ok(symbol) = unsafe { library.get::<T>(name) } {
                return Some(*symbol);
            }
        }
    }
    None
}

/// Open every CANN runtime library that can be opened, naming the ones that were
/// tried when none could.
///
/// Two of them are needed: the runtime keeps `aclrt*` and the AscendCL library
/// keeps initialisation and the loader, and a release may move either half. The
/// first platform error is the useful half of the message (`LoadLibraryExW
/// failed` on Windows, `cannot open shared object file` elsewhere), because it
/// says the file is absent rather than rejected.
fn open_libraries() -> Result<Vec<Library>, Status> {
    let candidates = library_candidates();
    let mut loaded = Vec::new();
    let mut reported = String::new();
    for candidate in &candidates {
        match unsafe { Library::new(candidate) } {
            Ok(library) => loaded.push(library),
            Err(error) => {
                if reported.is_empty() {
                    reported = error.to_string();
                }
            }
        }
    }
    if loaded.is_empty() {
        return Err(unavailable(format!(
            "the CANN runtime libraries could not be loaded (tried {}): {reported}; \
             the CANN toolkit provides them, so this machine cannot run the Ascend backend",
            candidates.join(", ")
        )));
    }
    Ok(loaded)
}

/// The library names to try, most specific first.
///
/// The bare names are what a toolkit's own `set_env.sh` puts on the loader path;
/// the environment variables cover a host that installed CANN somewhere the
/// loader does not look.
fn library_candidates() -> Vec<String> {
    let mut candidates: Vec<String> = bare_names()
        .iter()
        .map(|name| (*name).to_string())
        .collect();
    for variable in ["ASCEND_HOME_PATH", "ASCEND_TOOLKIT_HOME"] {
        let Ok(root) = std::env::var(variable) else {
            continue;
        };
        let root = std::path::PathBuf::from(root);
        for relative in home_names() {
            candidates.push(root.join(relative).to_string_lossy().into_owned());
        }
    }
    candidates
}

/// The library file names a toolkit install exports, as paths under its root.
#[cfg(target_os = "windows")]
fn home_names() -> &'static [&'static str] {
    &["runtime\\lib64\\runtime.dll", "lib64\\ascendcl.dll"]
}

/// The library file names a toolkit install exports, as paths under its root.
#[cfg(not(target_os = "windows"))]
fn home_names() -> &'static [&'static str] {
    &["runtime/lib64/libruntime.so", "lib64/libascendcl.so"]
}

/// The bare library names the loader path is expected to provide.
#[cfg(target_os = "windows")]
fn bare_names() -> &'static [&'static str] {
    &["ascendcl.dll", "runtime.dll"]
}

/// The bare library names the loader path is expected to provide.
#[cfg(not(target_os = "windows"))]
fn bare_names() -> &'static [&'static str] {
    &["libruntime.so", "libascendcl.so"]
}

/// The first `major.minor` in a CANN release tag such as `8.0.RC1`.
fn parse_version(text: &str) -> Option<(u32, u32)> {
    let major: String = text.chars().take_while(char::is_ascii_digit).collect();
    let rest = text.get(major.len()..)?.strip_prefix('.')?;
    let minor: String = rest.chars().take_while(char::is_ascii_digit).collect();
    if major.is_empty() || minor.is_empty() {
        return None;
    }
    Some((major.parse().ok()?, minor.parse().ok()?))
}

/// One device: the runtime context, the stream the stages queue onto, and the
/// memory calls they allocate through.
pub struct Context {
    acl: Arc<Acl>,
    raw: AclrtContext,
    stream: AclrtStream,
}

// The runtime context is an immutable handle and the stream is addressed by the
// runtime itself, which serialises work per stream; the host runs every step
// behind its own lock.
unsafe impl Send for Context {}
unsafe impl Sync for Context {}

impl Context {
    /// Take device 0, create its context and the stream every stage uses.
    ///
    /// A machine with the runtime installed but no visible device is
    /// [`abi::STATUS_BACKEND_UNAVAILABLE`], like a missing library: nothing on
    /// the host can use this backend there.
    pub fn open(acl: Arc<Acl>) -> Result<Arc<Self>, Status> {
        let mut count: u32 = 0;
        let status = unsafe { (acl.get_device_count)(&mut count) };
        if status != ACL_SUCCESS {
            return Err(unavailable(format!(
                "aclrtGetDeviceCount failed: {}",
                acl.text(status)
            )));
        }
        if count == 0 {
            return Err(unavailable(
                "the CANN runtime reports no device (aclrtGetDeviceCount returned 0)".to_string(),
            ));
        }
        let status = unsafe { (acl.set_device)(DEVICE_ID) };
        if status != ACL_SUCCESS {
            return Err(unavailable(format!(
                "aclrtSetDevice failed: {}",
                acl.text(status)
            )));
        }
        let mut raw: AclrtContext = std::ptr::null_mut();
        let status = unsafe { (acl.create_context)(&mut raw, DEVICE_ID) };
        if status != ACL_SUCCESS || raw.is_null() {
            return Err(unavailable(format!(
                "aclrtCreateContext failed: {}",
                acl.text(status)
            )));
        }
        let mut stream: AclrtStream = std::ptr::null_mut();
        let status = unsafe { (acl.create_stream)(&mut stream) };
        if status != ACL_SUCCESS || stream.is_null() {
            // Nothing owns the context yet, so it - and the device reference
            // `aclrtSetDevice` took - has to be released here: the value below is
            // only built once both halves exist.
            let _ = unsafe { (acl.destroy_context)(raw) };
            let _ = unsafe { (acl.reset_device)(DEVICE_ID) };
            return Err(unavailable(format!(
                "aclrtCreateStream failed: {}",
                acl.text(status)
            )));
        }
        Ok(Arc::new(Self { acl, raw, stream }))
    }

    /// The stream every launch and transfer of this context is queued on.
    pub fn stream(&self) -> AclrtStream {
        self.stream
    }

    /// The SoC's marketing name, e.g. `Ascend310P3`.
    pub fn soc_name(&self) -> Option<String> {
        let text = unsafe { (self.acl.get_soc_name)() };
        if text.is_null() {
            return None;
        }
        let text = unsafe { CStr::from_ptr(text) };
        Some(text.to_string_lossy().into_owned())
    }

    /// The CANN version as `(major, minor)`, when this release reports one.
    pub fn version(&self) -> Option<(u32, u32)> {
        self.acl.version()
    }

    /// Block until every queued kernel has finished.
    pub fn synchronize(&self) -> Result<(), Status> {
        let status = unsafe { (self.acl.synchronize_stream)(self.stream) };
        self.check(status, "aclrtSynchronizeStream")
    }

    /// Reserve `bytes` of device memory.
    ///
    /// An allocation is the one failure this crate *can* classify from the call
    /// itself: the call's whole job is to reserve memory, so a runtime that refused
    /// the request - and a runtime that answered success with no pointer - has
    /// answered "not this many bytes". Neither answer says the device is gone: a
    /// smaller request can still fit, which is exactly
    /// [`abi::STATUS_BUDGET_EXCEEDED`]. The class is therefore decided here, at the
    /// call, instead of through [`Context::check`], and the "success but no
    /// pointer" branch is reachable because the status is no longer screened out
    /// before it (it was, and that made the branch dead code).
    fn allocate(&self, bytes: u64) -> Result<*mut c_void, Status> {
        let mut ptr: *mut c_void = std::ptr::null_mut();
        let status = unsafe { (self.acl.malloc)(&mut ptr, bytes as usize, MEM_MALLOC_HUGE_FIRST) };
        if status != ACL_SUCCESS {
            return Err((
                abi::STATUS_BUDGET_EXCEEDED,
                format!(
                    "aclrtMalloc could not reserve {bytes} bytes: {}",
                    self.acl.text(status)
                ),
            ));
        }
        if ptr.is_null() {
            return Err((
                abi::STATUS_BUDGET_EXCEEDED,
                format!("aclrtMalloc returned no memory for {bytes} bytes"),
            ));
        }
        Ok(ptr)
    }

    /// Return device memory to the runtime.
    fn release(&self, ptr: *mut c_void) {
        if ptr.is_null() {
            return;
        }
        let _ = unsafe { (self.acl.free)(ptr) };
    }

    /// Copy host bytes to the device.
    pub fn upload(&self, dst: *mut c_void, data: &[u8]) -> Result<(), Status> {
        if data.is_empty() {
            return Ok(());
        }
        if dst.is_null() {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "the upload target is null".to_string(),
            ));
        }
        let status = unsafe {
            (self.acl.memcpy)(
                dst,
                data.len(),
                data.as_ptr().cast::<c_void>(),
                data.len(),
                MEMCPY_HOST_TO_DEVICE,
            )
        };
        self.check(status, "aclrtMemcpy (host to device)")
    }

    /// Copy device bytes to the host.
    pub fn download(&self, dst: &mut [u8], src: *mut c_void) -> Result<(), Status> {
        if dst.is_empty() {
            return Ok(());
        }
        if src.is_null() {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "the download source is null".to_string(),
            ));
        }
        let status = unsafe {
            (self.acl.memcpy)(
                dst.as_mut_ptr().cast::<c_void>(),
                dst.len(),
                src,
                dst.len(),
                MEMCPY_DEVICE_TO_HOST,
            )
        };
        self.check(status, "aclrtMemcpy (device to host)")
    }

    /// Zero `bytes` bytes of device memory.
    pub fn zero(&self, dst: *mut c_void, bytes: u64) -> Result<(), Status> {
        if bytes == 0 {
            return Ok(());
        }
        if dst.is_null() {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "the buffer to clear is null".to_string(),
            ));
        }
        let status = unsafe { (self.acl.memset)(dst, bytes as usize, 0, bytes as usize) };
        self.check(status, "aclrtMemset")
    }

    /// Load one kernel binary, preferring the in-memory form.
    fn load_binary(&self, binary: &KernelBinary) -> Result<AclrtBinHandle, Status> {
        if binary.bytes.is_empty() {
            return Err(unavailable(format!(
                "the kernel binary for `{}` is empty",
                binary.kernel
            )));
        }
        let mut handle: AclrtBinHandle = std::ptr::null_mut();
        let status = if let Some(load) = self.acl.binary_load_from_data {
            unsafe {
                load(
                    binary.bytes.as_ptr().cast::<c_void>(),
                    binary.bytes.len(),
                    std::ptr::null(),
                    &mut handle,
                )
            }
        } else if let Some(load) = self.acl.binary_load {
            let Some(path) = &binary.path else {
                return Err(unavailable(format!(
                    "this CANN release has no `aclrtBinaryLoadFromData`, and the built-in \
                     `{}` kernel has no file for `aclrtBinaryLoad`",
                    binary.kernel
                )));
            };
            let text = CString::new(path.to_string_lossy().as_bytes()).map_err(|error| {
                (
                    abi::STATUS_INVALID_ARGUMENT,
                    format!("the kernel path has an interior NUL: {error}"),
                )
            })?;
            unsafe { load(text.as_ptr(), std::ptr::null_mut(), &mut handle) }
        } else {
            return Err(unavailable(
                "the CANN runtime has neither `aclrtBinaryLoadFromData` nor `aclrtBinaryLoad`"
                    .to_string(),
            ));
        };
        // A load the runtime refuses is an image problem, not a dead device: the
        // object was built for another SoC, for another CANN release, or is not
        // an image at all. Reporting it as [`abi::STATUS_INIT_FAILED`] keeps the
        // health flag honest for a failure that happens at probe time.
        if status != ACL_SUCCESS {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!(
                    "the `{}` kernel binary was refused: {}",
                    binary.kernel,
                    self.acl.text(status)
                ),
            ));
        }
        if handle.is_null() {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!(
                    "the `{}` kernel binary loaded as a null handle",
                    binary.kernel
                ),
            ));
        }
        Ok(handle)
    }

    /// Turn a runtime result into a status, with the runtime's own text.
    ///
    /// # Why an unclassifiable failure is a budget and not a loss
    ///
    /// The class is behaviour, not cosmetics: the host turns
    /// [`abi::STATUS_DEVICE_LOST`] into a one-way latch that closes the device for
    /// the rest of the process, and keeps the device on
    /// [`abi::STATUS_BUDGET_EXCEEDED`] (the step falls back to the CPU and the next,
    /// smaller one may still run on the NPU).
    ///
    /// AscendCL reports a failure as a bare `aclError` number whose table
    /// (`acl/acl_error_codes.h`) is fixed per CANN release and cannot be resolved
    /// from the loaded runtime, so this crate cannot tell a refused transfer from a
    /// dead device by the code alone. Guessing is not neutral: a wrong "loss" turns
    /// one transient stream, transfer or launch failure into a permanently disabled
    /// NPU, which is the defect this function replaces. Every failure it cannot
    /// classify is therefore reported as [`abi::STATUS_BUDGET_EXCEEDED`] - "this
    /// call did not fit / was refused, the device is still there" - and never as a
    /// loss.
    ///
    /// The tradeoff is explicit: a device that is genuinely gone answers a budget on
    /// each step instead of latching once, so the host keeps retrying one call per
    /// step before falling back to the CPU, and the reason code says "budget" where
    /// "device lost" would have been more precise. A real classification needs the
    /// CANN error table bound here, which no machine in this repository can verify;
    /// until then, not closing a live device wins over a precise label.
    pub fn check(&self, code: AclError, what: &str) -> Result<(), Status> {
        if code == ACL_SUCCESS {
            return Ok(());
        }
        Err((
            abi::STATUS_BUDGET_EXCEEDED,
            format!("{what} failed: {}", self.acl.text(code)),
        ))
    }
}

impl Drop for Context {
    fn drop(&mut self) {
        if !self.stream.is_null() {
            let _ = unsafe { (self.acl.destroy_stream)(self.stream) };
        }
        if !self.raw.is_null() {
            let _ = unsafe { (self.acl.destroy_context)(self.raw) };
        }
        let _ = unsafe { (self.acl.reset_device)(DEVICE_ID) };
    }
}

/// One device allocation that grows but never shrinks.
///
/// The policy is the one `mps-wgpu`'s `Buffer::ensure` and `mps-cuda`'s
/// `Buffer::ensure` follow: at least four bytes, rounded up to
/// `next_power_of_two`, at least 64, and a grown buffer replaces the old one (its
/// contents are always re-uploaded or fully rewritten).
pub struct Buffer {
    context: Arc<Context>,
    ptr: *mut c_void,
    capacity: u64,
}

impl Buffer {
    /// An empty buffer; the first [`Buffer::ensure`] allocates it.
    pub fn new(context: &Arc<Context>) -> Self {
        Self {
            context: Arc::clone(context),
            ptr: std::ptr::null_mut(),
            capacity: 0,
        }
    }

    /// Grow to hold `bytes`, and report whether a new allocation was made.
    pub fn ensure(&mut self, bytes: u64) -> Result<bool, Status> {
        let wanted = bytes.max(4);
        if !self.ptr.is_null() && wanted <= self.capacity {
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
    pub fn ptr(&self) -> *mut c_void {
        self.ptr
    }

    /// Copy host bytes into the front of the buffer.
    pub fn upload(&self, data: &[u8]) -> Result<(), Status> {
        self.context.upload(self.ptr, data)
    }

    /// Zero the front `bytes` bytes of the buffer.
    pub fn zero(&self, bytes: u64) -> Result<(), Status> {
        self.context.zero(self.ptr, bytes)
    }
}

impl Drop for Buffer {
    fn drop(&mut self) {
        self.context.release(self.ptr);
    }
}

/// One `f64` array stored as three `f32` planes, one limb each.
///
/// The ABI hands this backend `f64` arrays; the device has no `f64` and the
/// kernels compute in limbs ([`mps_emu64`]), so a stage splits every element
/// with [`mps_emu64::split`] before the upload and joins the three planes back
/// with [`mps_emu64::combine`] after the read-back. The planes are three
/// separate allocations of the same length, so one ABI pointer becomes the three
/// kernel addresses the C signatures name.
///
/// # Layout
///
/// Plane `p` of an `N`-real array holds `N` `f32`s, so a kernel that reads
/// element `i` reads `hi[i]`, `mid[i]` and `lo[i]` and gets the whole expansion.
/// Nothing on the device is ever 64-bit.
pub struct LimbBuffer {
    context: Arc<Context>,
    hi: Buffer,
    mid: Buffer,
    lo: Buffer,
    /// Host staging for the three planes, reused between steps.
    host: Vec<f32>,
}

impl LimbBuffer {
    /// An empty buffer; the first [`LimbBuffer::ensure`] allocates it.
    pub fn new(context: &Arc<Context>) -> Self {
        Self {
            context: Arc::clone(context),
            hi: Buffer::new(context),
            mid: Buffer::new(context),
            lo: Buffer::new(context),
            host: Vec::new(),
        }
    }

    /// Grow so every plane can hold `values` reals.
    pub fn ensure(&mut self, values: usize) -> Result<(), Status> {
        let bytes = values as u64 * 4;
        self.hi.ensure(bytes)?;
        self.mid.ensure(bytes)?;
        self.lo.ensure(bytes)?;
        Ok(())
    }

    /// Split `values` into limbs and upload the three planes.
    pub fn upload(&mut self, values: &[f64]) -> Result<(), Status> {
        let len = values.len();
        if len == 0 {
            return Ok(());
        }
        // Three f32 limbs cover the f32 exponent range only. A finite value at or
        // above `f32::MAX` has no representation here and would be clamped to the
        // largest limb value, which would silently change the physics; refusing it
        // keeps the step honest and lets the host fall back to the CPU. The low end
        // flushes to zero below `2^-149`, far under any physical quantity.
        if let Some(oversized) = values
            .iter()
            .find(|value| value.is_finite() && value.abs() >= f32::MAX as f64)
        {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                format!(
                    "the cann backend emulates f64 with three f32 limbs; {oversized:e} \
                     is outside the representable range"
                ),
            ));
        }
        self.host.clear();
        self.host.resize(len * 3, 0.0);
        {
            let (hi, rest) = self.host.split_at_mut(len);
            let (mid, lo) = rest.split_at_mut(len);
            for (i, value) in values.iter().enumerate() {
                let limbs = mps_emu64::split(*value);
                hi[i] = limbs[0];
                mid[i] = limbs[1];
                lo[i] = limbs[2];
            }
        }
        self.hi.upload(float_bytes(&self.host[..len]))?;
        self.mid.upload(float_bytes(&self.host[len..len * 2]))?;
        self.lo.upload(float_bytes(&self.host[len * 2..len * 3]))?;
        Ok(())
    }

    /// The device addresses of the three planes, most significant first.
    pub fn ptrs(&self) -> [*mut c_void; 3] {
        [self.hi.ptr(), self.mid.ptr(), self.lo.ptr()]
    }

    /// Download the three planes and join them into `out`.
    pub fn download_into(&mut self, out: &mut [f64]) -> Result<(), Status> {
        let len = out.len();
        if len == 0 {
            return Ok(());
        }
        self.host.clear();
        self.host.resize(len * 3, 0.0);
        {
            let context = &self.context;
            let (hi, rest) = self.host.split_at_mut(len);
            let (mid, lo) = rest.split_at_mut(len);
            context.download(float_bytes_mut(hi), self.hi.ptr())?;
            context.download(float_bytes_mut(mid), self.mid.ptr())?;
            context.download(float_bytes_mut(lo), self.lo.ptr())?;
            for (i, value) in out.iter_mut().enumerate() {
                *value = mps_emu64::combine([hi[i], mid[i], lo[i]]);
            }
        }
        Ok(())
    }
}

/// One loaded kernel binary.
pub struct Module {
    context: Arc<Context>,
    handle: AclrtBinHandle,
}

// A loaded binary is an immutable handle that the runtime owns, and every call
// that uses it goes through the context, which the runtime serialises. The host
// runs every step behind its own lock, so a stage is never entered twice at once.
unsafe impl Send for Module {}
unsafe impl Sync for Module {}

impl Module {
    /// Load a kernel binary on the device.
    pub fn load(context: &Arc<Context>, binary: &KernelBinary) -> Result<Arc<Self>, Status> {
        let handle = context.load_binary(binary)?;
        Ok(Arc::new(Self {
            context: Arc::clone(context),
            handle,
        }))
    }

    /// Look one kernel up by the name it was declared with.
    pub fn kernel(self: &Arc<Self>, name: &str) -> Result<Kernel, Status> {
        let symbol = CString::new(name.as_bytes()).map_err(|error| {
            (
                abi::STATUS_INVALID_ARGUMENT,
                format!("the kernel name has an interior NUL: {error}"),
            )
        })?;
        let mut function: AclrtFuncHandle = std::ptr::null_mut();
        let status =
            unsafe { (self.context.acl.get_function)(self.handle, symbol.as_ptr(), &mut function) };
        // Same reading as a refused load: an image that does not declare this
        // entry point is the wrong image, not a broken device.
        if status != ACL_SUCCESS {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!(
                    "the kernel binary declares no `{name}` entry point: {}",
                    self.context.acl.text(status)
                ),
            ));
        }
        if function.is_null() {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!("the kernel binary loaded but provides no `{name}` entry point"),
            ));
        }
        Ok(Kernel {
            module: Arc::clone(self),
            function,
        })
    }
}

impl Drop for Module {
    fn drop(&mut self) {
        if self.handle.is_null() {
            return;
        }
        let _ = unsafe { (self.context.acl.unload_binary)(self.handle) };
    }
}

/// One kernel of a loaded binary.
pub struct Kernel {
    module: Arc<Module>,
    function: AclrtFuncHandle,
}

// A kernel handle is immutable and only meaningful while its module is loaded,
// which the `Arc<Module>` guarantees; a launch is one runtime call on the
// context's stream.
unsafe impl Send for Kernel {}
unsafe impl Sync for Kernel {}

impl Kernel {
    /// Launch one item per AI core block, in blocks of the ABI's workgroup size.
    ///
    /// `block` is a hint the runtime may clamp: every kernel strides its item
    /// range by `GetBlockNum()`, so any block count covers the whole range
    /// exactly once.
    pub fn launch(&self, block: u32, args: &Args) -> Result<(), Status> {
        let context = &self.module.context;
        let status = unsafe {
            (context.acl.launch_kernel)(
                self.function,
                block,
                args.as_mut_ptr(),
                args.byte_len(),
                std::ptr::null_mut(),
                context.stream(),
            )
        };
        context.check(status, "aclrtLaunchKernel")
    }
}

/// The parameter block one launch hands the kernel.
///
/// Ascend C parameters are 8-byte slots - a `GM_ADDR` is a device address and a
/// scalar is widened into its slot - so the block is a vector of `u64` whose
/// order is exactly the kernel's declaration order in `kernels/*.c`. The two
/// orders are documented next to each other: [`Args`] here and the signature
/// there, so a drift is visible in one diff.
#[derive(Default)]
pub struct Args {
    slots: Vec<u64>,
}

impl Args {
    /// Append a `uint32_t` parameter.
    pub fn words(&mut self, value: u32) -> &mut Self {
        self.slots.push(u64::from(value));
        self
    }

    /// Append one limb parameter: three `float` slots, most significant first.
    ///
    /// A kernel takes an `f64` parameter as its three limbs rather than as a
    /// reinterpreted 64-bit word, because the device has no `f64` to reinterpret:
    /// `kernels/fluid.c` and `kernels/soft.c` declare `(hi, mid, lo)` in exactly
    /// this order and rebuild the `tf64` from them.
    pub fn limbs(&mut self, value: [f32; 3]) -> &mut Self {
        for limb in value {
            self.slots.push(u64::from(limb.to_bits()));
        }
        self
    }

    /// Append one `f64` parameter as its three limbs.
    ///
    /// The split is [`mps_emu64::split`], so the kernel receives the same limbs
    /// the host would have handed a [`LimbBuffer`] for the same value.
    pub fn real(&mut self, value: f64) -> &mut Self {
        self.limbs(mps_emu64::split(value))
    }

    /// Append a `GM_ADDR` parameter.
    pub fn address(&mut self, value: *mut c_void) -> &mut Self {
        self.slots.push(value as usize as u64);
        self
    }

    /// The parameter block, for `aclrtLaunchKernel`.
    pub fn as_mut_ptr(&self) -> *mut c_void {
        self.slots.as_ptr().cast_mut().cast::<c_void>()
    }

    /// How many bytes the block occupies.
    pub fn byte_len(&self) -> usize {
        self.slots.len() * core::mem::size_of::<u64>()
    }
}

// ── Caller-memory helpers ─────────────────────────────────────────────────────

/// Borrow a caller slice of `f64` without copying.
///
/// # Safety
///
/// `ptr`/`len` must describe a live, aligned `f64` region for the duration of the
/// call.
pub unsafe fn reals<'a>(ptr: *const f64, len: usize) -> &'a [f64] {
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

/// Borrow a caller slice of `f64` mutably, without copying.
///
/// # Safety
///
/// `ptr`/`len` must describe a live, aligned, writable `f64` region for the
/// duration of the call.
pub unsafe fn reals_mut<'a>(ptr: *mut f64, len: usize) -> &'a mut [f64] {
    if ptr.is_null() || len == 0 {
        return &mut [];
    }
    unsafe { std::slice::from_raw_parts_mut(ptr, len) }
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

/// How many blocks cover `items` items at the ABI's workgroup size.
pub fn blocks(items: u32) -> u32 {
    items.div_ceil(abi::WORKGROUP_SIZE).max(1)
}
