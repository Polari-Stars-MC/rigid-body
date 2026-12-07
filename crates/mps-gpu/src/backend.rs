//! Finding, opening and interrogating one backend library.
//!
//! A backend is a shared library that exports every name in
//! [`mps_gpu_abi::DEVICE_SYMBOLS`]. This module answers two questions: where the
//! library is, and whether it is usable - and it answers the second one *before*
//! any of its functions are called, because a per-symbol contract has no other
//! way to catch a stale build.
//!
//! # Search order
//!
//! 1. `MPS_GPU_BACKEND_LIB`: an explicit path to one library, or a directory
//!    that holds the candidates.
//! 2. The directory of the running executable.
//! 3. The current working directory.
//!
//! A plain library name is never handed to the system loader on its own: on
//! Windows that search path belongs to the executable, and on Linux it depends
//! on the loader's `RUNPATH`, so it would make the outcome depend on the
//! deployment instead of on the files next to the engine.
//!
//! # Why a library is never unloaded
//!
//! Function pointers outlive the call that produced them, and a backend may hand
//! out pointers into its own rodata. Unloading would dangle both, so a loaded
//! library is kept for the life of the process. The handle is small; the code it
//! costs is the code the user asked to load.

use core::ffi::c_void;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::sync::{Arc, Mutex};

use mps_gpu_abi as abi;

/// Environment variable that pins one backend library (a path) or the directory
/// the candidates are searched in.
pub const ENV_BACKEND_LIB: &str = "MPS_GPU_BACKEND_LIB";

/// Environment variable that orders (or restricts) the candidate backends by
/// name, comma separated, e.g. `MPS_GPU_BACKEND=wgpu`.
pub const ENV_BACKEND_ORDER: &str = "MPS_GPU_BACKEND";

/// The candidates in default preference order, as `(short name, library stem)`.
///
/// A dedicated accelerator before the portability layer, because when a machine
/// has the vendor stack for one of these that path is the one the user meant, and
/// it carries the strongest precision and determinism story of the four. OpenCL is
/// last: it is what reaches hardware nobody else does (Kirin and Maleoon GPUs, old
/// drivers), but it promises the least about float contraction.
///
/// The order is only a preference; the environment variable or an explicit
/// selection overrides it.
pub const CANDIDATES: [(&str, &str); 4] = [
    // A dedicated accelerator first: when a machine has the vendor stack for one of
    // these, that path is the one the user meant.
    ("cann", abi::NAME_CANN),
    ("cuda", abi::NAME_CUDA),
    // Then the portability layer, which covers every GPU the vendor stacks do not:
    // AMD on Windows, Intel, Apple.
    ("wgpu", abi::NAME_WGPU),
    // OpenCL last: the legacy fallback that covers Kirin/Maleoon and old drivers,
    // at the cost of the weakest determinism story of the four.
    ("opencl", abi::NAME_OPENCL),
];

/// Every function pointer a backend offers, resolved up front.
struct EntryPoints {
    probe: abi::ProbeFn,
    release: abi::ReleaseFn,
    info: abi::InfoFn,
    healthy: abi::HealthyFn,
    last_error: abi::LastErrorFn,
    fluid_step: abi::FluidStepFn,
    soft_step: abi::SoftStepFn,
    rigid_step: abi::RigidStepFn,
    backend_name: abi::BackendNameFn,
}

/// One open backend library.
///
/// Dropping this would unload the library, so a `Backend` is kept alive by the
/// registry for the whole process and shared through `Arc`.
pub struct Backend {
    /// The candidate name, or `custom` when the library was selected by path.
    pub name: String,
    /// The library's own display name.
    pub display: String,
    /// The path it was loaded from, for the report.
    pub path: PathBuf,
    /// Kept so the library stays mapped; never read.
    _library: libloading::Library,
    /// The resolved symbol table.
    entries: EntryPoints,
}

impl Backend {
    /// Run the library's probe: create a device, describe it, and hand back its
    /// opaque handle.
    ///
    /// # Safety
    ///
    /// `policy` must point at a live [`abi::MpsGpuPolicyV1`], `info` at a
    /// writable [`abi::MpsGpuInfoV1`], and `out` at a writable handle slot.
    pub unsafe fn probe(
        &self,
        policy: *const abi::MpsGpuPolicyV1,
        info: *mut abi::MpsGpuInfoV1,
        out: *mut abi::DeviceHandle,
    ) -> i32 {
        unsafe { (self.entries.probe)(policy, info, out) }
    }

    /// Drop one reference, destroying the device at zero.
    ///
    /// # Safety
    ///
    /// `device` must be a handle this library produced and the caller must own
    /// one reference to it.
    pub unsafe fn release(&self, device: abi::DeviceHandle) {
        unsafe { (self.entries.release)(device) }
    }

    /// Describe a live device.
    ///
    /// # Safety
    ///
    /// `device` must be a live handle and `info` a writable struct.
    pub unsafe fn info(&self, device: *const c_void, info: *mut abi::MpsGpuInfoV1) -> i32 {
        unsafe { (self.entries.info)(device, info) }
    }

    /// Whether the device has never failed (`1`) or has latched a failure (`0`).
    ///
    /// # Safety
    ///
    /// `device` must be a live handle.
    pub unsafe fn healthy(&self, device: *const c_void) -> i32 {
        unsafe { (self.entries.healthy)(device) }
    }

    /// Copy the last error message out of the library.
    ///
    /// # Safety
    ///
    /// `device` must be a live handle; `buf`/`cap` follow the two-call protocol
    /// of [`abi::copy_message`].
    pub unsafe fn last_error(&self, device: *const c_void, buf: *mut u8, cap: usize) -> i64 {
        unsafe { (self.entries.last_error)(device, buf, cap) }
    }

    /// Run the fluid pair stage.
    ///
    /// # Safety
    ///
    /// `device` must be a live handle and both structs pointer-valid with the
    /// buffers they describe.
    pub unsafe fn fluid_step(
        &self,
        device: abi::DeviceHandle,
        step: *const abi::MpsFluidStepV1,
        out: *mut abi::MpsFluidOutV1,
    ) -> i32 {
        unsafe { (self.entries.fluid_step)(device, step, out) }
    }

    /// Run the soft strain limiter.
    ///
    /// # Safety
    ///
    /// `device` must be a live handle and both structs pointer-valid with the
    /// buffers they describe.
    pub unsafe fn soft_step(
        &self,
        device: abi::DeviceHandle,
        step: *const abi::MpsSoftStepV1,
        out: *mut abi::MpsSoftOutV1,
    ) -> i32 {
        unsafe { (self.entries.soft_step)(device, step, out) }
    }

    /// Run the rigid contact relaxation.
    ///
    /// # Safety
    ///
    /// `device` must be a live handle and both structs pointer-valid with the
    /// buffers they describe.
    pub unsafe fn rigid_step(
        &self,
        device: abi::DeviceHandle,
        step: *const abi::MpsRigidStepV1,
        out: *mut abi::MpsRigidOutV1,
    ) -> i32 {
        unsafe { (self.entries.rigid_step)(device, step, out) }
    }
}

/// The platform's library file names for a stem, best first.
///
/// Two spellings are accepted: the hyphenated stem a curated deployment ships
/// (`mps-opencl.dll`) and the underscore form `cargo` emits (`mps_opencl.dll`).
pub fn library_file_names(stem: &str) -> [String; 2] {
    let prefix = if cfg!(target_os = "windows") {
        ""
    } else {
        "lib"
    };
    let suffix = if cfg!(target_os = "windows") {
        ".dll"
    } else if cfg!(target_os = "macos") || cfg!(target_os = "ios") {
        ".dylib"
    } else {
        ".so"
    };
    [
        format!("{prefix}{stem}{suffix}"),
        format!("{prefix}{}{suffix}", stem.replace('-', "_")),
    ]
}

/// The directories a backend may be found in, in search order.
fn search_dirs() -> Vec<PathBuf> {
    let mut dirs = Vec::new();
    if let Some(spec) = std::env::var_os(ENV_BACKEND_LIB) {
        let path = PathBuf::from(spec);
        if path.is_dir() {
            dirs.push(path);
        }
    }
    if let Ok(exe) = std::env::current_exe()
        && let Some(dir) = exe.parent()
    {
        dirs.push(dir.to_path_buf());
    }
    if let Ok(cwd) = std::env::current_dir() {
        dirs.push(cwd);
    }
    dirs
}

/// The path a candidate should be loaded from, if one exists.
fn locate(stem: &str) -> Option<PathBuf> {
    let files = library_file_names(stem);
    // A pinned library wins outright: `MPS_GPU_BACKEND_LIB` may name the file
    // itself, and then the stem is irrelevant.
    if let Some(spec) = std::env::var_os(ENV_BACKEND_LIB) {
        let path = PathBuf::from(spec);
        if path.is_file() {
            return Some(path);
        }
    }
    for dir in search_dirs() {
        for file in &files {
            let path = dir.join(file);
            if path.is_file() {
                return Some(path);
            }
        }
    }
    None
}

/// Open a backend library from an explicit path.
///
/// The whole symbol table is resolved here: a library missing even one name is
/// rejected as a unit, so a half-upgraded backend cannot be used by accident.
///
/// # Safety
///
/// Loading a shared library runs its initialisers, which is inherently unsafe.
pub unsafe fn open(path: &Path) -> Result<Backend, String> {
    let library = unsafe { libloading::Library::new(path) }
        .map_err(|error| format!("{}: {error}", path.display()))?;

    let version: abi::AbiVersionFn = unsafe {
        *library
            .get::<abi::AbiVersionFn>(abi::SYM_ABI_VERSION.as_bytes())
            .map_err(|error| format!("{}: {error}", abi::SYM_ABI_VERSION))?
    };
    let version = unsafe { version() };
    if version != abi::ABI_VERSION {
        // A mismatched layout is worse than a missing library: every struct
        // would be misread, so the answer is a clean refusal.
        return Err(format!(
            "{}: ABI version {version} does not match the host's {}",
            path.display(),
            abi::ABI_VERSION
        ));
    }

    let entries = unsafe { resolve(&library) }?;
    let display = read_name(entries.backend_name, "unknown backend");

    Ok(Backend {
        name: "custom".to_string(),
        display,
        path: path.to_path_buf(),
        _library: library,
        entries,
    })
}

/// Read a `(buf, cap) -> len` name protocol into a `String`.
fn read_name(name: abi::BackendNameFn, fallback: &str) -> String {
    let needed = unsafe { name(core::ptr::null_mut(), 0) };
    if needed <= 1 {
        return fallback.to_string();
    }
    let mut buf = vec![0u8; needed as usize];
    let written = unsafe { name(buf.as_mut_ptr(), buf.len()) };
    if written <= 0 {
        return fallback.to_string();
    }
    let text = abi::read_text(&buf);
    if text.is_empty() {
        fallback.to_string()
    } else {
        text.to_string()
    }
}

/// Resolve every name in [`abi::DEVICE_SYMBOLS`].
///
/// One missing name rejects the whole library: a partially upgraded backend
/// would otherwise fail on the one stage that happened to change, in the middle
/// of a simulation step.
///
/// # Safety
///
/// The symbols must belong to a library that stays loaded for as long as the
/// returned table is used, which the caller guarantees by keeping the
/// `Library` alive next to it.
unsafe fn resolve(library: &libloading::Library) -> Result<EntryPoints, String> {
    // The presence check comes first and runs over `abi::DEVICE_SYMBOLS` itself, so the contract
    // is the list and not the nine names this table happens to store: `retain` and
    // `backend_count` are part of the ABI even though no stage consumes them yet, and a name the
    // ABI adds is covered before this module learns to call it. This is the same loop the
    // host-side loader (`mps-core::rapier::gpu::loader`) runs; without it `resolve` accepted a
    // library that was missing a third of the documented contract, and the doc above ("a library
    // missing even one name is rejected as a unit") was simply not true.
    for name in abi::DEVICE_SYMBOLS {
        if unsafe { library.get::<unsafe extern "C" fn()>(name.as_bytes()) }.is_err() {
            return Err(format!(
                "{name}: the backend does not export it (a backend must export every name in \
                 mps_gpu_abi::DEVICE_SYMBOLS)"
            ));
        }
    }

    macro_rules! required {
        ($ty:ty, $name:expr) => {{
            // The library stays mapped for the process, so copying the function
            // pointer out of the symbol is sound.
            match unsafe { library.get::<$ty>($name.as_bytes()) } {
                Ok(symbol) => *symbol,
                Err(error) => return Err(format!("{}: {error}", $name)),
            }
        }};
    }

    Ok(EntryPoints {
        probe: required!(abi::ProbeFn, abi::SYM_PROBE),
        release: required!(abi::ReleaseFn, abi::SYM_RELEASE),
        info: required!(abi::InfoFn, abi::SYM_INFO),
        healthy: required!(abi::HealthyFn, abi::SYM_HEALTHY),
        last_error: required!(abi::LastErrorFn, abi::SYM_LAST_ERROR),
        fluid_step: required!(abi::FluidStepFn, abi::SYM_FLUID_STEP),
        soft_step: required!(abi::SoftStepFn, abi::SYM_SOFT_STEP),
        rigid_step: required!(abi::RigidStepFn, abi::SYM_RIGID_STEP),
        backend_name: required!(abi::BackendNameFn, abi::SYM_BACKEND_NAME),
    })
}

/// The candidate order: the environment variable's names first, in its order,
/// then whatever is left in the default order.
///
/// An unknown name in the environment variable is ignored rather than rejected:
/// a deployment that names a backend this build does not know would otherwise
/// lose the GPU entirely.
pub fn candidate_order() -> Vec<(String, String)> {
    let mut ordered: Vec<(String, String)> = Vec::new();
    if let Ok(spec) = std::env::var(ENV_BACKEND_ORDER) {
        for want in spec.split(',') {
            let want = want.trim();
            if want.is_empty() {
                continue;
            }
            if let Some((name, stem)) = CANDIDATES
                .iter()
                .find(|(name, _)| name.eq_ignore_ascii_case(want))
                && !ordered.iter().any(|(known, _)| known == name)
            {
                ordered.push((name.to_string(), stem.to_string()));
            }
        }
    }
    for (name, stem) in CANDIDATES {
        if !ordered.iter().any(|(known, _)| known == name) {
            ordered.push((name.to_string(), stem.to_string()));
        }
    }
    ordered
}

/// The process-wide cache of backend libraries that loaded successfully, so a
/// second probe does not re-open (and re-run the initialisers of) a library.
static CACHE: OnceLock<Mutex<Vec<(String, Arc<Backend>)>>> = OnceLock::new();

/// Lock the cache.
///
/// The lock is only ever taken inside the panic-free sections below, so a
/// poisoned cache cannot happen; `expect` documents that rather than hiding it.
fn cache() -> impl std::ops::DerefMut<Target = Vec<(String, Arc<Backend>)>> {
    CACHE
        .get_or_init(|| Mutex::new(Vec::new()))
        .lock()
        .expect("the backend cache is only touched in panic-free sections")
}

/// Open a named candidate, reusing the cached library when it is already open.
pub fn open_candidate(name: &str, stem: &str) -> Result<Arc<Backend>, String> {
    if let Some((_, backend)) = cache().iter().find(|(known, _)| known == name) {
        return Ok(Arc::clone(backend));
    }

    let files = library_file_names(stem);
    let path = locate(stem).ok_or_else(|| {
        format!(
            "{} is neither next to the engine nor in the working directory",
            files.join(" or ")
        )
    })?;
    let mut backend = unsafe { open(&path)? };
    backend.name = name.to_string();

    let backend = Arc::new(backend);
    cache().push((name.to_string(), Arc::clone(&backend)));
    Ok(backend)
}
