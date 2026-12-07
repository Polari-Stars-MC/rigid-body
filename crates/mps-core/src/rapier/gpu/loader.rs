//! Finding, verifying, caching and opening the loadable GPU library.
//!
//! # Why a loader lives in the host
//!
//! The device code is no longer compiled into this library: `mps-wgpu` and
//! `mps-cuda` are built next to it and reached through the `mps-gpu` dispatcher,
//! which exports exactly the names in [`mps_gpu_abi::DEVICE_SYMBOLS`]. Nothing in
//! the host can name a type of theirs, so the whole connection is
//! [`libloading`] plus the plain data of [`mps_gpu_abi`].
//!
//! # Search order
//!
//! 1. `MPS_GPU_LIB`: a path to one library, or a directory that holds it.
//! 2. The directory of the running executable.
//! 3. The current working directory.
//!
//! A bare library name is never handed to the system loader on its own: on
//! Windows that search path belongs to the executable, and on Linux it depends on
//! the loader's `RUNPATH`, so the outcome would depend on the deployment instead
//! of on the files shipped next to the engine. The file name is
//! `mps-gpu.dll` / `libmps-gpu.dylib` / `libmps-gpu.so`, i.e. the dispatcher's
//! stem with the platform's decoration.
//!
//! # The two refusals
//!
//! A library is opened or refused as a whole, before any of its functions runs:
//!
//! 1. `mps_gpu_abi_version_v1` must answer [`mps_gpu_abi::ABI_VERSION`]. A
//!    mismatched layout is worse than a missing library - every struct would be
//!    misread - so the answer is a clean refusal.
//! 2. Every name in [`mps_gpu_abi::DEVICE_SYMBOLS`] must resolve. A library that
//!    exports eleven of twelve names would otherwise fail in the middle of a
//!    simulation step, on whichever stage happened to change.
//!
//! # Why a library is never unloaded
//!
//! Function pointers outlive the call that produced them, and a library may hand
//! out pointers into its own rodata. Unloading would dangle both, so every opened
//! library is kept mapped for the life of the process - including one that a
//! later [`register_library`] replaced. A leaked handle is the correct trade: the
//! code it costs is the code the user asked to load, and a dangling function
//! pointer is undefined behaviour.
//!
//! # Why the cache is process-wide
//!
//! A probe happens on the first step of the first pipeline, and again for every
//! later pipeline of the process. Opening (and running the initialisers of) a
//! graphics stack per step would be absurd, so the search runs once and its
//! outcome - the symbol table, or the message explaining why there is none - is
//! cached in a [`OnceLock`].

use std::mem::size_of;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

use mps_gpu_abi as abi;
use rapier3d::dynamics::gpu_host::GpuDevice;
use rapier3d::math::Real;
use rapier3d::prelude::particle_pipeline::config::BackendPreference;
use rapier3d::prelude::particle_pipeline::{GpuConfig, GpuMode, GpuUnavailable};

use crate::rapier::gpu::device::HostDevice;

/// Environment variable that names the GPU library: a path to one file, or a
/// directory the dispatcher is searched in.
pub const ENV_LIB: &str = "MPS_GPU_LIB";

/// The library stem the host looks for, without platform decoration.
const STEM: &str = abi::NAME_DISPATCHER;

/// One open GPU library: the mapped file plus the symbols the host calls.
///
/// The struct exists so a resolved pointer is copied out of the `libloading`
/// symbol exactly once; `_file` keeps the mapping alive for as long as any of
/// those pointers can be called, and it is deliberately never dropped early.
pub(crate) struct Library {
    /// The mapped file. Never read; dropping it would unmap the code below.
    _file: libloading::Library,
    /// Where it was loaded from, for the report.
    path: PathBuf,
    /// `mps_gpu_probe_v1`.
    pub(crate) probe: abi::ProbeFn,
    /// `mps_gpu_release_v1`.
    pub(crate) release: abi::ReleaseFn,
    /// `mps_gpu_last_error_v1`.
    last_error: abi::LastErrorFn,
    /// `mps_gpu_fluid_step_v1`.
    pub(crate) fluid_step: abi::FluidStepFn,
    /// `mps_gpu_soft_step_v1`.
    pub(crate) soft_step: abi::SoftStepFn,
    /// `mps_gpu_rigid_step_v1`.
    pub(crate) rigid_step: abi::RigidStepFn,
    /// `mps_gpu_backend_name_v1`.
    backend_name: abi::BackendNameFn,
}

impl Library {
    /// The path this library was loaded from, for the report.
    pub(crate) fn path(&self) -> &Path {
        &self.path
    }

    /// The library's last error message, through the two-call protocol.
    ///
    /// `cap == 0` asks for the length, a second call with a buffer of that length
    /// copies it (the contract of
    /// [`mps_gpu_abi::copy_message`](mps_gpu_abi::copy_message)). `handle` may be
    /// null: the dispatcher then answers with its library-wide message, which is
    /// what a refused probe leaves behind.
    pub(crate) fn last_message(&self, handle: abi::DeviceHandle) -> String {
        let needed = unsafe { (self.last_error)(handle, std::ptr::null_mut(), 0) };
        if needed <= 1 {
            return String::new();
        }
        let mut buf = vec![0u8; needed as usize];
        let written = unsafe { (self.last_error)(handle, buf.as_mut_ptr(), buf.len()) };
        if written <= 0 {
            return String::new();
        }
        abi::read_text(&buf).to_string()
    }
}

/// Process-wide loader state.
struct State {
    /// The library an explicit registration pinned, if any. It wins over the
    /// library the default search order found.
    preferred: Option<Arc<Library>>,
    /// Libraries a later registration replaced. They stay here so the mappings
    /// (and every function pointer taken from them) outlive the replacement.
    retired: Vec<Arc<Library>>,
    /// The outcome of walking the search order, computed once. `None` means "not
    /// searched yet".
    search: Option<Result<Arc<Library>, String>>,
    /// Why the last attempt to obtain a library failed, kept for the report: a
    /// reason code alone cannot say which file was tried.
    last_error: Option<String>,
}

/// The process-wide loader state.
static STATE: OnceLock<Mutex<State>> = OnceLock::new();

/// Lock the loader state.
///
/// The lock is only ever taken inside the panic-free sections below, so a
/// poisoned state cannot happen; recovering the inner value instead of unwrapping
/// keeps a stray panic elsewhere from turning "no gpu" into a second panic.
fn state() -> MutexGuard<'static, State> {
    STATE
        .get_or_init(|| {
            Mutex::new(State {
                preferred: None,
                retired: Vec::new(),
                search: None,
                last_error: None,
            })
        })
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// The platform library file names for the dispatcher, best first.
///
/// Two spellings are accepted: the hyphenated stem a curated deployment ships
/// (`mps-gpu.dll`) and the underscore form `cargo` actually emits (`mps_gpu.dll`).
/// Refusing the second one would make "build it and copy the dll next to the
/// engine" - the obvious first attempt - silently find nothing.
fn library_file_names() -> [String; 2] {
    let prefix = platform_prefix();
    let suffix = platform_suffix();
    [
        format!("{prefix}{STEM}{suffix}"),
        format!("{prefix}{}{suffix}", STEM.replace('-', "_")),
    ]
}

/// The decoration the platform's loader expects before the stem.
fn platform_prefix() -> &'static str {
    if cfg!(target_os = "windows") {
        ""
    } else {
        "lib"
    }
}

/// The extension the platform's loader expects after the stem.
fn platform_suffix() -> &'static str {
    if cfg!(target_os = "windows") {
        ".dll"
    } else if cfg!(target_os = "macos") {
        ".dylib"
    } else {
        ".so"
    }
}

/// The files the default search order looks at, best first.
///
/// `MPS_GPU_LIB` may name the file itself (any name) or a directory to search in;
/// an entry that does not exist is simply skipped, so a stale variable cannot
/// hide the copy next to the executable.
fn candidate_paths() -> Vec<PathBuf> {
    let files = library_file_names();
    let mut paths: Vec<PathBuf> = Vec::new();
    if let Some(spec) = std::env::var_os(ENV_LIB) {
        let path = PathBuf::from(spec);
        if path.is_file() {
            paths.push(path);
        } else if path.is_dir() {
            for file in &files {
                paths.push(path.join(file));
            }
        }
    }
    if let Ok(exe) = std::env::current_exe()
        && let Some(dir) = exe.parent()
    {
        for file in &files {
            paths.push(dir.join(file));
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        for file in &files {
            paths.push(cwd.join(file));
        }
    }
    paths.dedup();
    paths
}

/// Open one library from an explicit path, verifying the contract first.
///
/// Loading a shared library runs its initialisers, which is why this is the only
/// place in the loader that touches the system loader at all.
fn open(path: &Path) -> Result<Arc<Library>, String> {
    let file = unsafe { libloading::Library::new(path) }
        .map_err(|error| format!("{}: {error}", path.display()))?;

    // ── The version first ──────────────────────────────────────────────────
    // Nothing else of a library whose layout is unknown may be touched, so this
    // is the only symbol resolved before the check.
    let version_of: abi::AbiVersionFn = unsafe {
        *file
            .get::<abi::AbiVersionFn>(abi::SYM_ABI_VERSION.as_bytes())
            .map_err(|error| format!("{}: {error}", path.display()))?
    };
    let version = unsafe { version_of() };
    if version != abi::ABI_VERSION {
        return Err(format!(
            "{}: ABI version {version} does not match the host's {}",
            path.display(),
            abi::ABI_VERSION
        ));
    }

    // ── Then every name of the contract ────────────────────────────────────
    // The presence check is the contract: a library missing one name is refused
    // as a unit. It runs over `DEVICE_SYMBOLS` itself, so a name the ABI adds is
    // covered before this module learns to call it.
    for name in abi::DEVICE_SYMBOLS {
        if unsafe { file.get::<unsafe extern "C" fn()>(name.as_bytes()) }.is_err() {
            return Err(format!(
                "{}: the library does not export {name}",
                path.display()
            ));
        }
    }

    // The typed table below covers every name the host calls. The presence loop
    // above is what makes "missing name" a refusal; these lookups can then only
    // fail on a library that changed between the two calls.
    macro_rules! required {
        ($ty:ty, $name:expr) => {
            match unsafe { file.get::<$ty>($name.as_bytes()) } {
                Ok(symbol) => *symbol,
                Err(error) => return Err(format!("{}: {error}", path.display())),
            }
        };
    }

    Ok(Arc::new(Library {
        probe: required!(abi::ProbeFn, abi::SYM_PROBE),
        release: required!(abi::ReleaseFn, abi::SYM_RELEASE),
        last_error: required!(abi::LastErrorFn, abi::SYM_LAST_ERROR),
        fluid_step: required!(abi::FluidStepFn, abi::SYM_FLUID_STEP),
        soft_step: required!(abi::SoftStepFn, abi::SYM_SOFT_STEP),
        rigid_step: required!(abi::RigidStepFn, abi::SYM_RIGID_STEP),
        backend_name: required!(abi::BackendNameFn, abi::SYM_BACKEND_NAME),
        path: path.to_path_buf(),
        _file: file,
    }))
}

// The typed table must grow with the contract: if the ABI gains a symbol, this
// assertion is what reminds the loader to keep the two lists in step.
const _: () = assert!(abi::DEVICE_SYMBOLS.len() == 12);

/// Walk the search order and open the first library that verifies.
///
/// Every failure is kept, not just the last one: "none of the three places held a
/// usable library" is a different report from "the file next to the executable
/// has a stale ABI version", and both have to be readable after the fact.
fn search() -> Result<Arc<Library>, String> {
    let mut failures: Vec<String> = Vec::new();
    for path in candidate_paths() {
        match open(&path) {
            Ok(library) => return Ok(library),
            Err(message) => failures.push(message),
        }
    }
    if failures.is_empty() {
        let names = library_file_names();
        Err(format!(
            "{} was not found in MPS_GPU_LIB, next to the executable, or in the working directory",
            names.join(" or ")
        ))
    } else {
        Err(failures.join("; "))
    }
}

/// The library in force, opening it on first use.
///
/// A registered library wins outright; otherwise the default search order is
/// walked once and its outcome reused, so the failure is as cheap to report as
/// the success.
fn active() -> Result<Arc<Library>, String> {
    let mut guard = state();
    if let Some(library) = guard.preferred.clone() {
        return Ok(library);
    }
    let outcome = match guard.search.clone() {
        Some(outcome) => outcome,
        None => {
            // The search runs under the lock, so two threads cannot map the same
            // file twice and report two different failures. A library that calls
            // back into this module from its initialiser would deadlock, which is
            // why this stays the only lock the loader holds while opening.
            let outcome = search();
            guard.search = Some(outcome.clone());
            outcome
        }
    };
    if let Err(message) = &outcome {
        guard.last_error = Some(message.clone());
    }
    outcome
}

/// Whether a GPU library is loaded and answered the ABI version check.
pub fn available() -> bool {
    active().is_ok()
}

/// The loaded library's own display name, for the report.
pub fn backend_name() -> Option<String> {
    let library = active().ok()?;
    let needed = unsafe { (library.backend_name)(std::ptr::null_mut(), 0) };
    if needed <= 1 {
        return None;
    }
    let mut buf = vec![0u8; needed as usize];
    let written = unsafe { (library.backend_name)(buf.as_mut_ptr(), buf.len()) };
    if written <= 0 {
        return None;
    }
    let name = abi::read_text(&buf).to_string();
    if name.is_empty() { None } else { Some(name) }
}

/// Why the last attempt to obtain a library failed, for the report.
///
/// `None` while a library is loaded and working. The text is the loader's own -
/// which files were tried and what each said - because the reason code a pipeline
/// records ("library missing") cannot carry it.
pub fn last_failure() -> Option<String> {
    state().last_error.clone()
}

/// Open exactly `path` and make it the library in force.
///
/// The file is verified with the same two refusals as the search, so a bad
/// registration cannot replace a library that works: the existing choice is only
/// touched once the new library has loaded *and* passed the version and symbol
/// checks. Registering the library already in force is a no-op, which makes the
/// call safe to repeat.
pub fn register_library(path: &Path) -> Result<(), String> {
    if !path.is_file() {
        return Err(format!("{}: not a file", path.display()));
    }
    // An idempotent re-registration costs nothing and cannot fail.
    if state()
        .preferred
        .as_ref()
        .is_some_and(|current| current.path() == path)
    {
        return Ok(());
    }

    let library = open(path)?;

    let mut guard = state();
    if let Some(previous) = guard.preferred.replace(Arc::clone(&library)) {
        // The replaced library is retired, not dropped: a device created from it
        // may still be running and its code must stay mapped.
        guard.retired.push(previous);
    }
    guard.last_error = None;
    Ok(())
}

/// Write `bytes` to a temporary file and register that file.
///
/// # Why the bytes go through a file
///
/// A shared library has to be a file: both the Windows and the POSIX loader map
/// one by path, and neither can load an image out of memory. That is the whole
/// reason this entry point exists - a JVM that carries a backend inside its jar
/// unpacks it, and the host then registers the unpacked copy.
///
/// The temporary file is deliberately **left in place**. The loader keeps it
/// mapped for the rest of the process, and on Windows deleting a mapped image is
/// refused anyway; a cleanup that ran early would either fail or unmap code a
/// live function pointer points into. The name is the sanitised caller name plus
/// the process id and a counter, so two images never collide.
pub fn register_library_bytes(bytes: &[u8], name: &str) -> Result<(), String> {
    if bytes.is_empty() {
        return Err(String::from("the library image is empty"));
    }
    let path = temporary_path(name);
    std::fs::write(&path, bytes).map_err(|error| format!("{}: {error}", path.display()))?;
    register_library(&path)
}

/// Counter that keeps two temporary images of one process apart.
static SERIAL: AtomicUsize = AtomicUsize::new(0);

/// A unique temporary file name for one library image.
fn temporary_path(name: &str) -> PathBuf {
    let mut safe = String::with_capacity(name.len());
    for ch in name.chars() {
        // Only characters that are legal in a file name on every platform: a
        // caller-supplied name must not be able to steer the path anywhere.
        if ch.is_ascii_alphanumeric() || matches!(ch, '-' | '_' | '.') {
            safe.push(ch);
        } else {
            safe.push('_');
        }
    }
    if safe.is_empty() {
        safe.push_str(STEM);
    }
    let serial = SERIAL.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    std::env::temp_dir().join(format!(
        "{}{STEM}-{safe}-{pid}-{serial}{}",
        platform_prefix(),
        platform_suffix()
    ))
}

/// Map one ABI status code onto the fork's reason type.
///
/// The ABI's codes are numbered exactly like the published
/// `MPS_FLUID_GPU_UNAVAILABLE_*` constants, which is why this is a one-for-one
/// correspondence and not a translation table. The text is the library's last
/// error message; where it is empty, the status itself is reported so the reason
/// is never a bare "initialisation failed:".
pub(crate) fn unavailable(status: i32, message: String) -> GpuUnavailable {
    let message = if message.is_empty() {
        format!("the gpu library reported status {status}")
    } else {
        message
    };
    match status {
        abi::STATUS_DISABLED => GpuUnavailable::Disabled,
        abi::STATUS_NO_ADAPTER => GpuUnavailable::NoAdapter,
        abi::STATUS_BACKEND_UNAVAILABLE => GpuUnavailable::BackendUnavailable,
        abi::STATUS_LIBRARY_MISSING => GpuUnavailable::LibraryMissing,
        abi::STATUS_PRECISION_MISMATCH => GpuUnavailable::PrecisionMismatch,
        abi::STATUS_INIT_FAILED => GpuUnavailable::InitFailed(message),
        abi::STATUS_DEVICE_LOST | abi::STATUS_INTERNAL => GpuUnavailable::DeviceLost(message),
        abi::STATUS_BUDGET_EXCEEDED => GpuUnavailable::BudgetExceeded(message),
        abi::STATUS_TOO_FEW => GpuUnavailable::TooFewParticles,
        // `STATUS_FEATURE_NOT_ENABLED`, `STATUS_UNSUPPORTED_PLATFORM`,
        // `STATUS_INVALID_ARGUMENT` and any code a newer library may invent: the
        // device cannot be used for a reason the host has no closer variant for,
        // which is an initialisation failure with the library's own words.
        _ => GpuUnavailable::InitFailed(message),
    }
}

/// Flatten the fork's policy into the ABI's.
///
/// Field by field, because the two structs are only related by meaning: the ABI
/// cannot name `GpuConfig` and the host cannot name `MpsGpuPolicyV1`'s role.
fn policy_of(config: &GpuConfig) -> abi::MpsGpuPolicyV1 {
    abi::MpsGpuPolicyV1 {
        mode: match config.mode {
            GpuMode::Auto => abi::MODE_AUTO,
            GpuMode::Off => abi::MODE_OFF,
        },
        // The ABI numbers these `0` portable, `1` Direct3D 12, `2` Metal, `3`
        // OpenGL; it deliberately publishes no constants, because a backend only
        // reads them as a ranking hint.
        backend: match config.backend {
            BackendPreference::Portable => 0,
            BackendPreference::Direct3d12 => 1,
            BackendPreference::Metal => 2,
            BackendPreference::OpenGl => 3,
        },
        prefer_discrete: u32::from(config.prefer_discrete),
        allow_software_adapters: u32::from(config.allow_software_adapters),
        reject_virtual_adapters: u32::from(config.reject_virtual_adapters),
        allow_f32_on_f64: u32::from(config.allow_f32_on_f64),
        // A backend uses this to decide whether its `f32` kernels are a lossy
        // choice for a host that computes in `Real`.
        host_real_bytes: size_of::<Real>() as u32,
        reserved: 0,
    }
}

/// The seam's device factory: create a device under `config`, or say why not.
///
/// Without a library this answers [`GpuUnavailable::LibraryMissing`], which the
/// pipelines report as reason code 10 - "the GPU library is not there" - and the
/// simulation keeps running on the CPU. The loader's message stays in
/// [`last_failure`] for the report.
pub fn probe(config: &GpuConfig) -> Result<Box<dyn GpuDevice>, GpuUnavailable> {
    // Re-installing a factory that is already installed is a no-op; it covers a
    // host that reached this function through `gpu::probe` without calling
    // `install_host` first, so the seam always ends up holding this module.
    super::ensure_installed();

    // `GpuMode::Off` promises that nothing device-related is touched at all, so the
    // refusal happens before the library is even mapped. A library would answer the
    // same status one call later; this keeps the stronger guarantee.
    if !config.gpu_allowed() {
        return Err(GpuUnavailable::Disabled);
    }

    let library = match active() {
        Ok(library) => library,
        // `active` has already recorded the message in the loader state.
        Err(_) => return Err(GpuUnavailable::LibraryMissing),
    };

    let policy = policy_of(config);
    let mut described = abi::MpsGpuInfoV1::default();
    let mut handle: abi::DeviceHandle = std::ptr::null_mut();
    let raw = unsafe { (library.probe)(&policy, &mut described, &mut handle) };
    if raw != abi::STATUS_OK || handle.is_null() {
        // "OK but no handle" is a broken library, not a decision.
        let status = if raw == abi::STATUS_OK {
            abi::STATUS_INIT_FAILED
        } else {
            raw
        };
        // A refused probe hands out no handle, so the message is the
        // library-wide one: with a null handle, `mps_gpu_last_error_v1` answers
        // from the dispatcher's own registry.
        let message = library.last_message(std::ptr::null_mut());
        return Err(unavailable(status, message));
    }

    Ok(Box::new(HostDevice::new(library, handle, &described)))
}
