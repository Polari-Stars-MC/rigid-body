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
//!
//! # Temporary images, and why they are content-addressed
//!
//! A library can only be mapped from a file, so [`register_library_bytes`] has to
//! write one. That file must then stay: `dlopen` / `LoadLibrary` map it for the
//! life of the process, and on Windows a mapped image cannot even be deleted. The
//! directory would therefore grow by one full backend copy per registration if
//! every call minted its own name - which matters because a JVM that re-registers
//! on every start is the caller this entry exists for.
//!
//! The name is the content hash instead: `<prefix>mps-gpu-<label>-<hash><suffix>`
//! under [`std::env::temp_dir`]. Registering the same bytes twice therefore maps
//! the **same** file and does not rewrite it; two different images get two
//! different names. The trade is that a file outlives the process that wrote it,
//! so a repeated deployment reuses the image an earlier run left behind - which is
//! exactly the reuse asked for, and safe because the name is derived from the
//! bytes. The label is the caller's, sanitised, and only makes the file
//! recognisable in the directory; the hash is the identity.
//!
//! The path a library was actually loaded from is reported by [`library_path`]
//! (and [`image_path`] computes where a given image would go), so a host can find
//! the files instead of having to guess the temporary directory's layout.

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

    /// The backend's own display name, through the same two-call protocol.
    ///
    /// `None` when the library has no name to give (a length of zero, or a name
    /// that does not fit the ABI's text rules). The dispatcher answers the
    /// backend it selected, or a "nothing loaded" marker before the first
    /// successful probe; either way this is display text, never an identity the
    /// host parses.
    fn display_name(&self) -> Option<String> {
        let needed = unsafe { (self.backend_name)(std::ptr::null_mut(), 0) };
        if needed <= 1 {
            return None;
        }
        let mut buf = vec![0u8; needed as usize];
        let written = unsafe { (self.backend_name)(buf.as_mut_ptr(), buf.len()) };
        if written <= 0 {
            return None;
        }
        let name = abi::read_text(&buf).to_string();
        if name.is_empty() { None } else { Some(name) }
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

/// What the most recent device probe answered.
///
/// Kept apart from [`State`] because it describes a *device*, not a library: the
/// two questions "is there a library?" and "did it hand out a usable device?"
/// have different answers on every machine that ships a backend but cannot run
/// one, and a caller that confuses them (the parity tests used to) either skips
/// a run it could have made or claims a device that never existed.
#[derive(Clone, Debug, Default)]
struct ReadyDevice {
    /// The backend's own display name, when the library gives one. A dispatcher
    /// names the backend it selected (`mps-wgpu`, `mps-cuda`, ...); a backend
    /// that has nothing to say leaves this `None`, which is not a failure.
    backend: Option<String>,
}

/// The most recent completed probe, or `None` while the most recent one failed.
///
/// "Completed" matters: a probe the policy refused ([`GpuUnavailable::Disabled`])
/// never asked the library, so it does not overwrite what the last real answer
/// was.
static LAST_DEVICE: OnceLock<Mutex<Option<ReadyDevice>>> = OnceLock::new();

/// Lock the record of the most recent device probe.
fn last_device() -> MutexGuard<'static, Option<ReadyDevice>> {
    LAST_DEVICE
        .get_or_init(|| Mutex::new(None))
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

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
///
/// This is a statement about the **library**, not about a device: a loaded
/// dispatcher can still refuse every candidate (no driver, no adapter, a
/// precision mismatch), and then no step ever runs on a device while this
/// answers `true`. A caller that needs a device asks [`device_ready`]; the
/// reason a library could not be opened is in [`last_failure`].
pub fn available() -> bool {
    active().is_ok()
}

/// Whether the most recent device probe the library answered succeeded.
///
/// The answer only changes when a probe is actually made: `GpuMode::Off` is
/// refused before the library is called, so turning the device off does not
/// erase the fact that one worked earlier. `false` therefore means "the last
/// time a device was asked for, it was not granted" - which is exactly the
/// condition under which a step stays on the CPU, and the fact a parity test
/// needs to explain a CPU fallback instead of claiming a device ran.
pub fn device_ready() -> bool {
    last_device().is_some()
}

/// The backend that answered the most recent successful device probe.
///
/// This is a snapshot taken when the device was created, not a fresh call into
/// the library: it names the backend the *device* came from (`mps-wgpu`,
/// `mps-cuda`, ...) and is `None` while no probe has succeeded, or when the
/// backend declines to name itself. [`backend_name`] is the different question
/// "what does the loaded library call itself right now", which is answerable
/// before any device exists.
pub fn device_backend_name() -> Option<String> {
    last_device()
        .as_ref()
        .and_then(|ready| ready.backend.clone())
}

/// The loaded library's own display name, for the report.
pub fn backend_name() -> Option<String> {
    active().ok().and_then(|library| library.display_name())
}

/// Why the last attempt to obtain a library failed, for the report.
///
/// `None` while a library is loaded and working. The text is the loader's own -
/// which files were tried and what each said - because the reason code a pipeline
/// records ("library missing") cannot carry it.
pub fn last_failure() -> Option<String> {
    state().last_error.clone()
}

/// The file the library in force was loaded from, for the report.
///
/// `None` while nothing is loaded, so a host can use this as the "what did you
/// load, and from where" answer beside [`backend_name`]. A library registered by
/// bytes answers with its temporary image - the only place that file is named -
/// which is what [`image_path`] computes in advance.
pub fn library_path() -> Option<PathBuf> {
    active().ok().map(|library| library.path().to_path_buf())
}

/// The temporary file an image of `bytes` lives in.
///
/// The name is derived from the bytes, so the answer is the same for the same
/// image: a repeat registration reuses the file instead of minting a second one
/// while the first stays mapped. `label` is sanitised into the name and only
/// makes it recognisable; it does not steer the path. See the module docs.
pub fn image_path(bytes: &[u8], label: &str) -> PathBuf {
    let hash = image_hash(bytes);
    temporary_dir().join(format!(
        "{}{STEM}-{}-{hash:016x}{}",
        platform_prefix(),
        sanitised(label),
        platform_suffix()
    ))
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
    // The lock spans the open, so two threads cannot map the same file twice and
    // a registration can never interleave with a mapping.
    let mut guard = state();
    install(&mut guard, path)
}

/// Install `path` as the library in force, with the state lock already held.
fn install(guard: &mut State, path: &Path) -> Result<(), String> {
    // An idempotent re-registration costs nothing and cannot fail.
    if guard
        .preferred
        .as_ref()
        .is_some_and(|current| current.path() == path)
    {
        return Ok(());
    }
    let library = open(path)?;
    if let Some(previous) = guard.preferred.replace(Arc::clone(&library)) {
        // The replaced library is retired, not dropped: a device created from it
        // may still be running and its code must stay mapped.
        guard.retired.push(previous);
    }
    guard.last_error = None;
    Ok(())
}

/// Write `bytes` to the file [`image_path`] derives, and register that file.
///
/// # Why the bytes go through a file
///
/// A shared library has to be a file: both the Windows and the POSIX loader map
/// one by path, and neither can load an image out of memory. That is the whole
/// reason this entry point exists - a JVM that carries a backend inside its jar
/// unpacks it, and the host then registers the unpacked copy.
///
/// The file is deliberately **left in place**. The loader keeps it mapped for the
/// rest of the process, and on Windows deleting a mapped image is refused anyway;
/// a cleanup that ran early would either fail or unmap code a live function
/// pointer points into. Because the name is the content hash, the second
/// registration of an image writes nothing and maps the file the first one left
/// behind - the algorithm is described in the module docs.
pub fn register_library_bytes(bytes: &[u8], label: &str) -> Result<(), String> {
    if bytes.is_empty() {
        return Err(String::from("the library image is empty"));
    }
    let path = image_path(bytes, label);
    // The write itself is under the lock: a second thread registering the same
    // image would otherwise truncate the file the first one is about to map.
    let mut guard = state();
    if let Err(message) = write_image(&path, bytes) {
        // A file this process cannot overwrite is one the loader already mapped
        // (a hash collision, or an image of another build under the same label).
        // Minting a per-call name is the fallback, not the rule.
        let alternate = unique_path(&path);
        write_image(&alternate, bytes)
            .map_err(|error| format!("{message} (fallback {}: {error})", alternate.display()))?;
        return install(&mut guard, &alternate);
    }
    install(&mut guard, &path)
}

/// Write the image, unless a file of that exact length is already there.
///
/// The name is the content hash, so "same length" is "same image" up to a hash
/// collision - and a file the loader already mapped must not be rewritten at all,
/// because opening a mapped image for writing is refused on Windows.
fn write_image(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    if std::fs::metadata(path).is_ok_and(|meta| meta.len() == bytes.len() as u64) {
        return Ok(());
    }
    std::fs::write(path, bytes)
}

/// Counter that keeps the collision fallback of [`unique_path`] apart.
static SERIAL: AtomicUsize = AtomicUsize::new(0);

/// The directory the temporary images live in.
fn temporary_dir() -> PathBuf {
    std::env::temp_dir()
}

/// A per-call name beside `base`, used when the content address is taken by a
/// file that cannot be overwritten.
fn unique_path(base: &Path) -> PathBuf {
    let stem = base
        .file_stem()
        .map(|stem| stem.to_string_lossy().into_owned())
        .unwrap_or_default();
    let serial = SERIAL.fetch_add(1, Ordering::Relaxed);
    temporary_dir().join(format!(
        "{stem}-{}-{serial}{}",
        std::process::id(),
        platform_suffix()
    ))
}

/// Content address of an image: FNV-1a, 64 bit.
///
/// Nothing here needs a cryptographic hash - the address only has to separate the
/// images a process is likely to register, and a collision costs a fallback name,
/// not correctness (see [`write_image`]).
fn image_hash(bytes: &[u8]) -> u64 {
    const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    const PRIME: u64 = 0x0000_0100_0000_01b3;
    let mut hash = OFFSET;
    for byte in bytes {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(PRIME);
    }
    hash
}

/// `label` reduced to characters that are legal in a file name everywhere.
///
/// A caller-supplied label must not be able to steer the path, so anything that
/// is not ASCII alphanumeric, `-`, `_` or `.` becomes `_`; an empty label falls
/// back to the router's stem.
fn sanitised(label: &str) -> String {
    let mut safe = String::with_capacity(label.len());
    for ch in label.chars() {
        if ch.is_ascii_alphanumeric() || matches!(ch, '-' | '_' | '.') {
            safe.push(ch);
        } else {
            safe.push('_');
        }
    }
    if safe.is_empty() {
        safe.push_str(STEM);
    }
    safe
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
///
/// The outcome is also recorded for [`device_ready`] and
/// [`device_backend_name`]: a machine that ships a backend but has no usable
/// device answers `available() == true` and `device_ready() == false`, and that
/// pair is the difference the tests used to miss.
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
        // The device that had worked earlier is gone from the caller's point of
        // view: the next step will be a CPU one, and `device_ready` has to say
        // so instead of remembering an older success.
        *last_device() = None;
        return Err(unavailable(status, message));
    }

    // Record the answer before the handle is owned by a device: the record
    // describes the backend and outlives the handle, and a caller may drop the
    // device immediately after creating it.
    let backend = library.display_name();
    *last_device() = Some(ReadyDevice { backend });
    Ok(Box::new(HostDevice::new(library, handle, &described)))
}
