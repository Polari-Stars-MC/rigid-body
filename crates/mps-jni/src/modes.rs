//! The access-mode probe: which optional modes this deployment can actually
//! serve.
//!
//! # Two facts, one answer
//!
//! "This host can be driven through the shared-memory arena" needs **both**
//! halves of the bundle:
//!
//! 1. **the implementation is compiled in** — `mps` was built with the `arena`
//!    feature, so `mps-core` carries the publisher, the command ring, the segment
//!    machinery and the slot writers. [`compiled`] answers this, and it asks
//!    `mps-core` (`rapier::world::arena_compiled`) so the `cfg` test lives in one
//!    place and this module cannot invent a second opinion;
//! 2. **the mode library is present** — `mps-arena` / `mps-unsafe` sits next to
//!    the host library and its descriptor passes the contract check.
//!
//! A mode is available only when both hold ([`ModeEntry::is_ok`]). Before the
//! build could be stripped, "present" was always enough; a stripped host plus a
//! present `mps_arena.dll` would then have advertised a mode it cannot serve —
//! `world_create_shared_arena` would answer `Bool::FALSE` with
//! `ERR_UNSUPPORTED` and every accessor `0`, while `modesEnabled()` claimed the
//! fast path was there. The two facts are therefore reported separately:
//! [`ModeEntry::compiled`] says whether the build carries the implementation, and
//! [`RESOLUTION_NOT_COMPILED`] says "the file is there, this host was built
//! without it" instead of pretending the library is missing.
//!
//! Both bundle modes are views of the same arena — `mps-arena` reads it through
//! `java.lang.foreign`, `mps-unsafe` through `sun.misc.Unsafe` — so a host built
//! without the arena cannot serve either one, and [`compiled`] answers the same
//! way for both.
//!
//! # What a mode library is
//!
//! `mps` (this crate's cdylib) is the host library. A deployment may put an
//! optional second shared library next to it — `mps-arena` or `mps-unsafe` — and
//! that file *is* the announcement of an access mode: "this host can also be
//! driven through the shared-memory arena" or "… through `sun.misc.Unsafe`". The
//! handshake is [`mps_mode_abi`]'s: resolve the descriptor symbol of the mode
//! being probed ([`mps_mode_abi::descriptor_symbol`] — each mode library names its
//! own, `mps_arena_mode_descriptor_v1` / `mps_unsafe_mode_descriptor_v1`), read
//! the `static` [`ModeDescriptor`] it returns, and hand it to
//! [`mps_mode_abi::check_descriptor`]. Nothing else crosses, and no code from the
//! mode library is ever called.
//!
//! The GPU stack uses the same shape (`mps-core` → `mps-gpu` → a backend), which
//! is why the probe below mirrors `mps_gpu::backend`: two spellings of the file
//! name, a fixed directory order, and a refusal instead of a guess.
//!
//! # Where it looks, and where it must not look
//!
//! 1. the directory **of the host library itself** — the directory `mps.dll`
//!    lives in, which is what a deployment "ships next to the host" means;
//! 2. every directory listed in the [`ENV_MODE_PATH`] environment variable, in
//!    order;
//! 3. nothing else.
//!
//! A bare file name passed to the loader would follow the operating system's
//! search path (`PATH`, `LD_LIBRARY_PATH`, the working directory), and a process
//! almost always has a *different* build of the engine somewhere along it. Picking
//! that one up would silently pair a host with a mode library of a different
//! vintage, which is exactly the failure the descriptor's ABI version exists to
//! prevent — so the probe never asks for a bare name.
//!
//! The host library's own directory is not `current_exe()`: this code runs inside
//! a JVM (or any host that `dlopen`ed `mps`), so `current_exe` is the *host
//! process*, and the mode libraries are shipped next to `mps`, not next to
//! `java.exe`. The platform mechanism that answers "which file am I in" is
//! `GetModuleHandleExW` + `GetModuleFileNameW` on Windows and `dladdr` on unix,
//! both declared here directly: a dependency for two `extern` blocks would be
//! more code than the blocks.
//!
//! When that directory cannot be resolved, the probe falls back to
//! [`ENV_MODE_PATH`] alone and says so — [`ModeReport::host_dir`] is `None`, and
//! the report is the only place the difference is visible.
//!
//! # Why the libraries stay loaded
//!
//! The loaded `Library` values are stored in the report, which lives in a
//! [`OnceLock`] for the life of the process. Dropping a `Library` unmaps the code,
//! and this module hands the host a pointer into that image (the descriptor) plus
//! the promise that the mode is available; a later call that reused either would
//! be a use-after-unmap. "Loaded once, never unloaded" is the only ordering that
//! cannot dangle, and a mode library is not something a deployment swaps at run
//! time.
//!
//! # Pure pieces
//!
//! [`candidate_file_names`], [`mode_file_names`] and the descriptor check
//! ([`mps_mode_abi::check_descriptor`]) are pure and tested from the mirror.
//! [`probe_directory`] is the loading path with an explicit directory list, used
//! by the tests to prove that a directory with no candidate file is reported as
//! absent instead of panicking.

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use libloading::Library;
use mps_mode_abi::{
    DESCRIPTOR_OK, DescriptorFn, MODE_ARENA, MODE_COUNT, MODE_UNSAFE, MODES, ModeDescriptor,
    check_descriptor, descriptor_symbol,
};

use crate::prelude::*;

/// The environment variable that adds directories to the probe's search path.
///
/// Separated the way the platform separates a path list (`;` on Windows, `:` on
/// unix) — [`std::env::split_paths`] applies the same rule. Empty entries are
/// skipped, and so is an entry that is not a directory, so a trailing separator is
/// harmless.
pub const ENV_MODE_PATH: &str = "MPS_MODE_PATH";

// ── Per-mode state ──────────────────────────────────────────────────────────

/// The mode is not available: no candidate file was found, none of them could be
/// loaded, or the host library was built without the implementation
/// ([`RESOLUTION_NOT_COMPILED`]).
///
/// The three cases differ in the entry's `resolution` and `path`, not in the
/// state: a host that only reads the state is told "do not use this mode", which
/// is the one thing all three mean.
pub const MODE_STATE_ABSENT: u32 = 0;
/// The mode is available: the implementation is compiled into this host, a
/// library was found and loaded, and its descriptor was accepted. All three hold
/// — the probe never reports this state for a stripped host.
pub const MODE_STATE_OK: u32 = 1;
/// A library was found and loaded, but its descriptor was refused. The mode is
/// *not* available; [`ModeEntry::check_status`] says why.
pub const MODE_STATE_REFUSED: u32 = 2;

// ── How a mode entry was resolved ───────────────────────────────────────────

/// The library was found and accepted.
pub const RESOLUTION_FOUND: u32 = 0;
/// No candidate file exists in any searched directory, and the probe could not
/// resolve the host library's own directory either — so only [`ENV_MODE_PATH`]
/// was searched.
pub const RESOLUTION_HOST_DIR_UNKNOWN: u32 = 1;
/// No candidate file exists in any searched directory.
pub const RESOLUTION_NOT_FOUND: u32 = 2;
/// A candidate file exists but the platform loader refused it (not a shared
/// library, wrong architecture, a missing dependency of its own).
pub const RESOLUTION_LOAD_FAILED: u32 = 3;
/// The file loaded but does not export the descriptor symbol of the mode being
/// probed ([`mps_mode_abi::descriptor_symbol`]): a stale copy, a library of
/// another mode, or a file that is not a mode library at all.
pub const RESOLUTION_SYMBOL_MISSING: u32 = 4;
/// The symbol resolved, but the descriptor failed
/// [`mps_mode_abi::check_descriptor`].
pub const RESOLUTION_REFUSED: u32 = 5;
/// The caller asked about a mode id this host does not know.
pub const RESOLUTION_UNKNOWN_MODE: u32 = 6;
/// A candidate file is present, but this host library was built without the
/// mode's implementation ([`compiled`] is `false`), so nothing can serve it.
///
/// Distinct from [`RESOLUTION_NOT_FOUND`] ("ship the library") and from
/// [`RESOLUTION_REFUSED`] ("ship a compatible one"), because the fix is the
/// other way round: ship a host built with the mode, or drop the library from a
/// deployment that does not want the mode. The probe does not even load the
/// file in this case — running a foreign library's initialisers to answer a
/// question this host has already answered is not free.
pub const RESOLUTION_NOT_COMPILED: u32 = 7;

/// One mode's outcome: the state the Java surface reports, plus why.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModeEntry {
    /// Which mode this is ([`MODE_ARENA`] or [`MODE_UNSAFE`]).
    pub mode: u32,
    /// [`MODE_STATE_ABSENT`], [`MODE_STATE_OK`] or [`MODE_STATE_REFUSED`].
    pub state: u32,
    /// One of the `RESOLUTION_*` codes; the reason behind [`Self::state`].
    pub resolution: u32,
    /// [`DESCRIPTOR_OK`] when the descriptor was accepted, otherwise the
    /// `DESCRIPTOR_*` code that refused it. `DESCRIPTOR_OK` also means "never got
    /// that far".
    pub check_status: u32,
    /// The contract version the mode library reported, or `0` when none did.
    pub contract_version: u32,
    /// Whether this host library was built with the mode's implementation
    /// ([`compiled`]). The build half of the answer, reported next to the
    /// deployment half ([`Self::path`]) instead of folded into it.
    pub compiled: bool,
    /// The file the probe ended up looking at, when it found one.
    pub path: Option<PathBuf>,
}

impl ModeEntry {
    /// An entry for `mode` with nothing found yet.
    fn absent(mode: u32, resolution: u32) -> Self {
        Self {
            mode,
            state: MODE_STATE_ABSENT,
            resolution,
            check_status: DESCRIPTOR_OK,
            contract_version: 0,
            compiled: compiled(mode),
            path: None,
        }
    }

    /// Whether this mode is usable: the implementation is compiled into this
    /// host **and** the deployment ships a library the probe accepted.
    pub fn is_ok(&self) -> bool {
        self.state == MODE_STATE_OK && self.compiled
    }
}

/// Whether `mode`'s implementation is compiled into this host library.
///
/// The *build* half of availability. It asks `mps-core`
/// (`rapier::world::arena_compiled`) instead of testing a feature here, so a
/// crate that renames or splits its features cannot leave this answer behind
/// the implementation it describes.
///
/// `false` for a mode id this build does not know: no known mode, no
/// implementation.
pub fn compiled(mode: u32) -> bool {
    match mode {
        // One arena, two ways to read it: `mps-arena` through
        // `java.lang.foreign`, `mps-unsafe` through `sun.misc.Unsafe`. Both
        // need the arena the host publishes, so both follow its build flag.
        MODE_ARENA | MODE_UNSAFE => wo::arena_compiled(),
        _ => false,
    }
}

/// The result of one probe, cached for the process lifetime.
///
/// Built once by [`report`]; every accessor is an ordinary read after that.
#[derive(Debug)]
pub struct ModeReport {
    /// One entry per known mode, in [`MODES`] order.
    entries: Vec<ModeEntry>,
    /// The directories the probe actually searched, in order.
    search_dirs: Vec<PathBuf>,
    /// The host library's own directory, or `None` when it could not be resolved
    /// (in which case `search_dirs` holds [`ENV_MODE_PATH`] only).
    host_dir: Option<PathBuf>,
    /// The loaded libraries, never dropped: see the module docs.
    ///
    /// Held here rather than in a separate leak so the report and the load set
    /// cannot disagree about their lifetime.
    _libraries: Vec<Library>,
}

impl ModeReport {
    /// Every mode entry, in [`MODES`] order.
    pub fn entries(&self) -> &[ModeEntry] {
        &self.entries
    }

    /// The entry for `mode`, or `None` for a mode id this build does not know.
    pub fn entry(&self, mode: u32) -> Option<&ModeEntry> {
        self.entries.iter().find(|entry| entry.mode == mode)
    }

    /// The directories the probe searched, in order.
    ///
    /// This is also the list a deployment should compare its own layout against
    /// when a mode comes up absent.
    pub fn search_dirs(&self) -> &[PathBuf] {
        &self.search_dirs
    }

    /// The host library's own directory, when it could be resolved.
    pub fn host_dir(&self) -> Option<&Path> {
        self.host_dir.as_deref()
    }

    /// A bit mask of `1 << mode` for every mode whose state is
    /// [`MODE_STATE_OK`].
    ///
    /// `0` means "this host runs the classic FFI read-back path only". The value
    /// is an `i32` because it crosses the JNI boundary as a Java `int`; the mode
    /// ids are small, so the shift stays inside the type, and the contract crate
    /// pins that with a compile-time assertion.
    pub fn enabled_mask(&self) -> i32 {
        let mut mask = 0u32;
        for entry in &self.entries {
            if entry.is_ok() {
                mask |= 1u32 << entry.mode;
            }
        }
        mask as i32
    }

    /// The contract version of `mode`, or `0` when it is not available.
    pub fn contract_version(&self, mode: u32) -> u32 {
        match self.entry(mode) {
            Some(entry) if entry.is_ok() => entry.contract_version,
            _ => 0,
        }
    }

    /// Whether `mode`'s implementation is compiled into this host library.
    ///
    /// [`Self::entry`] carries the same value next to the deployment half, so a
    /// caller that formats the whole report does not need this accessor; it
    /// exists for the caller that only has a mode id.
    pub fn compiled(&self, mode: u32) -> bool {
        self.entry(mode).is_some_and(|entry| entry.compiled)
    }
}

/// The process-wide probe result, computed on first use.
///
/// One probe per process: the answer cannot change (a mode library is part of the
/// deployment, not of the run), and the loaded libraries must not be unloaded, so
/// a second probe would only risk a second copy of the same image.
pub fn report() -> &'static ModeReport {
    static REPORT: OnceLock<ModeReport> = OnceLock::new();
    REPORT.get_or_init(scan)
}

/// Whether `mode` is available: its implementation is compiled into this host
/// **and** the deployment ships a library the probe accepted.
pub fn available(mode: u32) -> bool {
    report().entry(mode).is_some_and(ModeEntry::is_ok)
}

// ── Candidate names ─────────────────────────────────────────────────────────

/// The platform's library file names for a name stem, best first.
///
/// Same rule as `mps_gpu::backend::library_file_names`, and the same two
/// spellings: the hyphenated stem a curated deployment ships (`mps-arena.dll`)
/// and the underscore form `cargo` emits (`mps_arena.dll`). Both are accepted
/// because a `cdylib` built by hand and one copied out of a target directory
/// differ exactly there.
pub fn candidate_file_names(stem: &str) -> [String; 2] {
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

/// The library name stem of `mode`.
///
/// `None` for a mode id this build does not know: the probe then reports
/// [`RESOLUTION_UNKNOWN_MODE`] instead of searching for a file that cannot be
/// named.
pub fn mode_stem(mode: u32) -> Option<&'static str> {
    match mode {
        MODE_ARENA => Some("mps-arena"),
        MODE_UNSAFE => Some("mps-unsafe"),
        _ => None,
    }
}

/// [`candidate_file_names`] for a mode id.
pub fn mode_file_names(mode: u32) -> Option<[String; 2]> {
    mode_stem(mode).map(candidate_file_names)
}

// ── Search path ─────────────────────────────────────────────────────────────

/// The directories listed in [`ENV_MODE_PATH`], in order.
///
/// An unset or empty variable contributes nothing; so does an entry that is not a
/// directory, because a file in that position is a deployment mistake the probe
/// should not turn into a load attempt.
pub fn env_mode_dirs() -> Vec<PathBuf> {
    let Some(value) = std::env::var_os(ENV_MODE_PATH) else {
        return Vec::new();
    };
    std::env::split_paths(&value)
        .filter(|path| !path.as_os_str().is_empty() && path.is_dir())
        .collect()
}

/// A function whose address identifies the image this module was compiled into.
///
/// Taking its address is what keeps it in the object file; it is never called.
/// `GetModuleHandleExW` and `dladdr` both take an address *inside* the image they
/// should identify, and the host library is the image that contains this code.
fn host_library_anchor() {}

/// The directory the host library itself lives in, resolved by the platform.
///
/// `None` when the platform offers no mechanism this build uses, or when the
/// mechanism failed — see the module docs for what the probe does then.
pub fn host_library_dir() -> Option<PathBuf> {
    platform::module_dir().filter(|dir| dir.is_dir())
}

/// The directories [`scan`] searches, in order, plus the host directory when it
/// was resolved.
fn search_dirs() -> (Vec<PathBuf>, Option<PathBuf>) {
    let host_dir = host_library_dir();
    let mut dirs: Vec<PathBuf> = Vec::new();
    if let Some(dir) = &host_dir {
        dirs.push(dir.clone());
    }
    for dir in env_mode_dirs() {
        // A deployment that lists the host directory twice would otherwise make
        // the probe look at the same file twice for no reason.
        if !dirs.contains(&dir) {
            dirs.push(dir);
        }
    }
    (dirs, host_dir)
}

// ── The probe ───────────────────────────────────────────────────────────────

/// Probe one mode over an explicit directory list, keeping the library alive.
///
/// The first candidate that loads, exports the symbol and passes the descriptor
/// check wins; every other outcome is recorded on the returned entry. A candidate
/// that exists but fails is not the end of the search: a deployment may leave a
/// stale copy in the host directory and a good one in [`ENV_MODE_PATH`].
fn probe_mode(mode: u32, dirs: &[PathBuf], keep: &mut Vec<Library>) -> ModeEntry {
    // Both answers are keyed by mode id, so one `let` pins "a file name and a
    // symbol name exist for this mode": an id this build does not know gets the
    // unknown-mode report instead of a search for things that cannot be named.
    let (Some(files), Some(symbol_name)) = (mode_file_names(mode), descriptor_symbol(mode)) else {
        return ModeEntry::absent(mode, RESOLUTION_UNKNOWN_MODE);
    };
    let fallback_resolution = if dirs.is_empty() {
        RESOLUTION_HOST_DIR_UNKNOWN
    } else {
        RESOLUTION_NOT_FOUND
    };
    let mut entry = ModeEntry::absent(mode, fallback_resolution);

    for dir in dirs {
        for file in &files {
            let path = dir.join(file);
            if !path.is_file() {
                continue;
            }
            if entry.path.is_none() {
                entry.path = Some(path.clone());
            }
            // The build half is answered before anything is loaded: a host
            // without the implementation cannot serve any candidate file, so
            // the honest answer is "the file is there and this host was built
            // without the mode" — and loading it to learn a contract version
            // nothing here could honour would only run foreign initialisers.
            if !entry.compiled {
                entry.resolution = RESOLUTION_NOT_COMPILED;
                return entry;
            }
            // SAFETY: loading a shared library runs its initialisers, which is
            // inherently unsafe and is the whole point of this call. The library
            // is stored in `keep` on success, so it can never be unmapped while a
            // descriptor pointer into it is in use.
            let Ok(library) = (unsafe { Library::new(&path) }) else {
                entry.resolution = RESOLUTION_LOAD_FAILED;
                continue;
            };
            // SAFETY: `get` takes the symbol name the contract publishes for this
            // mode and casts it to the signature that contract documents. The
            // lookup is per-mode, so a file of another mode never answers here.
            let Ok(symbol) = (unsafe { library.get::<DescriptorFn>(symbol_name) }) else {
                entry.resolution = RESOLUTION_SYMBOL_MISSING;
                continue;
            };
            // SAFETY: the symbol is documented to answer a pointer to a `static`
            // descriptor that lives as long as the library, which is kept alive
            // below.
            let descriptor: *const ModeDescriptor = unsafe { symbol() };
            if descriptor.is_null() {
                entry.resolution = RESOLUTION_SYMBOL_MISSING;
                continue;
            }
            // SAFETY: non-null, produced by the symbol that promises a `static`
            // `ModeDescriptor`, and the library has not been dropped.
            let descriptor = unsafe { &*descriptor };
            let status = check_descriptor(descriptor, mode);
            entry.check_status = status;
            entry.contract_version = descriptor.contract_version;
            entry.path = Some(path);
            if status != DESCRIPTOR_OK {
                // Refused, not absent: the file is a mode library, just not one
                // this host can use. The remaining candidates are still worth
                // trying.
                entry.state = MODE_STATE_REFUSED;
                entry.resolution = RESOLUTION_REFUSED;
                continue;
            }
            entry.state = MODE_STATE_OK;
            entry.resolution = RESOLUTION_FOUND;
            keep.push(library);
            return entry;
        }
    }
    entry
}

/// Probe one mode in one directory, without keeping the loaded library.
///
/// The test-facing twin of the internal probe: it proves the "no candidate file
/// is absent, not a panic" path against a directory the caller controls. A caller
/// that finds a library here gets a pointer into an image that is unloaded when
/// this function returns, so it must not serve a host with it — only inspect the
/// outcome.
pub fn probe_directory(mode: u32, dir: &Path) -> ModeEntry {
    probe_mode(mode, &[dir.to_path_buf()], &mut Vec::new())
}

/// The one probe of this process: resolve the search path, then every mode.
fn scan() -> ModeReport {
    let (search_dirs, host_dir) = search_dirs();
    let mut libraries = Vec::new();
    let entries = MODES
        .iter()
        .map(|mode| probe_mode(*mode, &search_dirs, &mut libraries))
        .collect();
    ModeReport {
        entries,
        search_dirs,
        host_dir,
        _libraries: libraries,
    }
}

// ── The platform mechanism ──────────────────────────────────────────────────

#[cfg(target_os = "windows")]
mod platform {
    use super::host_library_anchor;
    use std::ffi::OsString;
    use std::os::windows::ffi::OsStringExt;
    use std::path::PathBuf;

    /// A `HMODULE`: an opaque handle, not a pointer to anything this code reads.
    type Module = *mut core::ffi::c_void;
    /// The handle is for the module that contains the given address; do not
    /// increment its reference count (nothing in this process would release it).
    const GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS: u32 = 0x0000_0004;
    const GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT: u32 = 0x0000_0002;
    /// Long enough for any path the loader reports. The API truncates rather than
    /// overflows, and a truncated answer simply fails the `is_dir` check.
    const MAX_PATH_UNITS: u32 = 32_768;

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetModuleHandleExW(flags: u32, module_name: *const u16, module: *mut Module) -> i32;
        fn GetModuleFileNameW(module: Module, file_name: *mut u16, size: u32) -> u32;
    }

    /// The directory of the module that contains this code — `mps.dll`, not the
    /// JVM that loaded it.
    pub(super) fn module_dir() -> Option<PathBuf> {
        let anchor = host_library_anchor as *const () as *const u16;
        let mut module: Module = std::ptr::null_mut();
        // SAFETY: both calls take caller-owned buffers and a handle; `anchor` is
        // the address of a function in this image, which is what the flag means.
        unsafe {
            let ok = GetModuleHandleExW(
                GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS
                    | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                anchor,
                &mut module,
            );
            if ok == 0 || module.is_null() {
                return None;
            }
            let mut buffer = vec![0u16; MAX_PATH_UNITS as usize];
            let written = GetModuleFileNameW(module, buffer.as_mut_ptr(), MAX_PATH_UNITS);
            if written == 0 {
                return None;
            }
            buffer.truncate(written as usize);
            let path = PathBuf::from(OsString::from_wide(&buffer));
            path.parent().map(PathBuf::from)
        }
    }
}

#[cfg(all(unix, not(any(target_os = "macos", target_os = "ios"))))]
mod platform {
    use super::host_library_anchor;
    use super::path_from_loader;
    use std::ffi::CStr;
    use std::path::PathBuf;

    /// The subset of `Dl_info` this module reads. The real struct has four fields
    /// on every platform that defines it, and only `dli_fname` is used.
    #[repr(C)]
    struct DlInfo {
        dli_fname: *const core::ffi::c_char,
        dli_fbase: *mut core::ffi::c_void,
        dli_sname: *const core::ffi::c_char,
        dli_saddr: *mut core::ffi::c_void,
    }

    // glibc and bionic keep `dladdr` in libdl; musl's libc and the BSDs export it
    // directly. The attribute is spelled out for the two that need it instead of
    // adding a crate for one declaration.
    #[cfg_attr(any(target_os = "linux", target_os = "android"), link(name = "dl"))]
    unsafe extern "C" {
        fn dladdr(addr: *const core::ffi::c_void, info: *mut DlInfo) -> i32;
    }

    /// The directory of the shared object that contains this code —
    /// `libmps.so`, not the JVM that loaded it.
    pub(super) fn module_dir() -> Option<PathBuf> {
        let mut info = DlInfo {
            dli_fname: std::ptr::null(),
            dli_fbase: std::ptr::null_mut(),
            dli_sname: std::ptr::null(),
            dli_saddr: std::ptr::null_mut(),
        };
        // SAFETY: `dladdr` fills `info` for the address given; the address is a
        // function in this image, so a match is the library this code came from.
        let resolved = unsafe {
            dladdr(
                host_library_anchor as *const () as *const core::ffi::c_void,
                &mut info,
            )
        };
        if resolved == 0 || info.dli_fname.is_null() {
            return None;
        }
        // SAFETY: `dladdr` guarantees a NUL-terminated path on success.
        path_from_loader(unsafe { CStr::from_ptr(info.dli_fname) })
    }
}

#[cfg(any(target_os = "macos", target_os = "ios"))]
mod platform {
    use super::host_library_anchor;
    use super::path_from_loader;
    use std::ffi::CStr;
    use std::path::PathBuf;

    #[repr(C)]
    struct DlInfo {
        dli_fname: *const core::ffi::c_char,
        dli_fbase: *mut core::ffi::c_void,
        dli_sname: *const core::ffi::c_char,
        dli_saddr: *mut core::ffi::c_void,
    }

    #[link(name = "System")]
    unsafe extern "C" {
        fn dladdr(addr: *const core::ffi::c_void, info: *mut DlInfo) -> i32;
    }

    /// [`super::platform`]'s lookup, against libSystem.
    pub(super) fn module_dir() -> Option<PathBuf> {
        let mut info = DlInfo {
            dli_fname: std::ptr::null(),
            dli_fbase: std::ptr::null_mut(),
            dli_sname: std::ptr::null(),
            dli_saddr: std::ptr::null_mut(),
        };
        // SAFETY: see the unix variant.
        let resolved = unsafe {
            dladdr(
                host_library_anchor as *const () as *const core::ffi::c_void,
                &mut info,
            )
        };
        if resolved == 0 || info.dli_fname.is_null() {
            return None;
        }
        // SAFETY: `dladdr` guarantees a NUL-terminated path on success.
        path_from_loader(unsafe { CStr::from_ptr(info.dli_fname) })
    }
}

/// Turn the loader's answer into the directory of the image.
///
/// `dli_fname` is the path the object was opened with, which may be relative to
/// the loader's working directory at open time; a relative answer is joined to the
/// current directory and canonicalised so the report is usable either way.
#[cfg(unix)]
fn path_from_loader(path: &std::ffi::CStr) -> Option<PathBuf> {
    use std::ffi::OsStr;
    use std::os::unix::ffi::OsStrExt;

    let path = PathBuf::from(OsStr::from_bytes(path.to_bytes()));
    if path.is_absolute() {
        return path.parent().map(PathBuf::from);
    }
    let absolute = std::env::current_dir().ok()?.join(&path);
    absolute
        .canonicalize()
        .ok()
        .and_then(|path| path.parent().map(PathBuf::from))
}

/// A platform with neither mechanism: the probe searches [`ENV_MODE_PATH`] only
/// and the report records that the host directory is unknown.
#[cfg(not(any(target_os = "windows", unix)))]
mod platform {
    use std::path::PathBuf;

    pub(super) fn module_dir() -> Option<PathBuf> {
        None
    }
}

// ── The Java surface ────────────────────────────────────────────────────────

// A bit mask of `1 << mode` for every mode whose state is `MODE_STATE_OK`.
// `0` is the answer a host uses to pick its read path: no bit set means the
// classic FFI read-back that every build has.
jni_space!(int modesEnabled() {
    report().enabled_mask()
});

// Whether one mode is available, by `mps_mode_abi`'s mode id. The id is an
// `int`, not a Java enum: a host built against this version can ask about a mode
// id a later build defines, and gets `false` instead of a compile error.
jni_space!(boolean modeAvailable(int mode) {
    if available(u32_from_jint(mode)) { 1 } else { 0 }
});

// The contract version of one mode's symbols, or `0` when it is unavailable. A
// host compares this against the version it was built for before it trusts a
// symbol beyond the descriptor.
jni_space!(int modeContractVersion(int mode) {
    report().contract_version(u32_from_jint(mode)) as jint
});

// The mask is an `i32` on the Java side and `1 << mode` on this side, so the ids
// must stay below the width; `MODES` is the list the contract crate defines.
const _: () = assert!(MODE_ARENA < 32 && MODE_UNSAFE < 32);
const _: () = assert!(MODE_COUNT == MODES.len());
