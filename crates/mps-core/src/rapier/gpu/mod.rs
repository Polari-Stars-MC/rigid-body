//! The GPU face of the host: opening the loadable device library and handing it
//! to the engine's pipelines.
//!
//! # Where this sits
//!
//! ```text
//! mps (this library) --dlopen--> mps-gpu (dispatcher) --dlopen--> mps-wgpu
//!                                                     \---------> mps-cuda
//! ```
//!
//! The engine's three GPU stages (the fluid pair stage, the soft strain limiter
//! and the rigid contact relaxation) call into
//! [`gpu_host`](rapier3d::dynamics::gpu_host), which owns no device type: it defines
//! the shape of one step and asks the *host* for an implementation. This module is
//! that host half. It owns the loader ([`loader`]), the `dyn GpuDevice` built on
//! top of one opened library ([`device`]) and the four C entries a JVM uses to ask
//! about and register a library.
//!
//! # Why the device code is not linked in
//!
//! Every deployment used to carry a graphics stack it usually never used, and the
//! choice was frozen at build time. Now the device code lives in shared libraries
//! that are built next to this one and opened at run time, so a machine without a
//! usable device runs the CPU path without any of that code being mapped, and a
//! machine with one gets it without a rebuild.
//!
//! # Installing the factory
//!
//! [`install_host`] stores [`loader::probe`] in the seam
//! ([`gpu_host::install`]). It must happen before the first pipeline step of the
//! process, and Rust has no module initialiser to do it automatically, so there
//! are two ways in:
//!
//! * an embedder (`mps-jni`, `mps-ffm`) calls [`install_host`] once at start-up;
//! * every entry of this module calls [`ensure_installed`], so a host that only
//!   registers a library, or only asks whether a GPU is available, ends up with
//!   the seam installed as well.
//!
//! Without either, the seam answers [`GpuUnavailable::LibraryMissing`] - reason
//! code 10, "the GPU library is not there" - which is exactly what a build with no
//! GPU deployment has to report, and the simulation still runs on the CPU. Nothing
//! panics for a missing device.
//!
//! # Additive only
//!
//! `gpu_available`, `gpu_register_library`, `gpu_register_library_bytes` and
//! `gpu_copy_backend_name` are new names: no published entry point of this crate
//! changes shape, and no published reason code changes meaning. The reason codes
//! are the ABI's own status codes, so the mapping from "what the library said" to
//! "what the pipeline reports" is a cast, not a translation (see
//! `loader::unavailable`).
//!
//! # Temporary images
//!
//! [`register_library_bytes`] has to write the image to a file, because no
//! supported loader maps one out of memory, and the file then stays for the life
//! of the process. Its name is the content hash, so registering the same image
//! again reuses that file instead of leaving a second copy of the backend in the
//! temporary directory. [`library_path`] reports the file in force and
//! [`image_path`] computes where a given image would be written, so a host can
//! find the files instead of guessing the layout. The full reasoning is in
//! [`loader`]'s module docs.
//!
//! [`GpuUnavailable::LibraryMissing`]: rapier3d::prelude::particle_pipeline::GpuUnavailable::LibraryMissing

pub mod device;
pub mod loader;

// The two registration helpers are the module's public surface for an embedder
// (and for the JNI layer), so they are re-exported here instead of forcing a
// caller to reach through `loader`.
pub use loader::{register_library, register_library_bytes};

use rapier3d::dynamics::gpu_host;

use crate::rapier::error::{
    ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_UNSUPPORTED, clear_error, ffi_guard,
    set_error,
};
use crate::rapier::ffi::Bool;

/// Install this module's device factory in the seam.
///
/// Returns whether this call was the one that installed it: the seam accepts one
/// factory per process, so a second call changes nothing and answers `false`.
/// That is deliberate - replacing a device factory under a running simulation is
/// not something an embedder should be able to do by accident.
pub fn install_host() -> bool {
    gpu_host::install(loader::probe)
}

/// Install the factory if nobody has yet.
///
/// Used by every entry of this module: a stale "no factory" state would make the
/// pipelines report a missing library even when one is registered and working.
pub fn ensure_installed() {
    gpu_host::install(loader::probe);
}

/// Whether a GPU library is loaded and answered the ABI version check.
///
/// "Loaded" can only be known by trying, so the first call performs the search
/// once and every later call answers from the cached outcome.
pub fn available() -> bool {
    ensure_installed();
    loader::available()
}

/// The loaded library's own display name (`mps-wgpu`, `mps-cuda`, ...), for the
/// report.
///
/// `None` when no library is loaded, or when the loaded one has no name to give.
pub fn backend_name() -> Option<String> {
    ensure_installed();
    loader::backend_name()
}

/// Why the last attempt to obtain a GPU library failed, for the report.
///
/// `None` while a library is loaded. The text is the loader's own - which files
/// it tried and what each of them said - because the reason code a pipeline
/// records cannot carry that detail.
pub fn last_failure() -> Option<String> {
    loader::last_failure()
}

/// The file the library in force was loaded from.
///
/// `None` while nothing is loaded. A registration by bytes answers with the
/// temporary image it was written to, which is the only place that file is named:
/// the name is a content hash, so a host can also compute it in advance with
/// [`image_path`] and find the images a previous run left behind.
pub fn library_path() -> Option<std::path::PathBuf> {
    ensure_installed();
    loader::library_path()
}

/// The temporary file an image of `bytes` is written to.
///
/// The answer only depends on the bytes, so registering the same image twice
/// lands on one file; `label` is sanitised into the name and only makes it
/// recognisable. See [`loader`]'s module docs for why the images stay.
pub fn image_path(bytes: &[u8], label: &str) -> std::path::PathBuf {
    loader::image_path(bytes, label)
}

// ── C ABI ─────────────────────────────────────────────────────────────────────

/// Whether a GPU library is loaded and answered the ABI version check.
///
/// Returns `Bool::TRUE` when a device can be created at all, `Bool::FALSE`
/// otherwise; the reasons are in [`last_failure`] and in the error slot
/// (`ERR_UNSUPPORTED`).
#[unsafe(no_mangle)]
pub extern "C" fn gpu_available() -> Bool {
    ffi_guard(Bool::FALSE, || {
        if available() {
            clear_error();
            Bool::TRUE
        } else {
            set_error(ERR_UNSUPPORTED, "gpu_available: no gpu library is loaded");
            Bool::FALSE
        }
    })
}

/// Register a GPU library the search order would miss.
///
/// `path` is UTF-8 path bytes and is **not** NUL terminated; `len` is their
/// length. The library is opened, verified (ABI version, then every symbol of the
/// contract) and made the preferred one. A registration that fails leaves a
/// library that is already loaded and working untouched, so this is safe to call
/// with a path a host is not sure about.
///
/// Returns `Bool::TRUE` on success, `Bool::FALSE` with the error slot set
/// otherwise: `ERR_NULL_POINTER` for a null path, `ERR_INVALID_ARGUMENT` for an
/// empty or non-UTF-8 one, `ERR_NOT_FOUND` for a path that is not a file, and
/// `ERR_UNSUPPORTED` for a file that cannot be loaded or is refused.
///
/// # Safety
///
/// `path` must be null or readable for `len` bytes.
#[unsafe(no_mangle)]
pub extern "C" fn gpu_register_library(path: *const u8, len: usize) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if path.is_null() {
            set_error(ERR_NULL_POINTER, "gpu_register_library: path is null");
            return Bool::FALSE;
        }
        if len == 0 {
            set_error(ERR_INVALID_ARGUMENT, "gpu_register_library: path is empty");
            return Bool::FALSE;
        }
        let bytes = unsafe { std::slice::from_raw_parts(path, len) };
        let Ok(text) = std::str::from_utf8(bytes) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "gpu_register_library: path is not valid utf-8",
            );
            return Bool::FALSE;
        };
        let candidate = std::path::Path::new(text);
        if !candidate.is_file() {
            set_error(
                ERR_NOT_FOUND,
                "gpu_register_library: the path is not a file",
            );
            return Bool::FALSE;
        }
        match loader::register_library(candidate) {
            Ok(()) => {
                // A host that registers a library intends to use it, so the seam
                // must be holding this module's factory from here on.
                ensure_installed();
                clear_error();
                Bool::TRUE
            }
            Err(message) => {
                set_error(ERR_UNSUPPORTED, &message);
                Bool::FALSE
            }
        }
    })
}

/// Register a GPU library from an image held in memory.
///
/// `bytes`/`len` is the image and `name`/`name_len` a UTF-8 name used only to make
/// the temporary file recognisable (it is sanitised, so it cannot steer the path).
/// The image is written to a uniquely named file under the system temporary
/// directory - a shared library can only be mapped from a file - and that file is
/// deliberately left in place, because it stays mapped for the rest of the
/// process. See [`loader::register_library_bytes`].
///
/// Returns `Bool::TRUE` on success, `Bool::FALSE` with the error slot set
/// otherwise, with the same codes as [`gpu_register_library`].
///
/// # Safety
///
/// `bytes` must be null or readable for `len` bytes; `name` must be null or
/// readable for `name_len` bytes.
#[unsafe(no_mangle)]
pub extern "C" fn gpu_register_library_bytes(
    bytes: *const u8,
    len: usize,
    name: *const u8,
    name_len: usize,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        if bytes.is_null() {
            set_error(
                ERR_NULL_POINTER,
                "gpu_register_library_bytes: image is null",
            );
            return Bool::FALSE;
        }
        if len == 0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "gpu_register_library_bytes: image is empty",
            );
            return Bool::FALSE;
        }
        // A missing name is allowed: the loader substitutes its own stem. A name
        // that is present but not text is not.
        let label = if name.is_null() || name_len == 0 {
            String::new()
        } else {
            let raw = unsafe { std::slice::from_raw_parts(name, name_len) };
            match std::str::from_utf8(raw) {
                Ok(text) => text.to_string(),
                Err(_) => {
                    set_error(
                        ERR_INVALID_ARGUMENT,
                        "gpu_register_library_bytes: name is not valid utf-8",
                    );
                    return Bool::FALSE;
                }
            }
        };
        let image = unsafe { std::slice::from_raw_parts(bytes, len) };
        match loader::register_library_bytes(image, &label) {
            Ok(()) => {
                ensure_installed();
                clear_error();
                Bool::TRUE
            }
            Err(message) => {
                set_error(ERR_UNSUPPORTED, &message);
                Bool::FALSE
            }
        }
    })
}

/// Copy the loaded library's own display name into `buf`.
///
/// The contract is the one every `*_copy_*` entry of this crate uses: the return
/// value is the number of bytes the caller needs **including** the terminating
/// NUL, a `capacity` of `0` only reports that length, and a short buffer is
/// truncated and still terminated. `0` with `ERR_UNSUPPORTED` means no GPU library
/// is loaded.
///
/// # Safety
///
/// `buf` must be null or writable for `capacity` bytes.
#[unsafe(no_mangle)]
pub extern "C" fn gpu_copy_backend_name(buf: *mut u8, capacity: u32) -> i32 {
    ffi_guard(0, || {
        let Some(name) = backend_name() else {
            set_error(
                ERR_UNSUPPORTED,
                "gpu_copy_backend_name: no gpu library is loaded",
            );
            return 0;
        };
        clear_error();
        copy_text(&name, buf, capacity) as i32
    })
}

/// Copy `value` as a NUL-terminated string into `buf`, returning the byte count
/// the caller needs including the terminating NUL.
///
/// A short buffer is truncated (and still terminated); a null buffer or a zero
/// capacity only reports the required size, which is how a host sizes its buffer
/// without a second entry point. This is the same contract as the pipeline-level
/// `*_copy_gpu_*` entries.
fn copy_text(value: &str, buf: *mut u8, capacity: u32) -> u32 {
    let bytes = value.as_bytes();
    let needed = bytes.len() as u32 + 1;
    if !buf.is_null() && capacity > 0 {
        let room = capacity as usize;
        let count = bytes.len().min(room - 1);
        // SAFETY: the contract of every entry using this helper is that `buf` is
        // writable for `capacity` bytes, and `count < room`.
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), buf, count);
            *buf.add(count) = 0;
        }
    }
    needed
}
