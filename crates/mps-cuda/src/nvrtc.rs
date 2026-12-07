//! NVRTC: the run-time CUDA C compiler, opened the same way as the driver.
//!
//! # Why NVRTC and not `nvcc`
//!
//! The kernels have to come from somewhere on a machine with no CUDA toolkit.
//! NVRTC is the piece of the CUDA toolkit that ships as a plain shared library
//! and turns a C string into PTX at run time, and the driver JIT-compiles that
//! PTX for the device. The C sources are embedded in the binary
//! ([`crate::kernels`]), so nothing is compiled by the Rust build and no `.cu`
//! file or build script exists.
//!
//! # Failure text
//!
//! A failed compile is always reported with `nvrtcGetProgramLog`, because that
//! log is the only place the reason (an unknown option, a syntax error, an
//! architecture newer than the library knows) is written.

use std::ffi::{CStr, CString, c_char, c_void};
use std::sync::Arc;

use libloading::Library;
use mps_gpu_abi as abi;

use crate::device::{Status, unavailable};
use crate::driver::{Context, Module, bind, open_library};

/// `nvrtcResult`: NVRTC's status code.
type NvrtcResult = i32;
/// The opaque program handle NVRTC hands out.
type NvrtcProgram = *mut c_void;

/// `NVRTC_SUCCESS`.
const NVRTC_SUCCESS: NvrtcResult = 0;

type NvrtcCreateProgramFn = unsafe extern "system" fn(
    *mut NvrtcProgram,
    *const c_char,
    *const c_char,
    i32,
    *const *const c_char,
    *const *const c_char,
) -> NvrtcResult;
type NvrtcCompileProgramFn =
    unsafe extern "system" fn(NvrtcProgram, i32, *const *const c_char) -> NvrtcResult;
type NvrtcGetPtxSizeFn = unsafe extern "system" fn(NvrtcProgram, *mut usize) -> NvrtcResult;
type NvrtcGetPtxFn = unsafe extern "system" fn(NvrtcProgram, *mut c_char) -> NvrtcResult;
type NvrtcGetProgramLogSizeFn = unsafe extern "system" fn(NvrtcProgram, *mut usize) -> NvrtcResult;
type NvrtcGetProgramLogFn = unsafe extern "system" fn(NvrtcProgram, *mut c_char) -> NvrtcResult;
type NvrtcDestroyProgramFn = unsafe extern "system" fn(*mut NvrtcProgram) -> NvrtcResult;
type NvrtcGetErrorStringFn = unsafe extern "system" fn(NvrtcResult) -> *const c_char;

/// The loaded NVRTC library plus the entry points this backend calls.
pub struct Nvrtc {
    /// Keeps the compiler's code loaded for as long as the pointers below exist.
    _library: Library,
    create: NvrtcCreateProgramFn,
    compile: NvrtcCompileProgramFn,
    ptx_size: NvrtcGetPtxSizeFn,
    ptx: NvrtcGetPtxFn,
    log_size: NvrtcGetProgramLogSizeFn,
    log: NvrtcGetProgramLogFn,
    destroy: NvrtcDestroyProgramFn,
    error_string: NvrtcGetErrorStringFn,
}

// The compiler is re-entrant for distinct programs and every pointer is
// immutable, so sharing it between stages is safe.
unsafe impl Send for Nvrtc {}
unsafe impl Sync for Nvrtc {}

impl Nvrtc {
    /// Open NVRTC, trying the versioned library names first.
    ///
    /// A missing compiler is [`abi::STATUS_BACKEND_UNAVAILABLE`] naming every
    /// name that was tried: without it no kernel can be built, so the backend
    /// cannot run at all.
    pub fn open() -> Result<Self, Status> {
        let library = open_library(nvrtc_names(), "the NVRTC compiler library").map_err(|text| {
            unavailable(format!(
                "{text}; NVRTC ships with the CUDA toolkit, so this machine cannot run the CUDA backend"
            ))
        })?;
        let missing =
            |symbol: &str| unavailable(format!("the NVRTC library has no `{symbol}` entry point"));
        let create = bind(&library, &[b"nvrtcCreateProgram\0"])
            .ok_or_else(|| missing("nvrtcCreateProgram"))?;
        let compile = bind(&library, &[b"nvrtcCompileProgram\0"])
            .ok_or_else(|| missing("nvrtcCompileProgram"))?;
        let ptx_size =
            bind(&library, &[b"nvrtcGetPTXSize\0"]).ok_or_else(|| missing("nvrtcGetPTXSize"))?;
        let ptx = bind(&library, &[b"nvrtcGetPTX\0"]).ok_or_else(|| missing("nvrtcGetPTX"))?;
        let log_size = bind(&library, &[b"nvrtcGetProgramLogSize\0"])
            .ok_or_else(|| missing("nvrtcGetProgramLogSize"))?;
        let log = bind(&library, &[b"nvrtcGetProgramLog\0"])
            .ok_or_else(|| missing("nvrtcGetProgramLog"))?;
        let destroy = bind(&library, &[b"nvrtcDestroyProgram\0"])
            .ok_or_else(|| missing("nvrtcDestroyProgram"))?;
        let error_string = bind(&library, &[b"nvrtcGetErrorString\0"])
            .ok_or_else(|| missing("nvrtcGetErrorString"))?;
        Ok(Self {
            _library: library,
            create,
            compile,
            ptx_size,
            ptx,
            log_size,
            log,
            destroy,
            error_string,
        })
    }

    /// Compile one translation unit with the given options and return its PTX.
    ///
    /// The PTX buffer keeps NVRTC's trailing `NUL`, so it can go straight into
    /// `cuModuleLoadDataEx`.
    pub fn compile(&self, source: &str, name: &str, options: &[String]) -> Result<Vec<u8>, String> {
        let source_c = CString::new(source)
            .map_err(|error| format!("the kernel source has an interior NUL: {error}"))?;
        let name_c = CString::new(name)
            .map_err(|error| format!("the program name has an interior NUL: {error}"))?;
        let mut program: NvrtcProgram = std::ptr::null_mut();
        let status = unsafe {
            (self.create)(
                &mut program,
                source_c.as_ptr(),
                name_c.as_ptr(),
                0,
                std::ptr::null(),
                std::ptr::null(),
            )
        };
        if status != NVRTC_SUCCESS {
            return Err(format!(
                "nvrtcCreateProgram failed: {}",
                self.error_text(status)
            ));
        }
        let result = self.compile_program(program, options);
        unsafe { (self.destroy)(&mut program) };
        result
    }

    /// Compile a created program and read its PTX back.
    fn compile_program(
        &self,
        program: NvrtcProgram,
        options: &[String],
    ) -> Result<Vec<u8>, String> {
        let owned: Vec<CString> = options
            .iter()
            .map(|option| CString::new(option.as_str()))
            .collect::<Result<_, _>>()
            .map_err(|error| format!("an NVRTC option has an interior NUL: {error}"))?;
        let raw: Vec<*const c_char> = owned.iter().map(|option| option.as_ptr()).collect();
        let status = unsafe { (self.compile)(program, raw.len() as i32, raw.as_ptr()) };
        let log = self.program_log(program);
        if status != NVRTC_SUCCESS {
            return Err(format!(
                "nvrtcCompileProgram failed: {}\n{log}",
                self.error_text(status)
            ));
        }
        let mut size: usize = 0;
        let status = unsafe { (self.ptx_size)(program, &mut size) };
        if status != NVRTC_SUCCESS || size == 0 {
            return Err(format!(
                "nvrtcGetPTXSize failed: {}\n{log}",
                self.error_text(status)
            ));
        }
        let mut ptx = vec![0u8; size];
        let status = unsafe { (self.ptx)(program, ptx.as_mut_ptr().cast::<c_char>()) };
        if status != NVRTC_SUCCESS {
            return Err(format!(
                "nvrtcGetPTX failed: {}\n{log}",
                self.error_text(status)
            ));
        }
        Ok(ptx)
    }

    /// The compiler log of one program, empty when NVRTC has nothing to say.
    fn program_log(&self, program: NvrtcProgram) -> String {
        let mut size: usize = 0;
        let status = unsafe { (self.log_size)(program, &mut size) };
        if status != NVRTC_SUCCESS || size == 0 {
            return String::new();
        }
        let mut text = vec![0u8; size];
        let status = unsafe { (self.log)(program, text.as_mut_ptr().cast::<c_char>()) };
        if status != NVRTC_SUCCESS {
            return String::new();
        }
        let end = text.iter().position(|b| *b == 0).unwrap_or(text.len());
        String::from_utf8_lossy(&text[..end]).trim_end().to_string()
    }

    /// NVRTC's own text for a result code.
    fn error_text(&self, code: NvrtcResult) -> String {
        let text = unsafe { (self.error_string)(code) };
        if text.is_null() {
            return format!("nvrtcResult {code}");
        }
        let text = unsafe { CStr::from_ptr(text) };
        format!("{} ({})", text.to_string_lossy(), code)
    }
}

/// The NVRTC library names to try on Windows: one file per CUDA release, then
/// the unversioned name a developer install may provide.
#[cfg(target_os = "windows")]
fn nvrtc_names() -> &'static [&'static str] {
    &[
        "nvrtc64_130_0.dll",
        "nvrtc64_120_0.dll",
        "nvrtc64_112_0.dll",
        "nvrtc64_111_0.dll",
        "nvrtc64_110_0.dll",
        "nvrtc64_102_0.dll",
        "nvrtc64_101_0.dll",
        "nvrtc64_100_0.dll",
        "nvrtc64_92.dll",
        "nvrtc64_91.dll",
        "nvrtc64_90.dll",
        "nvrtc64_80.dll",
        "nvrtc.dll",
    ]
}

/// The NVRTC library names to try elsewhere, most specific version first.
#[cfg(not(target_os = "windows"))]
fn nvrtc_names() -> &'static [&'static str] {
    &[
        "libnvrtc.so",
        "libnvrtc.so.13",
        "libnvrtc.so.12",
        "libnvrtc.so.11.2",
        "libnvrtc.so.11.1",
        "libnvrtc.so.11.0",
        "libnvrtc.so.10.2",
        "libnvrtc.so.10.1",
        "libnvrtc.so.10.0",
        "libnvrtc.so.9.2",
        "libnvrtc.so.9.1",
        "libnvrtc.so.9.0",
        "libnvrtc.so.8.0",
    ]
}

/// Build a CUDA C translation unit into a loaded module.
///
/// The first attempt uses the device's own compute capability, the second no
/// option at all, and a failure of both reports every NVRTC log: an architecture
/// string NVRTC does not know is the usual reason the first attempt fails.
pub fn build(
    context: &Arc<Context>,
    nvrtc: &Nvrtc,
    source: &str,
    name: &str,
) -> Result<Module, Status> {
    let mut attempts: Vec<Vec<String>> = Vec::new();
    if let Some((major, minor)) = context.compute_capability() {
        attempts.push(vec![format!("--gpu-architecture=compute{major}{minor}")]);
    }
    attempts.push(Vec::new());

    let mut failures = String::new();
    for options in attempts {
        let described = if options.is_empty() {
            "no options".to_string()
        } else {
            options.join(" ")
        };
        match nvrtc.compile(source, name, &options) {
            Ok(ptx) => {
                return Module::load(context, &ptx).map_err(|(status, message)| {
                    (
                        status,
                        format!("the {name} module could not be loaded ({described}): {message}"),
                    )
                });
            }
            Err(error) => {
                if !failures.is_empty() {
                    failures.push('\n');
                }
                failures.push_str(&format!("with {described}:\n{error}"));
            }
        }
    }
    Err((
        abi::STATUS_INIT_FAILED,
        format!("NVRTC could not compile the {name} kernels\n{failures}"),
    ))
}
