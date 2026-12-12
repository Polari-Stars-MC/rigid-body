//! The OpenCL loader: the shared library opened at run time, the entry points
//! resolved from it, and the device objects the stages allocate on it.
//!
//! # Nothing is linked
//!
//! This crate is built on machines that have no OpenCL SDK, no `CL/cl.h` and no
//! import library, so not one OpenCL symbol is linked and no build script or
//! `#[link]` attribute exists. The loader (`OpenCL.dll`, `libOpenCL.so.1`,
//! `OpenCL.framework`) is opened by name at run time and every entry point is
//! resolved with `libloading`; a machine without a loader still builds and loads
//! this library, it just answers [`abi::STATUS_BACKEND_UNAVAILABLE`] and says
//! which file is missing.
//!
//! # Why the binding is hand-written
//!
//! There is no OpenCL header to bind against and no bindgen in the build, so the
//! subset below is declared by hand: one type alias per call, `*mut c_void` for
//! every handle, `i32` for `cl_int`, `u32` for `cl_uint` and `u64` for the
//! 64-bit bitfields (`cl_device_type`, `cl_mem_flags`,
//! `cl_command_queue_properties`). That is the whole of the ABI this backend
//! touches, and every entry point is checked. The one exception to "nothing
//! optional is declared" is `clGetPlatformInfo`, which is only read to make the
//! "no usable device" message name the platform it rejected.
//!
//! # Ownership
//!
//! [`Device`] owns a context and one in-order queue; [`Buffer`], [`Program`] and
//! [`Kernel`] each hold an `Arc<Device>`, so an object can never outlive the
//! context it was created in, whatever order a stage's fields are dropped in.

use std::ffi::{CString, c_char, c_void};
use std::sync::Arc;

use libloading::Library;
use mps_gpu_abi as abi;

use crate::device::{Status, unavailable};

/// `cl_int`: the status code every OpenCL call answers.
pub type ClInt = i32;
/// `cl_platform_id`.
pub type ClPlatformId = *mut c_void;
/// `cl_device_id`.
pub type ClDeviceId = *mut c_void;
/// `cl_context`.
pub type ClContext = *mut c_void;
/// `cl_command_queue`.
pub type ClCommandQueue = *mut c_void;
/// `cl_mem`.
pub type ClMem = *mut c_void;
/// `cl_program`.
pub type ClProgram = *mut c_void;
/// `cl_kernel`.
pub type ClKernel = *mut c_void;

/// `CL_SUCCESS`.
pub const CL_SUCCESS: ClInt = 0;

/// `CL_DEVICE_NOT_FOUND`: what a platform with no visible device answers.
const CL_DEVICE_NOT_FOUND: ClInt = -1;

/// `CL_TRUE`.
const CL_TRUE: u32 = 1;

/// `CL_DEVICE_TYPE_ALL`.
pub const CL_DEVICE_TYPE_ALL: u64 = 0xFFFF_FFFF;
/// `CL_DEVICE_TYPE_CPU`.
pub const CL_DEVICE_TYPE_CPU: u64 = 1 << 1;
/// `CL_DEVICE_TYPE_GPU`.
pub const CL_DEVICE_TYPE_GPU: u64 = 1 << 2;
/// `CL_DEVICE_TYPE_ACCELERATOR`.
pub const CL_DEVICE_TYPE_ACCELERATOR: u64 = 1 << 3;
/// `CL_DEVICE_TYPE_CUSTOM`: the only device class the selection rule drops.
pub const CL_DEVICE_TYPE_CUSTOM: u64 = 1 << 4;

/// `CL_DEVICE_TYPE`.
const PARAM_DEVICE_TYPE: u32 = 0x1000;
/// `CL_DEVICE_MAX_WORK_GROUP_SIZE`.
const PARAM_DEVICE_MAX_WORK_GROUP_SIZE: u32 = 0x1004;
/// `CL_DEVICE_NAME`.
pub const PARAM_DEVICE_NAME: u32 = 0x102B;
/// `CL_DEVICE_VENDOR`.
const PARAM_DEVICE_VENDOR: u32 = 0x102C;
/// `CL_DRIVER_VERSION`.
const PARAM_DRIVER_VERSION: u32 = 0x102D;
/// `CL_PLATFORM_NAME`.
const PARAM_PLATFORM_NAME: u32 = 0x0902;
/// `CL_PROGRAM_BUILD_LOG`: the only place a failed build explains itself.
const PARAM_PROGRAM_BUILD_LOG: u32 = 0x1183;

/// `CL_MEM_READ_WRITE`.
const CL_MEM_READ_WRITE: u64 = 1 << 0;
/// `CL_CONTEXT_PLATFORM`, the one context property that matters here.
const CL_CONTEXT_PLATFORM: isize = 0x1084;

/// The OpenCL C build options every program is compiled with.
///
/// `-cl-std=CL1.2` pins the language revision, so a loader whose default is a
/// later one still compiles the same source. The fast-math family
/// (`-cl-fast-relaxed-math`, `-cl-mad-enable`, `-cl-unsafe-math-optimizations`)
/// is deliberately **not** set: those options let the compiler reassociate a sum
/// and contract `a * b + c` into an FMA, which is exactly what the host's
/// comparison against the CPU reference would then see as a difference.
const BUILD_OPTIONS: &str = "-cl-std=CL1.2";

// ── Entry point signatures ────────────────────────────────────────────────────
//
// Hand-written `extern "system"` signatures, one type alias per call, so the
// `libloading` lookup is typed at compile time instead of cast at every use.
// `extern "system"` is `__stdcall` on 32-bit Windows, which is what
// `CL_API_CALL` expands to there, and the C convention everywhere else.

type ClGetPlatformIDsFn = unsafe extern "system" fn(u32, *mut ClPlatformId, *mut u32) -> ClInt;
type ClGetPlatformInfoFn =
    unsafe extern "system" fn(ClPlatformId, u32, usize, *mut c_void, *mut usize) -> ClInt;
type ClGetDeviceIDsFn =
    unsafe extern "system" fn(ClPlatformId, u64, u32, *mut ClDeviceId, *mut u32) -> ClInt;
type ClGetDeviceInfoFn =
    unsafe extern "system" fn(ClDeviceId, u32, usize, *mut c_void, *mut usize) -> ClInt;
type ClCreateContextFn = unsafe extern "system" fn(
    *const isize,
    u32,
    *const ClDeviceId,
    *const c_void,
    *mut c_void,
    *mut ClInt,
) -> ClContext;
type ClReleaseContextFn = unsafe extern "system" fn(ClContext) -> ClInt;
type ClCreateCommandQueueFn =
    unsafe extern "system" fn(ClContext, ClDeviceId, u64, *mut ClInt) -> ClCommandQueue;
type ClReleaseCommandQueueFn = unsafe extern "system" fn(ClCommandQueue) -> ClInt;
type ClCreateBufferFn =
    unsafe extern "system" fn(ClContext, u64, usize, *mut c_void, *mut ClInt) -> ClMem;
type ClReleaseMemObjectFn = unsafe extern "system" fn(ClMem) -> ClInt;
type ClEnqueueWriteBufferFn = unsafe extern "system" fn(
    ClCommandQueue,
    ClMem,
    u32,
    usize,
    usize,
    *const c_void,
    u32,
    *const c_void,
    *mut c_void,
) -> ClInt;
type ClEnqueueReadBufferFn = unsafe extern "system" fn(
    ClCommandQueue,
    ClMem,
    u32,
    usize,
    usize,
    *mut c_void,
    u32,
    *const c_void,
    *mut c_void,
) -> ClInt;
type ClCreateProgramWithSourceFn = unsafe extern "system" fn(
    ClContext,
    u32,
    *const *const c_char,
    *const usize,
    *mut ClInt,
) -> ClProgram;
type ClBuildProgramFn = unsafe extern "system" fn(
    ClProgram,
    u32,
    *const ClDeviceId,
    *const c_char,
    *const c_void,
    *mut c_void,
) -> ClInt;
type ClGetProgramBuildInfoFn =
    unsafe extern "system" fn(ClProgram, ClDeviceId, u32, usize, *mut c_void, *mut usize) -> ClInt;
type ClReleaseProgramFn = unsafe extern "system" fn(ClProgram) -> ClInt;
type ClCreateKernelFn = unsafe extern "system" fn(ClProgram, *const c_char, *mut ClInt) -> ClKernel;
type ClSetKernelArgFn = unsafe extern "system" fn(ClKernel, u32, usize, *const c_void) -> ClInt;
type ClEnqueueNDRangeKernelFn = unsafe extern "system" fn(
    ClCommandQueue,
    ClKernel,
    u32,
    *const usize,
    *const usize,
    *const usize,
    u32,
    *const c_void,
    *mut c_void,
) -> ClInt;
type ClFinishFn = unsafe extern "system" fn(ClCommandQueue) -> ClInt;
type ClReleaseKernelFn = unsafe extern "system" fn(ClKernel) -> ClInt;

/// The loaded OpenCL loader plus every entry point this backend calls.
///
/// The `Library` is kept only to keep the code pages mapped: the function
/// pointers below point into it, so the library must outlive the `OpenCl`.
pub struct OpenCl {
    /// Keeps the loader's code loaded for as long as any pointer below is used.
    _library: Library,
    get_platform_ids: ClGetPlatformIDsFn,
    get_platform_info: ClGetPlatformInfoFn,
    get_device_ids: ClGetDeviceIDsFn,
    get_device_info: ClGetDeviceInfoFn,
    create_context: ClCreateContextFn,
    release_context: ClReleaseContextFn,
    create_command_queue: ClCreateCommandQueueFn,
    release_command_queue: ClReleaseCommandQueueFn,
    create_buffer: ClCreateBufferFn,
    release_mem_object: ClReleaseMemObjectFn,
    enqueue_write_buffer: ClEnqueueWriteBufferFn,
    enqueue_read_buffer: ClEnqueueReadBufferFn,
    create_program_with_source: ClCreateProgramWithSourceFn,
    build_program: ClBuildProgramFn,
    get_program_build_info: ClGetProgramBuildInfoFn,
    release_program: ClReleaseProgramFn,
    create_kernel: ClCreateKernelFn,
    set_kernel_arg: ClSetKernelArgFn,
    enqueue_nd_range_kernel: ClEnqueueNDRangeKernelFn,
    finish: ClFinishFn,
    release_kernel: ClReleaseKernelFn,
}

// A loaded loader is safe to share: every function pointer is immutable, the
// library keeps its own global state, and OpenCL objects are reference counted
// through the API itself. The host serialises its own calls to one device.
unsafe impl Send for OpenCl {}
unsafe impl Sync for OpenCl {}

impl OpenCl {
    /// Open the loader, resolve every entry point, and report which file is
    /// missing when it cannot.
    ///
    /// Every failure here is [`abi::STATUS_BACKEND_UNAVAILABLE`] with a message
    /// that names the file or the entry point, because on a machine without an
    /// OpenCL driver this is the expected answer, not an error to latch.
    pub fn open() -> Result<Self, Status> {
        let library =
            open_library(loader_names(), "the OpenCL loader library").map_err(|text| {
                unavailable(format!(
                    "{text}; the loader ships with the GPU driver, not with this engine"
                ))
            })?;
        let missing =
            |symbol: &str| unavailable(format!("the OpenCL loader has no `{symbol}` entry point"));
        let get_platform_ids =
            bind(&library, &[b"clGetPlatformIDs\0"]).ok_or_else(|| missing("clGetPlatformIDs"))?;
        let get_platform_info = bind(&library, &[b"clGetPlatformInfo\0"])
            .ok_or_else(|| missing("clGetPlatformInfo"))?;
        let get_device_ids =
            bind(&library, &[b"clGetDeviceIDs\0"]).ok_or_else(|| missing("clGetDeviceIDs"))?;
        let get_device_info =
            bind(&library, &[b"clGetDeviceInfo\0"]).ok_or_else(|| missing("clGetDeviceInfo"))?;
        let create_context =
            bind(&library, &[b"clCreateContext\0"]).ok_or_else(|| missing("clCreateContext"))?;
        let release_context =
            bind(&library, &[b"clReleaseContext\0"]).ok_or_else(|| missing("clReleaseContext"))?;
        let create_command_queue = bind(&library, &[b"clCreateCommandQueue\0"])
            .ok_or_else(|| missing("clCreateCommandQueue"))?;
        let release_command_queue = bind(&library, &[b"clReleaseCommandQueue\0"])
            .ok_or_else(|| missing("clReleaseCommandQueue"))?;
        let create_buffer =
            bind(&library, &[b"clCreateBuffer\0"]).ok_or_else(|| missing("clCreateBuffer"))?;
        let release_mem_object = bind(&library, &[b"clReleaseMemObject\0"])
            .ok_or_else(|| missing("clReleaseMemObject"))?;
        let enqueue_write_buffer = bind(&library, &[b"clEnqueueWriteBuffer\0"])
            .ok_or_else(|| missing("clEnqueueWriteBuffer"))?;
        let enqueue_read_buffer = bind(&library, &[b"clEnqueueReadBuffer\0"])
            .ok_or_else(|| missing("clEnqueueReadBuffer"))?;
        let create_program_with_source = bind(&library, &[b"clCreateProgramWithSource\0"])
            .ok_or_else(|| missing("clCreateProgramWithSource"))?;
        let build_program =
            bind(&library, &[b"clBuildProgram\0"]).ok_or_else(|| missing("clBuildProgram"))?;
        let get_program_build_info = bind(&library, &[b"clGetProgramBuildInfo\0"])
            .ok_or_else(|| missing("clGetProgramBuildInfo"))?;
        let release_program =
            bind(&library, &[b"clReleaseProgram\0"]).ok_or_else(|| missing("clReleaseProgram"))?;
        let create_kernel =
            bind(&library, &[b"clCreateKernel\0"]).ok_or_else(|| missing("clCreateKernel"))?;
        let set_kernel_arg =
            bind(&library, &[b"clSetKernelArg\0"]).ok_or_else(|| missing("clSetKernelArg"))?;
        let enqueue_nd_range_kernel = bind(&library, &[b"clEnqueueNDRangeKernel\0"])
            .ok_or_else(|| missing("clEnqueueNDRangeKernel"))?;
        let finish = bind(&library, &[b"clFinish\0"]).ok_or_else(|| missing("clFinish"))?;
        let release_kernel =
            bind(&library, &[b"clReleaseKernel\0"]).ok_or_else(|| missing("clReleaseKernel"))?;

        Ok(Self {
            _library: library,
            get_platform_ids,
            get_platform_info,
            get_device_ids,
            get_device_info,
            create_context,
            release_context,
            create_command_queue,
            release_command_queue,
            create_buffer,
            release_mem_object,
            enqueue_write_buffer,
            enqueue_read_buffer,
            create_program_with_source,
            build_program,
            get_program_build_info,
            release_program,
            create_kernel,
            set_kernel_arg,
            enqueue_nd_range_kernel,
            finish,
            release_kernel,
        })
    }

    /// The loader's own text for a result code: the number and the macro name.
    pub fn text(&self, code: ClInt) -> String {
        format!("{} ({code})", error_name(code))
    }

    /// Turn a result code into a status, with the loader's own text.
    ///
    /// The status comes from [`status_of`], not from one blanket code: a driver
    /// that could not allocate answers a budget, a bad argument answers an invalid
    /// argument, only a device that stopped existing answers a loss, and a code the
    /// table does not name answers a budget - the one class the host keeps the
    /// device for. See [`status_of`] for why the catch-all is not a loss.
    pub fn check(&self, code: ClInt, what: &str) -> Result<(), Status> {
        if code == CL_SUCCESS {
            return Ok(());
        }
        Err((
            status_of(code),
            format!("{what} failed: {}", self.text(code)),
        ))
    }

    /// Every platform the loader exposes.
    ///
    /// "The loader is installed but no driver registered with it" is the state
    /// of a machine that has the runtime file and no GPU driver, and it answers
    /// either an empty list or `CL_PLATFORM_NOT_FOUND_KHR`; both become
    /// [`abi::STATUS_BACKEND_UNAVAILABLE`] here.
    pub fn platforms(&self) -> Result<Vec<ClPlatformId>, Status> {
        let mut count: u32 = 0;
        let status = unsafe { (self.get_platform_ids)(0, std::ptr::null_mut(), &mut count) };
        if status != CL_SUCCESS {
            return Err(unavailable(format!(
                "no OpenCL platform is registered with the loader: {}",
                self.text(status)
            )));
        }
        if count == 0 {
            return Err(unavailable(
                "the OpenCL loader reports no platform; the loader alone is not a driver"
                    .to_string(),
            ));
        }
        let mut platforms: Vec<ClPlatformId> = vec![std::ptr::null_mut(); count as usize];
        let status = unsafe { (self.get_platform_ids)(count, platforms.as_mut_ptr(), &mut count) };
        if status != CL_SUCCESS {
            return Err(unavailable(format!(
                "clGetPlatformIDs failed: {}",
                self.text(status)
            )));
        }
        platforms.truncate(count as usize);
        platforms.retain(|platform| !platform.is_null());
        Ok(platforms)
    }

    /// Every device one platform exposes, of every type.
    ///
    /// `CL_DEVICE_NOT_FOUND` answers an empty list rather than an error: a
    /// platform with no visible device is one candidate less, not a failure.
    pub fn devices(&self, platform: ClPlatformId) -> Result<Vec<ClDeviceId>, Status> {
        let mut count: u32 = 0;
        let status = unsafe {
            (self.get_device_ids)(
                platform,
                CL_DEVICE_TYPE_ALL,
                0,
                std::ptr::null_mut(),
                &mut count,
            )
        };
        if status == CL_DEVICE_NOT_FOUND {
            return Ok(Vec::new());
        }
        if status != CL_SUCCESS {
            return Err(unavailable(format!(
                "clGetDeviceIDs failed: {}",
                self.text(status)
            )));
        }
        if count == 0 {
            return Ok(Vec::new());
        }
        let mut devices: Vec<ClDeviceId> = vec![std::ptr::null_mut(); count as usize];
        let status = unsafe {
            (self.get_device_ids)(
                platform,
                CL_DEVICE_TYPE_ALL,
                count,
                devices.as_mut_ptr(),
                &mut count,
            )
        };
        if status != CL_SUCCESS {
            return Err(unavailable(format!(
                "clGetDeviceIDs failed: {}",
                self.text(status)
            )));
        }
        devices.truncate(count as usize);
        devices.retain(|device| !device.is_null());
        Ok(devices)
    }

    /// The name of one platform, for a message that says which one was skipped.
    pub fn platform_name(&self, platform: ClPlatformId) -> String {
        self.platform_text(platform).unwrap_or_default()
    }

    /// One scalar device property, widened to `u64`.
    ///
    /// The loader is asked for the property's width first, because `cl_uint` is
    /// four bytes everywhere while `size_t` (which
    /// `CL_DEVICE_MAX_WORK_GROUP_SIZE` is) is four or eight. Keeping the width
    /// decision here means every caller compares one number.
    pub fn device_scalar(&self, device: ClDeviceId, name: u32, what: &str) -> Result<u64, Status> {
        let mut width: usize = 0;
        let status =
            unsafe { (self.get_device_info)(device, name, 0, std::ptr::null_mut(), &mut width) };
        if status != CL_SUCCESS {
            return Err(unavailable(format!(
                "clGetDeviceInfo({what}) failed: {}",
                self.text(status)
            )));
        }
        match width {
            4 => {
                let mut value: u32 = 0;
                let status = unsafe {
                    (self.get_device_info)(
                        device,
                        name,
                        width,
                        (&mut value as *mut u32).cast::<c_void>(),
                        std::ptr::null_mut(),
                    )
                };
                if status != CL_SUCCESS {
                    return Err(unavailable(format!(
                        "clGetDeviceInfo({what}) failed: {}",
                        self.text(status)
                    )));
                }
                Ok(u64::from(value))
            }
            8 => {
                let mut value: u64 = 0;
                let status = unsafe {
                    (self.get_device_info)(
                        device,
                        name,
                        width,
                        (&mut value as *mut u64).cast::<c_void>(),
                        std::ptr::null_mut(),
                    )
                };
                if status != CL_SUCCESS {
                    return Err(unavailable(format!(
                        "clGetDeviceInfo({what}) failed: {}",
                        self.text(status)
                    )));
                }
                Ok(value)
            }
            other => Err(unavailable(format!(
                "clGetDeviceInfo({what}) reports a {other}-byte property, expected 4 or 8"
            ))),
        }
    }

    /// A device's marketing name, vendor string or driver version.
    pub fn device_text(&self, device: ClDeviceId, name: u32, what: &str) -> Result<String, Status> {
        let mut size: usize = 0;
        let status =
            unsafe { (self.get_device_info)(device, name, 0, std::ptr::null_mut(), &mut size) };
        if status != CL_SUCCESS || size == 0 {
            return Err(unavailable(format!(
                "clGetDeviceInfo({what}) failed: {}",
                self.text(status)
            )));
        }
        let mut text = vec![0u8; size];
        let status = unsafe {
            (self.get_device_info)(
                device,
                name,
                size,
                text.as_mut_ptr().cast::<c_void>(),
                std::ptr::null_mut(),
            )
        };
        if status != CL_SUCCESS {
            return Err(unavailable(format!(
                "clGetDeviceInfo({what}) failed: {}",
                self.text(status)
            )));
        }
        let end = text
            .iter()
            .position(|byte| *byte == 0)
            .unwrap_or(text.len());
        Ok(String::from_utf8_lossy(&text[..end]).trim().to_string())
    }

    /// The device's name, for a message that names the device it rejected.
    pub fn device_name(&self, device: ClDeviceId) -> String {
        self.device_text(device, PARAM_DEVICE_NAME, "CL_DEVICE_NAME")
            .unwrap_or_default()
    }

    /// `CL_DEVICE_TYPE`'s bits.
    pub fn device_type(&self, device: ClDeviceId) -> Result<u64, Status> {
        self.device_scalar(device, PARAM_DEVICE_TYPE, "CL_DEVICE_TYPE")
    }

    /// `CL_DEVICE_MAX_WORK_GROUP_SIZE`, the work-item limit of one work-group.
    pub fn device_max_work_group(&self, device: ClDeviceId) -> Result<u64, Status> {
        self.device_scalar(
            device,
            PARAM_DEVICE_MAX_WORK_GROUP_SIZE,
            "CL_DEVICE_MAX_WORK_GROUP_SIZE",
        )
    }

    /// `CL_DEVICE_VENDOR`.
    pub fn device_vendor(&self, device: ClDeviceId) -> Result<String, Status> {
        self.device_text(device, PARAM_DEVICE_VENDOR, "CL_DEVICE_VENDOR")
    }

    /// `CL_DRIVER_VERSION`.
    pub fn driver_version(&self, device: ClDeviceId) -> Result<String, Status> {
        self.device_text(device, PARAM_DRIVER_VERSION, "CL_DRIVER_VERSION")
    }

    /// `CL_PLATFORM_NAME`.
    fn platform_text(&self, platform: ClPlatformId) -> Result<String, Status> {
        let mut size: usize = 0;
        let status = unsafe {
            (self.get_platform_info)(
                platform,
                PARAM_PLATFORM_NAME,
                0,
                std::ptr::null_mut(),
                &mut size,
            )
        };
        if status != CL_SUCCESS || size == 0 {
            return Err(unavailable(format!(
                "clGetPlatformInfo(CL_PLATFORM_NAME) failed: {}",
                self.text(status)
            )));
        }
        let mut text = vec![0u8; size];
        let status = unsafe {
            (self.get_platform_info)(
                platform,
                PARAM_PLATFORM_NAME,
                size,
                text.as_mut_ptr().cast::<c_void>(),
                std::ptr::null_mut(),
            )
        };
        if status != CL_SUCCESS {
            return Err(unavailable(format!(
                "clGetPlatformInfo(CL_PLATFORM_NAME) failed: {}",
                self.text(status)
            )));
        }
        let end = text
            .iter()
            .position(|byte| *byte == 0)
            .unwrap_or(text.len());
        Ok(String::from_utf8_lossy(&text[..end]).trim().to_string())
    }
}

/// A live context and queue on one device.
///
/// One in-order queue is what makes a stage a straight sequence: upload, three
/// kernels, `clFinish`, download. Every buffer, program and kernel holds an
/// `Arc<Device>`, so the context outlives all of them.
pub struct Device {
    api: Arc<OpenCl>,
    /// The device the context was created on; a build log is asked from it.
    device: ClDeviceId,
    context: ClContext,
    queue: ClCommandQueue,
    /// The work-group size the kernels are launched with, already capped by the
    /// device's own limit.
    workgroup: usize,
}

// An OpenCL context and queue may be used from any host thread; the API
// reference counts its objects and the host runs every step behind its own lock.
// The raw handles are immutable once created, so sharing them is safe.
unsafe impl Send for Device {}
unsafe impl Sync for Device {}

impl Device {
    /// Create the context and the in-order queue on one selected device.
    pub fn create(
        api: Arc<OpenCl>,
        platform: ClPlatformId,
        device: ClDeviceId,
        workgroup: u32,
    ) -> Result<Arc<Self>, Status> {
        // Naming the platform in the property list is what keeps a context on a
        // device of the platform that was selected, instead of the loader's
        // default one.
        let properties: [isize; 3] = [CL_CONTEXT_PLATFORM, platform as isize, 0];
        let mut status: ClInt = CL_SUCCESS;
        let context = unsafe {
            (api.create_context)(
                properties.as_ptr(),
                1,
                &device,
                std::ptr::null(),
                std::ptr::null_mut(),
                &mut status,
            )
        };
        if status != CL_SUCCESS || context.is_null() {
            return Err(unavailable(format!(
                "clCreateContext failed: {}",
                api.text(status)
            )));
        }
        let mut status: ClInt = CL_SUCCESS;
        let queue = unsafe { (api.create_command_queue)(context, device, 0, &mut status) };
        if status != CL_SUCCESS || queue.is_null() {
            unsafe { (api.release_context)(context) };
            return Err(unavailable(format!(
                "clCreateCommandQueue failed: {}",
                api.text(status)
            )));
        }
        Ok(Arc::new(Self {
            api,
            device,
            context,
            queue,
            workgroup: workgroup as usize,
        }))
    }

    /// The work-item count one work-group is launched with.
    pub fn workgroup(&self) -> usize {
        self.workgroup
    }

    /// Block until every queued kernel and transfer has finished.
    pub fn finish(&self) -> Result<(), Status> {
        let status = unsafe { (self.api.finish)(self.queue) };
        self.api.check(status, "clFinish")
    }

    /// Build and load one translation unit.
    ///
    /// The sources are embedded in the binary ([`crate::kernels`]), so nothing is
    /// compiled by the Rust build; the device compiles them the first time a
    /// stage is created. A failed build always carries the device's build log,
    /// which is the only place the reason is written.
    pub fn build(self: &Arc<Self>, source: &str, name: &str) -> Result<Program, Status> {
        let source_c = CString::new(source).map_err(|error| {
            (
                abi::STATUS_INTERNAL,
                format!("the {name} source has an interior NUL: {error}"),
            )
        })?;
        let strings = [source_c.as_ptr()];
        let lengths = [source_c.as_bytes().len()];
        let mut status: ClInt = CL_SUCCESS;
        let program = unsafe {
            (self.api.create_program_with_source)(
                self.context,
                1,
                strings.as_ptr(),
                lengths.as_ptr(),
                &mut status,
            )
        };
        if status != CL_SUCCESS || program.is_null() {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!(
                    "clCreateProgramWithSource failed for the {name} kernels: {}",
                    self.api.text(status)
                ),
            ));
        }
        let options = CString::new(BUILD_OPTIONS).map_err(|error| {
            (
                abi::STATUS_INTERNAL,
                format!("the build options are invalid: {error}"),
            )
        })?;
        let status = unsafe {
            (self.api.build_program)(
                program,
                1,
                &self.device,
                options.as_ptr(),
                std::ptr::null(),
                std::ptr::null_mut(),
            )
        };
        if status != CL_SUCCESS {
            let log = self.build_log(program);
            unsafe { (self.api.release_program)(program) };
            return Err((
                abi::STATUS_INIT_FAILED,
                format!(
                    "the {name} kernels did not build on `{}` with `{BUILD_OPTIONS}`: {}\n{log}",
                    self.api.device_name(self.device),
                    self.api.text(status)
                ),
            ));
        }
        Ok(Program {
            device: Arc::clone(self),
            raw: program,
        })
    }

    /// The device's build log for one program, empty when it has nothing to say.
    fn build_log(&self, program: ClProgram) -> String {
        let mut size: usize = 0;
        let status = unsafe {
            (self.api.get_program_build_info)(
                program,
                self.device,
                PARAM_PROGRAM_BUILD_LOG,
                0,
                std::ptr::null_mut(),
                &mut size,
            )
        };
        if status != CL_SUCCESS || size == 0 {
            return String::new();
        }
        let mut text = vec![0u8; size];
        let status = unsafe {
            (self.api.get_program_build_info)(
                program,
                self.device,
                PARAM_PROGRAM_BUILD_LOG,
                size,
                text.as_mut_ptr().cast::<c_void>(),
                std::ptr::null_mut(),
            )
        };
        if status != CL_SUCCESS {
            return String::new();
        }
        let end = text
            .iter()
            .position(|byte| *byte == 0)
            .unwrap_or(text.len());
        String::from_utf8_lossy(&text[..end]).trim_end().to_string()
    }

    /// Reserve `bytes` of device memory.
    ///
    /// An allocation is classified at the call rather than through
    /// [`OpenCl::check`]: whatever a `clCreateBuffer` refused for, the answer the
    /// host can act on is "not this many bytes" - [`abi::STATUS_BUDGET_EXCEEDED`] -
    /// because the device is alive and a smaller request can still fit. Reporting
    /// it as an initialisation failure (which is what this used to do) closed the
    /// device for the rest of the process on the first out-of-memory grow, and the
    /// "success but no handle" answer is now its own branch instead of sharing the
    /// allocation failure's.
    fn allocate(&self, bytes: u64) -> Result<ClMem, Status> {
        let mut status: ClInt = CL_SUCCESS;
        let memory = unsafe {
            (self.api.create_buffer)(
                self.context,
                CL_MEM_READ_WRITE,
                bytes as usize,
                std::ptr::null_mut(),
                &mut status,
            )
        };
        if status != CL_SUCCESS {
            return Err((
                abi::STATUS_BUDGET_EXCEEDED,
                format!(
                    "clCreateBuffer could not reserve {bytes} bytes: {}",
                    self.api.text(status)
                ),
            ));
        }
        if memory.is_null() {
            return Err((
                abi::STATUS_BUDGET_EXCEEDED,
                format!("clCreateBuffer returned no memory for {bytes} bytes"),
            ));
        }
        Ok(memory)
    }

    /// Return device memory to the loader.
    fn release(&self, memory: ClMem) {
        if memory.is_null() {
            return;
        }
        let _ = unsafe { (self.api.release_mem_object)(memory) };
    }
}

impl Drop for Device {
    fn drop(&mut self) {
        let _ = unsafe { (self.api.release_command_queue)(self.queue) };
        let _ = unsafe { (self.api.release_context)(self.context) };
    }
}

/// One device allocation that grows but never shrinks.
///
/// The policy is the one `mps-wgpu`'s `Buffer::ensure` and `mps-cuda`'s follow:
/// at least four bytes, rounded up to `next_power_of_two`, at least 64, and a
/// grown buffer replaces the old one (its contents are always re-uploaded or
/// fully rewritten by the kernel that reads it).
pub struct Buffer {
    device: Arc<Device>,
    raw: ClMem,
    capacity: u64,
}

// A memory object is owned by the context, not by a thread: the API allows it to
// be enqueued from any thread and the host serialises its own calls.
unsafe impl Send for Buffer {}
unsafe impl Sync for Buffer {}

impl Buffer {
    /// An empty buffer; the first [`Buffer::ensure`] allocates it.
    pub fn new(device: &Arc<Device>) -> Self {
        Self {
            device: Arc::clone(device),
            raw: std::ptr::null_mut(),
            capacity: 0,
        }
    }

    /// Grow to hold `bytes`, and report whether a new allocation was made.
    pub fn ensure(&mut self, bytes: u64) -> Result<bool, Status> {
        let wanted = bytes.max(4);
        if !self.raw.is_null() && wanted <= self.capacity {
            return Ok(false);
        }
        let grown = wanted.next_power_of_two().max(64);
        let fresh = self.device.allocate(grown)?;
        self.device.release(self.raw);
        self.raw = fresh;
        self.capacity = grown;
        Ok(true)
    }

    /// The handle a kernel argument or a transfer names.
    pub fn raw(&self) -> ClMem {
        self.raw
    }

    /// Copy host bytes into the front of the buffer, blocking until they arrive.
    ///
    /// A blocking write is what makes the upload ordered with respect to the
    /// kernels that follow on the queue, without a second synchronisation.
    pub fn upload(&self, data: &[u8]) -> Result<(), Status> {
        if data.is_empty() {
            return Ok(());
        }
        let status = unsafe {
            (self.device.api.enqueue_write_buffer)(
                self.device.queue,
                self.raw,
                CL_TRUE,
                0,
                data.len(),
                data.as_ptr().cast::<c_void>(),
                0,
                std::ptr::null(),
                std::ptr::null_mut(),
            )
        };
        self.device.api.check(status, "clEnqueueWriteBuffer")
    }

    /// Copy the whole buffer's contents into caller memory, blocking.
    ///
    /// # Safety
    ///
    /// `dst` must be valid for `bytes` writable bytes for the duration of the
    /// call, and `bytes` must not exceed what the buffer holds.
    pub unsafe fn download_into(&self, dst: *mut c_void, bytes: usize) -> Result<(), Status> {
        if bytes == 0 {
            return Ok(());
        }
        if dst.is_null() {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                "a required output buffer is null".into(),
            ));
        }
        let status = unsafe {
            (self.device.api.enqueue_read_buffer)(
                self.device.queue,
                self.raw,
                CL_TRUE,
                0,
                bytes,
                dst,
                0,
                std::ptr::null(),
                std::ptr::null_mut(),
            )
        };
        self.device.api.check(status, "clEnqueueReadBuffer")
    }
}

impl Drop for Buffer {
    fn drop(&mut self) {
        self.device.release(self.raw);
    }
}

/// A built program, held only to keep its kernels valid.
pub struct Program {
    device: Arc<Device>,
    raw: ClProgram,
}

// A program is an immutable, reference-counted API object once built.
unsafe impl Send for Program {}
unsafe impl Sync for Program {}

impl Program {
    /// Look one kernel up by the name it was declared with.
    pub fn kernel(&self, name: &str) -> Result<Kernel, Status> {
        let symbol = CString::new(name).map_err(|error| {
            (
                abi::STATUS_INTERNAL,
                format!("the kernel name `{name}` has an interior NUL: {error}"),
            )
        })?;
        let mut status: ClInt = CL_SUCCESS;
        let raw =
            unsafe { (self.device.api.create_kernel)(self.raw, symbol.as_ptr(), &mut status) };
        if status != CL_SUCCESS || raw.is_null() {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!(
                    "clCreateKernel(`{name}`) failed: {}",
                    self.device.api.text(status)
                ),
            ));
        }
        Ok(Kernel {
            device: Arc::clone(&self.device),
            raw,
        })
    }
}

impl Drop for Program {
    fn drop(&mut self) {
        if self.raw.is_null() {
            return;
        }
        let _ = unsafe { (self.device.api.release_program)(self.raw) };
    }
}

/// One kernel of a built program.
pub struct Kernel {
    device: Arc<Device>,
    raw: ClKernel,
}

// A kernel object is thread-safe in the API's own terms; the host serialises its
// calls, and the argument-setting below happens before the enqueue.
unsafe impl Send for Kernel {}
unsafe impl Sync for Kernel {}

impl Kernel {
    /// Set one scalar or by-value struct argument.
    ///
    /// OpenCL takes the argument as an address plus a size, so a `u32`, an `f32`
    /// and the fluid parameter block are all this one call.
    pub fn arg<T: Copy>(&self, index: u32, value: &T) -> Result<(), Status> {
        let status = unsafe {
            (self.device.api.set_kernel_arg)(
                self.raw,
                index,
                core::mem::size_of::<T>(),
                (value as *const T).cast::<c_void>(),
            )
        };
        self.device
            .api
            .check(status, &format!("clSetKernelArg({index})"))
    }

    /// Set one memory-object argument.
    pub fn memory(&self, index: u32, memory: ClMem) -> Result<(), Status> {
        let status = unsafe {
            (self.device.api.set_kernel_arg)(
                self.raw,
                index,
                core::mem::size_of::<ClMem>(),
                (&memory as *const ClMem).cast::<c_void>(),
            )
        };
        self.device
            .api
            .check(status, &format!("clSetKernelArg({index})"))
    }

    /// Launch one work-item per item, in work-groups of the ABI's size.
    ///
    /// A 1.2 loader requires the global size to be a multiple of the local size,
    /// so it is rounded up and the kernel's own bounds test drops the tail.
    pub fn launch(&self, items: u32) -> Result<(), Status> {
        let local = self.device.workgroup().max(1);
        let global = (items as usize).div_ceil(local) * local;
        let global_size = [global];
        let local_size = [local];
        let status = unsafe {
            (self.device.api.enqueue_nd_range_kernel)(
                self.device.queue,
                self.raw,
                1,
                std::ptr::null(),
                global_size.as_ptr(),
                local_size.as_ptr(),
                0,
                std::ptr::null(),
                std::ptr::null_mut(),
            )
        };
        self.device.api.check(status, "clEnqueueNDRangeKernel")
    }
}

impl Drop for Kernel {
    fn drop(&mut self) {
        if self.raw.is_null() {
            return;
        }
        let _ = unsafe { (self.device.api.release_kernel)(self.raw) };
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

// ── Library plumbing ──────────────────────────────────────────────────────────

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
/// The reported text is the platform's own (`LoadLibraryExW failed` on Windows),
/// which is short but at least says the file was not found rather than rejected.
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

/// The loader file names to try, most specific first.
///
/// Windows ships one `OpenCL.dll` in the system directory, installed by the GPU
/// driver. Linux distributions ship the loader as `libOpenCL.so.1` from the ICD
/// package, with the unversioned name only present when a `-dev` package is
/// installed. macOS keeps the framework in its system location.
#[cfg(target_os = "windows")]
fn loader_names() -> &'static [&'static str] {
    &["OpenCL.dll"]
}

/// The loader file names to try, most specific first.
#[cfg(target_os = "macos")]
fn loader_names() -> &'static [&'static str] {
    &["/System/Library/Frameworks/OpenCL.framework/OpenCL"]
}

/// The loader file names to try, most specific first.
#[cfg(not(any(target_os = "windows", target_os = "macos")))]
fn loader_names() -> &'static [&'static str] {
    &["libOpenCL.so.1", "libOpenCL.so"]
}

// ── Result classification ────────────────────────────────────────────────────
//
// The host latches a device unhealthy on a *loss* and keeps it on a budget, so
// what a driver failure is classified as is behaviour: a lost device must close,
// and anything else must not. OpenCL's codes are standardised - Khronos fixes the
// numeric values of `CL_*` for the 1.0-1.2 core set this crate binds, `-1` to
// `-72` - so, unlike the CANN backend, whose `aclError` table is not resolvable
// here, every code that matters can be classified by the code itself. The
// constants below therefore carry the values from that specification, not values
// read back from a driver.

/// `CL_DEVICE_NOT_AVAILABLE`.
const CL_DEVICE_NOT_AVAILABLE: ClInt = -2;
/// `CL_MEM_OBJECT_ALLOCATION_FAILURE`.
const CL_MEM_OBJECT_ALLOCATION_FAILURE: ClInt = -4;
/// `CL_OUT_OF_RESOURCES`.
const CL_OUT_OF_RESOURCES: ClInt = -5;
/// `CL_OUT_OF_HOST_MEMORY`.
const CL_OUT_OF_HOST_MEMORY: ClInt = -6;
/// `CL_INVALID_VALUE`: the first `CL_INVALID_*` of the core set.
const CL_INVALID_VALUE: ClInt = -30;
/// `CL_INVALID_DEVICE_PARTITION_COUNT`: the last `CL_INVALID_*` of the 1.2 set.
const CL_INVALID_DEVICE_PARTITION_COUNT: ClInt = -68;

/// The status every classified driver result code maps to.
///
/// The codes are the numeric values Khronos publishes for OpenCL 1.0-1.2
/// (`CL_DEVICE_NOT_FOUND` is `-1`, `CL_OUT_OF_RESOURCES` is `-5`, and so on), so
/// this table classifies the wire values a vendor driver returns rather than
/// numbers invented here.
///
/// * a device that is not there, or stopped being available, is a **loss**: the
///   only class the host turns into a one-way latch;
/// * a memory exhaustion is a **budget**: the device is alive, a smaller step
///   still runs, and it must not close the device for good;
/// * an invalid argument is the caller's mistake and is reported as such, so it
///   does not look like a device fault.
///
/// A code outside the table is answered by [`status_of`]'s catch-all.
pub const RESULT_STATUS: &[(ClInt, i32)] = &[
    (CL_DEVICE_NOT_FOUND, abi::STATUS_DEVICE_LOST),
    (CL_DEVICE_NOT_AVAILABLE, abi::STATUS_DEVICE_LOST),
    (
        CL_MEM_OBJECT_ALLOCATION_FAILURE,
        abi::STATUS_BUDGET_EXCEEDED,
    ),
    (CL_OUT_OF_RESOURCES, abi::STATUS_BUDGET_EXCEEDED),
    (CL_OUT_OF_HOST_MEMORY, abi::STATUS_BUDGET_EXCEEDED),
];

/// The status one driver result code means.
///
/// A pure function of the code - no loader, no device - so it can be reviewed on
/// its own. The ranges come from the Khronos OpenCL 1.0-1.2 specification:
/// `CL_SUCCESS` is `0`, the device codes are `-1`/`-2`, the memory codes are
/// `-4`..`-6`, and every `CL_INVALID_*` of the core set sits between `-30` and
/// `-68`.
///
/// # Mirror assertion
///
/// The table is pinned by `crates/mps-test/tests/opencl_contract.rs`, an
/// integration test that links this crate alone. Every backend exports the same
/// twelve `mps_gpu_*_v1` symbols, so `mps-test`'s lib target can link only one
/// backend `rlib` (`mps-cuda` holds that slot, POA s208). The integration target
/// is a binary of its own, so it can spend its slot on this crate: it asserts the
/// loss set (`-1`/`-2`), the memory budget set (`-4`/`-5`/`-6`), the whole
/// `CL_INVALID_*` range and the catch-all without an OpenCL installation. This
/// crate builds as `cdylib` + `rlib` for exactly that test.
///
/// # The catch-all
///
/// A code the table does not name answers [`abi::STATUS_BUDGET_EXCEEDED`] and
/// deliberately not a loss: only a code this crate has verified to mean "the
/// device is gone" may close the device for the rest of the process, and the
/// remaining codes (`CL_BUILD_PROGRAM_FAILURE`, a vendor extension, a newer
/// `CL_*`) say nothing about the device. The cost is stated rather than hidden: a
/// device that is genuinely gone and answers an unnamed code is retried on each
/// step - one refused call, one warning, a CPU step - instead of latching once.
/// That is the same trade `mps-cuda` and `mps-cann` make.
pub fn status_of(code: ClInt) -> i32 {
    if code == CL_SUCCESS {
        return abi::STATUS_OK;
    }
    if let Some((_, status)) = RESULT_STATUS
        .iter()
        .find(|(classified, _)| *classified == code)
    {
        return *status;
    }
    if (CL_INVALID_DEVICE_PARTITION_COUNT..=CL_INVALID_VALUE).contains(&code) {
        return abi::STATUS_INVALID_ARGUMENT;
    }
    abi::STATUS_BUDGET_EXCEEDED
}

/// The macro name of an OpenCL error code, so a status never arrives as a bare
/// number.
///
/// The list is the 1.0-1.2 core set; a code outside it (a vendor extension, or a
/// newer `CL_INVALID_*`) is reported as `an unknown OpenCL error` together with
/// its number, which is still enough to look up.
fn error_name(code: ClInt) -> &'static str {
    match code {
        0 => "CL_SUCCESS",
        -1 => "CL_DEVICE_NOT_FOUND",
        -2 => "CL_DEVICE_NOT_AVAILABLE",
        -3 => "CL_COMPILER_NOT_AVAILABLE",
        -4 => "CL_MEM_OBJECT_ALLOCATION_FAILURE",
        -5 => "CL_OUT_OF_RESOURCES",
        -6 => "CL_OUT_OF_HOST_MEMORY",
        -7 => "CL_PROFILING_INFO_NOT_AVAILABLE",
        -8 => "CL_MEM_COPY_OVERLAP",
        -9 => "CL_IMAGE_FORMAT_MISMATCH",
        -10 => "CL_IMAGE_FORMAT_NOT_SUPPORTED",
        -11 => "CL_BUILD_PROGRAM_FAILURE",
        -12 => "CL_MAP_FAILURE",
        -13 => "CL_MISALIGNED_SUB_BUFFER_OFFSET",
        -14 => "CL_EXEC_STATUS_ERROR_FOR_EVENTS_IN_WAIT_LIST",
        -15 => "CL_COMPILE_PROGRAM_FAILURE",
        -16 => "CL_LINKER_NOT_AVAILABLE",
        -17 => "CL_LINK_PROGRAM_FAILURE",
        -18 => "CL_DEVICE_PARTITION_FAILED",
        -19 => "CL_KERNEL_ARG_INFO_NOT_AVAILABLE",
        -30 => "CL_INVALID_VALUE",
        -31 => "CL_INVALID_DEVICE_TYPE",
        -32 => "CL_INVALID_PLATFORM",
        -33 => "CL_INVALID_DEVICE",
        -34 => "CL_INVALID_CONTEXT",
        -35 => "CL_INVALID_QUEUE_PROPERTIES",
        -36 => "CL_INVALID_COMMAND_QUEUE",
        -37 => "CL_INVALID_HOST_PTR",
        -38 => "CL_INVALID_MEM_OBJECT",
        -39 => "CL_INVALID_IMAGE_FORMAT_DESCRIPTOR",
        -40 => "CL_INVALID_IMAGE_SIZE",
        -41 => "CL_INVALID_SAMPLER",
        -42 => "CL_INVALID_BINARY",
        -43 => "CL_INVALID_BUILD_OPTIONS",
        -44 => "CL_INVALID_PROGRAM",
        -45 => "CL_INVALID_PROGRAM_EXECUTABLE",
        -46 => "CL_INVALID_KERNEL_NAME",
        -47 => "CL_INVALID_KERNEL_DEFINITION",
        -48 => "CL_INVALID_KERNEL",
        -49 => "CL_INVALID_ARG_INDEX",
        -50 => "CL_INVALID_ARG_VALUE",
        -51 => "CL_INVALID_ARG_SIZE",
        -52 => "CL_INVALID_KERNEL_ARGS",
        -53 => "CL_INVALID_WORK_DIMENSION",
        -54 => "CL_INVALID_WORK_GROUP_SIZE",
        -55 => "CL_INVALID_WORK_ITEM_SIZE",
        -56 => "CL_INVALID_GLOBAL_OFFSET",
        -57 => "CL_INVALID_EVENT_WAIT_LIST",
        -58 => "CL_INVALID_EVENT",
        -59 => "CL_INVALID_OPERATION",
        -60 => "CL_INVALID_GL_OBJECT",
        -61 => "CL_INVALID_BUFFER_SIZE",
        -62 => "CL_INVALID_MIP_LEVEL",
        -63 => "CL_INVALID_GLOBAL_WORK_SIZE",
        -64 => "CL_INVALID_PROPERTY",
        -65 => "CL_INVALID_IMAGE_DESCRIPTOR",
        -66 => "CL_INVALID_COMPILER_OPTIONS",
        -67 => "CL_INVALID_LINKER_OPTIONS",
        -68 => "CL_INVALID_DEVICE_PARTITION_COUNT",
        -1001 => "CL_PLATFORM_NOT_FOUND_KHR",
        _ => "an unknown OpenCL error",
    }
}
