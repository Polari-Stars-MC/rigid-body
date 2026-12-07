//! Device creation: the policy gate, the identity report, and the PTX build.
//!
//! This is the only place in the backend that decides *whether* to use CUDA.
//! Everything above it works on a [`Runtime`] and the buffers allocated from it,
//! so the order of the policy checks exists exactly once for the fluid, soft-body
//! and contact stages.
//!
//! # Order of the checks
//!
//! 1. [`abi::MODE_OFF`] answers [`abi::STATUS_DISABLED`] before a single driver
//!    call is made, exactly like the wgpu backend.
//! 2. A missing driver library, no device, or a missing NVRTC answers
//!    [`abi::STATUS_BACKEND_UNAVAILABLE`] with a message naming what is missing.
//!    This is the state of every machine without a CUDA install, so it is a
//!    normal answer rather than a failure to latch.
//! 3. The `f64` host precision gate answers [`abi::STATUS_PRECISION_MISMATCH`].
//!    It is applied after availability, the same way the wgpu backend applies it
//!    after adapter selection: "there is no device here" is the more useful
//!    answer than "the device is too narrow" when both are true.
//! 4. Only then is the device described and the fluid module built.

use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::driver::{Context, Driver};
use crate::nvrtc::{self, Nvrtc};

/// A stage's answer: a status code plus the text the host shows.
pub type Status = (i32, String);

/// The status a machine without a usable CUDA stack answers.
pub fn unavailable(message: String) -> Status {
    (abi::STATUS_BACKEND_UNAVAILABLE, message)
}

/// [`abi::MpsGpuInfoV1::backend`] for this backend.
///
/// The ABI's `GpuBackend` discriminants only name wgpu APIs (`0` Vulkan, `1`
/// Direct3D 12, `2` Metal, `3` OpenGL), so a CUDA device is reported as `4`:
/// "CUDA, not a wgpu backend". The host treats any value it does not know as
/// display text and never feeds it back to a wgpu entry point.
pub const BACKEND_CUDA: u32 = 4;

/// The vendor's PCI id; every device this backend runs on is an NVIDIA one.
pub const VENDOR_NVIDIA: u32 = 0x10DE;

/// `GpuPrecision::F32`, the only precision these kernels compute in.
const PRECISION_F32: u32 = 0;

/// `DeviceClass::Discrete`, which is what a CUDA device is.
const CLASS_DISCRETE: u32 = 0;

/// The vendor text this backend reports.
const VENDOR_NAME: &str = "NVIDIA";

/// A live CUDA device plus everything needed to build kernels for it.
pub struct Runtime {
    /// The driver and its entry points.
    context: Arc<Context>,
    /// The run-time compiler the stages build their modules with.
    nvrtc: Nvrtc,
    /// The description handed back to the host.
    info: abi::MpsGpuInfoV1,
}

impl Runtime {
    /// Open the device and describe it, applying the policy.
    pub fn probe(policy: &abi::MpsGpuPolicyV1) -> Result<Self, Status> {
        if policy.mode == abi::MODE_OFF {
            return Err((abi::STATUS_DISABLED, "the policy forbids the device".into()));
        }

        // Availability first: on a machine without CUDA this is the answer that
        // matters, whatever the host's precision is.
        let driver = Arc::new(Driver::open()?);
        let context = Context::open(driver)?;
        let nvrtc = Nvrtc::open()?;

        // The kernels compute in `f32`. A host whose `Real` is `f64` loses
        // precision on every upload and download, so it has to say it accepts it.
        if policy.host_real_bytes == 8 && policy.allow_f32_on_f64 == 0 {
            return Err((
                abi::STATUS_PRECISION_MISMATCH,
                "the device computes in f32 while the host uses f64; set allow_f32_on_f64".into(),
            ));
        }

        let info = describe(&context)?;
        Ok(Self {
            context,
            nvrtc,
            info,
        })
    }

    /// The device buffers are allocated on this context.
    pub fn context(&self) -> &Arc<Context> {
        &self.context
    }

    /// The description the probe filled in.
    pub fn info(&self) -> abi::MpsGpuInfoV1 {
        self.info
    }

    /// Compile one translation unit and load it, trying the device's own compute
    /// capability first and NVRTC's default second.
    pub fn build(&self, source: &str, name: &str) -> Result<crate::driver::Module, Status> {
        nvrtc::build(&self.context, &self.nvrtc, source, name)
    }
}

/// Fill the ABI description from the device and the driver.
fn describe(context: &Arc<Context>) -> Result<abi::MpsGpuInfoV1, Status> {
    let name = context.device_name()?;
    let (major, minor) = context.driver_version()?;
    let mut info = abi::MpsGpuInfoV1::default();
    abi::write_text(&mut info.name, &name);
    abi::write_text(&mut info.driver, &format!("CUDA {major}.{minor}"));
    abi::write_text(&mut info.vendor_name, VENDOR_NAME);
    info.backend = BACKEND_CUDA;
    info.class = CLASS_DISCRETE;
    info.vendor = VENDOR_NVIDIA;
    info.precision = PRECISION_F32;
    info.workgroup_size = abi::WORKGROUP_SIZE;
    Ok(info)
}
