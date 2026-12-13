//! Device creation: the policy gate, the identity report, and the proof that a
//! kernel binary exists for every entry point.
//!
//! This is the only place in the backend that decides *whether* to use the Ascend
//! NPU. Everything above it works on a [`Runtime`] and the buffers allocated from
//! it, so the order of the policy checks exists exactly once for the fluid,
//! soft-body and contact stages.
//!
//! # Order of the checks
//!
//! 1. [`abi::MODE_OFF`] answers [`abi::STATUS_DISABLED`] before a single runtime
//!    call is made, exactly like the wgpu and CUDA backends.
//! 2. A missing CANN library, a missing entry point, no device, or a context the
//!    runtime refuses answers [`abi::STATUS_BACKEND_UNAVAILABLE`] with a message
//!    naming what is missing. This is the state of every machine without CANN, so
//!    it is a normal answer rather than a failure to latch.
//! 3. No kernel binary - neither under `MPS_CANN_KERNEL` nor compiled in by
//!    `build.rs` - answers [`abi::STATUS_BACKEND_UNAVAILABLE`] with the one text
//!    that says how to fix it. It is checked before the precision gate for the
//!    same reason availability is: a backend that can launch nothing is absent,
//!    not narrow.
//! 4. The `f64` host precision gate answers [`abi::STATUS_PRECISION_MISMATCH`].
//!    Ascend computes in fp16/fp32 and has no fp64, so a host whose `Real` is
//!    `f64` loses precision on every upload and download and has to say it
//!    accepts that.
//! 5. Only then is the device described and the fluid stage loaded.
//!
//! # Why the kernel check is here and not in the stage
//!
//! There is no run-time compiler on Ascend: a kernel is an object the CANN
//! toolchain produced ahead of time and AscendCL loads at run time. A machine
//! without those objects cannot run *any* stage, and finding that out at probe
//! time is what lets the dispatcher fall through to the next backend instead of
//! failing on the first step.

use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::acl::{Acl, Context};
use crate::binary;

/// A stage's answer: a status code plus the text the host shows.
pub type Status = (i32, String);

/// The status a machine without a usable CANN stack answers.
pub fn unavailable(message: String) -> Status {
    (abi::STATUS_BACKEND_UNAVAILABLE, message)
}

/// The vendor's PCI id. Huawei's is `0x19E5`, but an Ascend NPU is not reached
/// over PCI id discovery here and the policy has nothing to match against, so the
/// ABI field stays at "unknown" exactly like the wgpu backend's.
const VENDOR_UNKNOWN: u32 = 0;

/// The vendor text this backend reports.
const VENDOR_NAME: &str = "Huawei";

/// The adapter class this backend reports for an Ascend NPU.
///
/// The engine's [`abi::MpsGpuInfoV1::class`] vocabulary has no NPU class, and
/// adding one here would put a code into the contract that the host's
/// `DeviceClass` cannot represent (it would answer "unknown adapter"). An
/// Ascend chip is the same *kind* of thing a discrete GPU is - an accelerator
/// with its own HBM, neither sharing system memory nor emulating the API on the
/// CPU - so [`abi::DEVICE_CLASS_DISCRETE`] is the closest honest answer. The
/// report never claims the device is a GPU: [`abi::API_CANN`] names the stack.
const CLASS_NPU: u32 = abi::DEVICE_CLASS_DISCRETE;

/// A live Ascend device plus everything needed to load kernels for it.
pub struct Runtime {
    /// The device, its context and the stream every stage queues onto.
    context: Arc<Context>,
    /// The description handed back to the host.
    info: abi::MpsGpuInfoV1,
}

impl Runtime {
    /// Open the device and describe it, applying the policy.
    pub fn probe(policy: &abi::MpsGpuPolicyV1) -> Result<Self, Status> {
        if policy.mode == abi::MODE_OFF {
            return Err((abi::STATUS_DISABLED, "the policy forbids the device".into()));
        }

        // Availability first: on a machine without CANN this is the answer that
        // matters, whatever the host's precision is.
        let acl = Arc::new(Acl::open()?);
        let context = Context::open(acl)?;

        // No kernel binary means no kernel, and there is no compiler to fall back
        // on: the backend cannot run, so the probe is refused here.
        binary::check_available()?;

        if policy.host_real_bytes == 8 && policy.allow_f32_on_f64 == 0 {
            return Err((
                abi::STATUS_PRECISION_MISMATCH,
                "the device computes in fp16/fp32 while the host uses f64; set allow_f32_on_f64"
                    .into(),
            ));
        }

        let info = describe(&context);
        Ok(Self { context, info })
    }

    /// The device buffers are allocated on this context.
    pub fn context(&self) -> &Arc<Context> {
        &self.context
    }

    /// The description the probe filled in.
    pub fn info(&self) -> abi::MpsGpuInfoV1 {
        self.info
    }
}

/// Fill the ABI description from the SoC and the runtime.
///
/// Every field is optional on a real machine: `aclrtGetSocName` answers `NULL` on
/// a release that cannot name its own chip, and a toolkit without
/// `aclGetCannVersion` leaves nothing to report, which the ABI treats as "this
/// backend has nothing to say".
fn describe(context: &Arc<Context>) -> abi::MpsGpuInfoV1 {
    let mut info = abi::MpsGpuInfoV1::default();
    if let Some(name) = context.soc_name() {
        abi::write_text(&mut info.name, &name);
    }
    if let Some((major, minor)) = context.version() {
        abi::write_text(&mut info.driver, &format!("CANN {major}.{minor}"));
    }
    abi::write_text(&mut info.vendor_name, VENDOR_NAME);
    info.backend = abi::API_CANN;
    info.class = CLASS_NPU;
    info.vendor = VENDOR_UNKNOWN;
    // The kernels are built for `f32`, and the ABI names that code once.
    info.precision = abi::PRECISION_F32;
    info.workgroup_size = abi::WORKGROUP_SIZE;
    info
}
