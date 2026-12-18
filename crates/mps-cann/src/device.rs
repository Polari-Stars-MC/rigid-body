//! Device creation: the policy gate, the identity report, and the proof that a
//! kernel binary exists for every entry point.
//!
//! This is the only place in the backend that decides *whether* to use the Ascend
//! NPU. Everything above it works on a [`Runtime`] and the buffers allocated from
//! it, so the order of the policy checks exists exactly once for the fluid and
//! soft-body stages.
//!
//! # Order of the checks
//!
//! 1. [`abi::MODE_OFF`] answers [`abi::STATUS_DISABLED`] before a single runtime
//!    call is made, exactly like the Vulkan backend.
//! 2. A missing CANN library, a missing entry point, no device, or a context the
//!    runtime refuses answers [`abi::STATUS_BACKEND_UNAVAILABLE`] with a message
//!    naming what is missing. This is the state of every machine without CANN, so
//!    it is a normal answer rather than a failure to latch.
//! 3. No kernel binary - neither under `MPS_CANN_KERNEL` nor compiled in by
//!    `build.rs` - answers [`abi::STATUS_BACKEND_UNAVAILABLE`] with the one text
//!    that says how to fix it. It is checked before the device is described for
//!    the same reason availability is: a backend that can launch nothing is
//!    absent, not narrow.
//! 4. Only then is the device described and the fluid stage loaded.
//!
//! # Precision
//!
//! Version 2 of the contract has no `f32` path and no precision gate: an Ascend
//! NPU computes in fp16/fp32, so this backend emulates the host's `f64` in three
//! `f32` limbs ([`mps_emu64`]) and reports [`abi::PRECISION_F64`]. A device that
//! cannot do that is not this backend's device. The policy words that used to
//! gate a precision downgrade - `host_real_bytes` and `allow_f32_on_f64` - are
//! reserved in version 2 and are ignored here.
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
/// ABI field stays at "unknown" exactly like the Vulkan backend's.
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
        // matters, whatever the rest of the policy says.
        let acl = Arc::new(Acl::open()?);
        let context = Context::open(acl)?;

        // No kernel binary means no kernel, and there is no compiler to fall back
        // on: the backend cannot run, so the probe is refused here.
        binary::check_available()?;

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
/// backend has nothing to say". The `driver` field always carries the precision
/// statement, because that is the one fact a user cannot read off the version.
fn describe(context: &Arc<Context>) -> abi::MpsGpuInfoV1 {
    let mut info = abi::MpsGpuInfoV1::default();
    if let Some(name) = context.soc_name() {
        abi::write_text(&mut info.name, &name);
    }
    abi::write_text(&mut info.driver, &driver_text(context));
    abi::write_text(&mut info.vendor_name, VENDOR_NAME);
    info.backend = abi::API_CANN;
    info.class = CLASS_NPU;
    info.vendor = VENDOR_UNKNOWN;
    // The device has no f64; three f32 limbs emulate it, which is what the
    // version-2 contract calls `f64`.
    info.precision = abi::PRECISION_F64;
    info.workgroup_size = abi::WORKGROUP_SIZE;
    info
}

/// The text the `driver` field carries: the CANN version and the precision.
///
/// The suffix is always present, including on a release that cannot report a
/// version, because "the device computes in f64" is true only under the limb
/// emulation and a report that omitted it would be misleading.
fn driver_text(context: &Arc<Context>) -> String {
    match context.version() {
        Some((major, minor)) => format!("CANN {major}.{minor} (f64 emulated by 3x f32)"),
        None => "CANN (unknown version) (f64 emulated by 3x f32)".to_string(),
    }
}
