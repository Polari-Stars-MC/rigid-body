//! Device selection: the policy gate, the identity report, and the program build.
//!
//! This is the only place in the backend that decides *whether* to use OpenCL and
//! *which* device. Everything above it works on a [`Runtime`] and the buffers
//! allocated from it, so the order of the policy checks exists exactly once for
//! the fluid, soft-body and contact stages.
//!
//! # Order of the checks
//!
//! 1. [`abi::MODE_OFF`] answers [`abi::STATUS_DISABLED`] before the loader is
//!    even opened, exactly like the wgpu and CUDA backends.
//! 2. A missing loader, no platform, or no device answers
//!    [`abi::STATUS_BACKEND_UNAVAILABLE`] with a message naming what is missing.
//!    That is the state of every machine without an OpenCL driver, so it is a
//!    normal answer rather than a failure to latch. A device whose work-group
//!    limit is below [`abi::WORKGROUP_SIZE`] is refused the same way, naming the
//!    limit, because the kernels cannot be launched on it.
//! 3. The `f64` host precision gate answers [`abi::STATUS_PRECISION_MISMATCH`].
//!    It is applied after availability, the same way the CUDA backend applies it:
//!    "there is no device here" is the more useful answer than "the device is too
//!    narrow" when both are true.
//! 4. Only then is the context created, the device described, and every program
//!    built: the fluid pair stage, the soft strain limiter and the rigid contact
//!    relaxation. Building all three here is what keeps `clBuildProgram` out of
//!    the first step that needs one; see [`crate::mps_gpu_probe_v1`].
//!
//! # Selection
//!
//! Platforms are enumerated in the order the loader registers them, devices in
//! the order the platform reports them, and the first device that survives the
//! filters is kept - so the choice is reproducible given the enumeration. A
//! device whose type is `CL_DEVICE_TYPE_CUSTOM` is skipped (a custom device only
//! accepts built-in kernels, so no program of ours can run on it), and a device
//! that cannot host a work-group of [`abi::WORKGROUP_SIZE`] work-items is skipped
//! and remembered, so that the message can name its limit when nothing is left.
//!
//! Among the survivors the classes are ranked GPU, then CPU, then accelerator,
//! then anything else: a Huawei Kirin or Maleoon device reports as a GPU, a
//! portable `pocl` or the ARM CPU driver reports as a CPU, and either can be the
//! only device on the machine.

use std::sync::Arc;

use mps_gpu_abi as abi;

use crate::driver::{
    self, CL_DEVICE_TYPE_ACCELERATOR, CL_DEVICE_TYPE_CPU, CL_DEVICE_TYPE_CUSTOM,
    CL_DEVICE_TYPE_GPU, ClDeviceId, ClPlatformId, OpenCl, Program,
};

/// A stage's answer: a status code plus the text the host shows.
pub type Status = (i32, String);

/// The status a machine without a usable OpenCL stack answers.
pub fn unavailable(message: String) -> Status {
    (abi::STATUS_BACKEND_UNAVAILABLE, message)
}

/// [`abi::MpsGpuInfoV1::backend`] for this backend.
pub const BACKEND_OPENCL: u32 = abi::API_OPENCL;

/// The vendor id OpenCL has no field for, so it is derived from the vendor text.
///
/// Huawei's PCI vendor id is `0x19E5`; a Kirin or Maleoon device reports its
/// vendor as `Huawei` or `Huawei Technologies Co., Ltd.`, so the string is what
/// the id is read from.
pub const VENDOR_HUAWEI: u32 = 0x19E5;

/// The class a real accelerator is reported as.
///
/// [`abi::DEVICE_CLASS_DISCRETE`] is the ABI's "an accelerator with its own
/// memory": a Huawei Kirin or Maleoon GPU, an FPGA, or any other
/// `CL_DEVICE_TYPE_ACCELERATOR` device. It says nothing about whether the device
/// is soldered next to the CPU; the five ABI classes have no closer value.
const CLASS_GPU: u32 = abi::DEVICE_CLASS_DISCRETE;

/// The class a `CL_DEVICE_TYPE_CPU` device is reported as.
///
/// The ABI has no `Cpu` class, and [`abi::DEVICE_CLASS_INTEGRATED`] would be a
/// false statement - an integrated GPU shares system memory, it does not execute
/// the kernel on the CPU. [`abi::DEVICE_CLASS_SOFTWARE`] is the one class whose
/// meaning is "the CPU does the work" (the wgpu backend reports
/// `wgpu::DeviceType::Cpu` the same way), so a portable `pocl` or the ARM CPU
/// driver answers that code.
const CLASS_CPU: u32 = abi::DEVICE_CLASS_SOFTWARE;

/// A live device plus everything needed to build kernels for it.
pub struct Runtime {
    /// The context, the queue and the loader entry points.
    device: Arc<driver::Device>,
    /// The description handed back to the host.
    info: abi::MpsGpuInfoV1,
}

impl Runtime {
    /// Open the device and describe it, applying the policy.
    pub fn probe(policy: &abi::MpsGpuPolicyV1) -> Result<Self, Status> {
        if policy.mode == abi::MODE_OFF {
            return Err((abi::STATUS_DISABLED, "the policy forbids the device".into()));
        }

        // Availability first: on a machine without an OpenCL driver this is the
        // answer that matters, whatever the host's precision is.
        let api = Arc::new(OpenCl::open()?);
        let selected = select(&api)?;

        // The kernels compute in `f32`. A host whose `Real` is `f64` loses
        // precision on every upload and download, so it has to say it accepts it.
        if policy.host_real_bytes == 8 && policy.allow_f32_on_f64 == 0 {
            return Err((
                abi::STATUS_PRECISION_MISMATCH,
                "the device computes in f32 while the host uses f64; set allow_f32_on_f64".into(),
            ));
        }

        let workgroup = selected.workgroup_size();
        let device = driver::Device::create(
            Arc::clone(&api),
            selected.platform,
            selected.device,
            workgroup,
        )?;
        let info = describe(&api, &selected)?;
        Ok(Self { device, info })
    }

    /// The device the buffers are allocated on.
    pub fn device(&self) -> &Arc<driver::Device> {
        &self.device
    }

    /// The description the probe filled in.
    pub fn info(&self) -> abi::MpsGpuInfoV1 {
        self.info
    }

    /// Build one translation unit for this device.
    pub fn build(&self, source: &str, name: &str) -> Result<Program, Status> {
        self.device.build(source, name)
    }
}

/// The device the selection rule picked, before a context exists on it.
struct Selected {
    /// The platform it belongs to.
    platform: ClPlatformId,
    /// The device itself.
    device: ClDeviceId,
    /// `CL_DEVICE_TYPE`'s bits, which decide the reported class.
    device_type: u64,
    /// `CL_DEVICE_MAX_WORK_GROUP_SIZE`.
    max_workgroup: u64,
}

impl Selected {
    /// The work-group size the kernels are launched with.
    ///
    /// The selection already refuses anything below [`abi::WORKGROUP_SIZE`], so
    /// the cap only guards a device whose limit is a strange value: it is never
    /// larger than what the device accepts.
    fn workgroup_size(&self) -> u32 {
        abi::WORKGROUP_SIZE.min(u32::try_from(self.max_workgroup).unwrap_or(u32::MAX))
    }

    /// The ABI class for this device: an accelerator is
    /// [`abi::DEVICE_CLASS_DISCRETE`], a CPU is [`abi::DEVICE_CLASS_SOFTWARE`].
    fn class(&self) -> u32 {
        if self.device_type & CL_DEVICE_TYPE_CPU != 0 {
            CLASS_CPU
        } else {
            CLASS_GPU
        }
    }
}

/// Enumerate every platform and device and keep the best one the rule allows.
fn select(api: &Arc<OpenCl>) -> Result<Selected, Status> {
    let platforms = api.platforms()?;
    let mut best: Option<(u32, Selected)> = None;
    let mut notes: Vec<String> = Vec::new();
    for platform in platforms {
        let platform_name = api.platform_name(platform);
        for device in api.devices(platform)? {
            let device_type = api.device_type(device)?;
            if device_type & CL_DEVICE_TYPE_CUSTOM != 0 {
                notes.push(format!(
                    "`{}` on `{platform_name}` is a CL_DEVICE_TYPE_CUSTOM device, which only runs built-in kernels",
                    api.device_name(device)
                ));
                continue;
            }
            let max_workgroup = api.device_max_work_group(device)?;
            if max_workgroup < u64::from(abi::WORKGROUP_SIZE) {
                notes.push(format!(
                    "`{}` on `{platform_name}` limits a work-group to {max_workgroup} work-items but the kernels are built for {}",
                    api.device_name(device),
                    abi::WORKGROUP_SIZE
                ));
                continue;
            }
            let rank = rank_of(device_type);
            // Ties keep the first device, which makes the choice reproducible
            // instead of dependent on a sort's stability guarantee.
            if let Some((current, _)) = &best
                && *current <= rank
            {
                continue;
            }
            best = Some((
                rank,
                Selected {
                    platform,
                    device,
                    device_type,
                    max_workgroup,
                },
            ));
        }
    }
    match best {
        Some((_, selected)) => Ok(selected),
        None if notes.is_empty() => Err(unavailable(
            "the OpenCL loader exposes no device at all: every platform enumerated zero devices"
                .to_string(),
        )),
        None => Err(unavailable(format!(
            "no OpenCL device can run this backend: {}",
            notes.join("; ")
        ))),
    }
}

/// The class preference: a GPU first, then a CPU, then an accelerator.
fn rank_of(device_type: u64) -> u32 {
    if device_type & CL_DEVICE_TYPE_GPU != 0 {
        0
    } else if device_type & CL_DEVICE_TYPE_CPU != 0 {
        1
    } else if device_type & CL_DEVICE_TYPE_ACCELERATOR != 0 {
        2
    } else {
        3
    }
}

/// Fill the ABI description from the device and the platform.
fn describe(api: &Arc<OpenCl>, selected: &Selected) -> Result<abi::MpsGpuInfoV1, Status> {
    let device = selected.device;
    let name = api.device_text(device, driver::PARAM_DEVICE_NAME, "CL_DEVICE_NAME")?;
    let vendor = api.device_vendor(device)?;
    let driver = api.driver_version(device)?;
    let mut info = abi::MpsGpuInfoV1::default();
    abi::write_text(&mut info.name, &name);
    abi::write_text(&mut info.driver, &driver);
    abi::write_text(&mut info.vendor_name, &vendor);
    info.backend = BACKEND_OPENCL;
    info.class = selected.class();
    info.vendor = if vendor_names_huawei(&vendor) {
        VENDOR_HUAWEI
    } else {
        0
    };
    // The kernels are built for `f32`, and the ABI names that code once.
    info.precision = abi::PRECISION_F32;
    info.workgroup_size = selected.workgroup_size();
    Ok(info)
}

/// Whether a `CL_DEVICE_VENDOR` string names Huawei.
///
/// The match ignores case and surrounding text, because the string is free-form:
/// `Huawei`, `HUAWEI Technologies Co., Ltd.` and `Huawei Technologies Co., Ltd.`
/// all appear in the field.
fn vendor_names_huawei(vendor: &str) -> bool {
    vendor.to_lowercase().contains("huawei")
}
