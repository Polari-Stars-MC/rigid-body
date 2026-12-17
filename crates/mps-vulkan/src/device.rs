//! The Vulkan context and the helpers every stage shares.
//!
//! # Position in the stack
//!
//! This is the only device backend the engine ships. The host opens the
//! dispatcher `mps-gpu`, the dispatcher opens this library, and every stage call
//! is forwarded here. The contract is `mps-gpu-abi` version 2: `f64` arrays and
//! an `f64` parameter block, so the device computes in the same width as the CPU
//! reference in `mps-core` and nothing is rounded on the way in or out.
//!
//! # Why every buffer is host visible
//!
//! A step is synchronous: it uploads, dispatches, waits on the fence and reads
//! back before it returns. A device-local allocation plus a staging copy would
//! add a second buffer, a second copy and a second set of barriers for no gain,
//! so every buffer here is `HOST_VISIBLE | HOST_COHERENT` and permanently
//! mapped. An upload is a `memcpy` into the mapping, a read-back is a `memcpy`
//! out of it, and the fence the step waits on is the memory dependency that
//! makes the device writes visible to the host before it reads.
//!
//! # Selection policy
//!
//! 1. `MODE_OFF` is refused before a driver is touched.
//! 2. Adapters the policy forbids are dropped (software and virtual adapters
//!    unless the policy allows them).
//! 3. The rest are ranked: discrete first when the policy prefers it; ties keep
//!    the enumeration order, so the choice is reproducible.
//! 4. An adapter must expose `shaderFloat64` and a compute queue family. The
//!    first missing capability is a precision refusal (the version-2 contract
//!    has no `f32` fallback), the second is an initialisation failure.
//!
//! # Panics and errors
//!
//! Nothing here panics: every Vulkan call and every shader compile is a
//! `Result` that carries an ABI status plus the text the host prints through
//! `mps_gpu_last_error_v1`.

use std::ffi::CStr;

use ash::vk;
use mps_gpu_abi as abi;

use crate::kernels;

/// A failure as the ABI reports it: the status code and the text for
/// `mps_gpu_last_error_v1`.
pub type Status = (i32, String);

/// The usage a storage buffer of this backend is created with.
pub const STORAGE: vk::BufferUsageFlags = vk::BufferUsageFlags::STORAGE_BUFFER;

/// The usage of the one uniform buffer a pass reads.
pub const UNIFORM: vk::BufferUsageFlags = vk::BufferUsageFlags::UNIFORM_BUFFER;

/// The descriptor pool capacity of one device.
///
/// A fluid step owns three sets (1 uniform + 6, 5 and 7 storage buffers) and the
/// soft stage owns one (1 uniform + 8 storage buffers), so eight sets and the
/// descriptor counts below cover both stages with room to spare.
const MAX_SETS: u32 = 8;
const MAX_UNIFORMS: u32 = 16;
const MAX_STORAGE: u32 = 64;

/// One Vulkan device plus the objects every step of every stage uses.
///
/// The context is the only owner of the driver objects; the two stages own the
/// buffers and pipelines built from it and are declared before it in
/// `crate::Device`, so they are destroyed first. `Context::drop` then destroys
/// what is left in creation order's reverse: pools and fence, the device and
/// finally the instance.
pub struct Context {
    /// The loader. Kept alive for as long as the instance and device exist,
    /// because every function pointer in `device` points into it. Never read
    /// directly, hence the underscore.
    _entry: ash::Entry,
    instance: ash::Instance,
    device: ash::Device,
    queue: vk::Queue,
    /// The physical device's memory types, queried once at probe time.
    memory: vk::PhysicalDeviceMemoryProperties,
    command_pool: vk::CommandPool,
    command_buffer: vk::CommandBuffer,
    fence: vk::Fence,
    descriptor_pool: vk::DescriptorPool,
}

impl Drop for Context {
    fn drop(&mut self) {
        // SAFETY: this context owns every handle it destroys. The stages that
        // used them are dropped before the context (see `crate::Device`), and
        // every step waited for this fence, so no submission references a
        // buffer that is already gone. Children are destroyed before parents.
        unsafe {
            let _ = self.device.device_wait_idle();
            self.device
                .destroy_descriptor_pool(self.descriptor_pool, None);
            self.device.destroy_fence(self.fence, None);
            self.device.destroy_command_pool(self.command_pool, None);
            self.device.destroy_device(None);
            self.instance.destroy_instance(None);
        }
    }
}

impl Context {
    /// A clone of the device function table.
    ///
    /// A `run` closure cannot borrow the context it is recorded on, so it takes
    /// its own copy of the (cheap, pointer-sized entries) function table.
    pub fn functions(&self) -> ash::Device {
        self.device.clone()
    }

    /// Point one descriptor of `set` at a whole buffer.
    ///
    /// The descriptors are rewritten on every step rather than only when a
    /// buffer is reallocated: a buffer handle is not stable across growth, and
    /// one `vkUpdateDescriptorSets` per binding is cheaper than tracking which
    /// set still points at the old handle.
    pub fn bind(
        &self,
        set: vk::DescriptorSet,
        binding: u32,
        kind: vk::DescriptorType,
        buffer: &Buffer,
    ) {
        let info = vk::DescriptorBufferInfo {
            buffer: buffer.raw,
            offset: 0,
            range: vk::WHOLE_SIZE,
        };
        let write = vk::WriteDescriptorSet {
            dst_set: set,
            dst_binding: binding,
            descriptor_count: 1,
            descriptor_type: kind,
            p_buffer_info: &info,
            ..Default::default()
        };
        // SAFETY: `write` names one live descriptor set of this context and one
        // live buffer, and `info` outlives the call.
        unsafe { self.device.update_descriptor_sets(&[write], &[]) };
    }

    /// Record one command buffer and run it to completion.
    ///
    /// This is the whole of the synchronisation policy: reset the fence and the
    /// command buffer, record, submit to the one queue and block on the fence.
    /// The ABI step is synchronous, so there is nothing to pipeline and no
    /// outstanding work to track.
    ///
    /// If `record` reports an error the command buffer stays in the recording
    /// state and is reset by the next call; nothing is submitted.
    pub fn run<F>(&mut self, record: F) -> Result<(), Status>
    where
        F: FnOnce(vk::CommandBuffer) -> Result<(), Status>,
    {
        // SAFETY: the fence and the command buffer are this context's own and
        // are not in use: the previous call waited on the same fence, and a
        // reset of an unsignaled fence is a no-op.
        unsafe {
            self.device
                .reset_fences(&[self.fence])
                .map_err(|error| device_lost("vkResetFences", error))?;
            self.device
                .reset_command_buffer(self.command_buffer, vk::CommandBufferResetFlags::empty())
                .map_err(|error| device_lost("vkResetCommandBuffer", error))?;
            let begin = vk::CommandBufferBeginInfo {
                flags: vk::CommandBufferUsageFlags::ONE_TIME_SUBMIT,
                ..Default::default()
            };
            self.device
                .begin_command_buffer(self.command_buffer, &begin)
                .map_err(|error| device_lost("vkBeginCommandBuffer", error))?;
        }

        record(self.command_buffer)?;

        // SAFETY: the command buffer is recording and contains only commands
        // recorded on this device; the submission waits on the fence before the
        // step returns, so the caller's mapped memory is stable afterwards.
        unsafe {
            self.device
                .end_command_buffer(self.command_buffer)
                .map_err(|error| device_lost("vkEndCommandBuffer", error))?;
            let buffers = [self.command_buffer];
            let submit = vk::SubmitInfo {
                command_buffer_count: 1,
                p_command_buffers: buffers.as_ptr(),
                ..Default::default()
            };
            self.device
                .queue_submit(self.queue, &[submit], self.fence)
                .map_err(|error| device_lost("vkQueueSubmit", error))?;
            self.device
                .wait_for_fences(&[self.fence], true, u64::MAX)
                .map_err(|error| device_lost("vkWaitForFences", error))?;
        }
        Ok(())
    }
}

/// Map a Vulkan failure onto the ABI status a lost or broken device reports.
fn device_lost(operation: &str, error: vk::Result) -> Status {
    (
        abi::STATUS_DEVICE_LOST,
        format!("{operation} failed: {error:?}"),
    )
}

/// Open the Vulkan device the policy selects and describe it.
///
/// A `MODE_OFF` policy is answered before the loader is even opened, which is
/// the whole point of the checklist in [`abi::MpsGpuPolicyV1::mode`]: a process
/// that configured the device off must not touch a driver.
pub fn probe(policy: &abi::MpsGpuPolicyV1) -> Result<(Context, abi::MpsGpuInfoV1), Status> {
    if policy.mode == abi::MODE_OFF {
        return Err((
            abi::STATUS_DISABLED,
            "the policy forbids the device (mode off)".into(),
        ));
    }

    // SAFETY: opening the platform loader is inherent to using Vulkan; a host
    // without the loader is a normal condition and is reported as a status.
    let entry = match unsafe { ash::Entry::load() } {
        Ok(entry) => entry,
        Err(error) => {
            return Err((
                abi::STATUS_BACKEND_UNAVAILABLE,
                format!("the Vulkan loader could not be loaded: {error}"),
            ));
        }
    };

    let instance = open_instance(&entry)?;
    // From here on a failure must destroy whatever was created. `Partial` owns
    // that list and tears it down in reverse creation order unless the probe
    // succeeds and hands the handles to a `Context`.
    let mut partial = Partial::new(instance.clone());

    let (physical, family, info) = pick_adapter(&instance, policy)?;

    // The kernels are `f64` through and through, so the feature the device is
    // created with is fixed rather than policy-dependent.
    let features = vk::PhysicalDeviceFeatures {
        shader_float64: vk::TRUE,
        ..Default::default()
    };
    let priority = [1.0f32];
    let queues = [vk::DeviceQueueCreateInfo {
        queue_family_index: family,
        queue_count: 1,
        p_queue_priorities: priority.as_ptr(),
        ..Default::default()
    }];
    let create = vk::DeviceCreateInfo {
        queue_create_info_count: 1,
        p_queue_create_infos: queues.as_ptr(),
        p_enabled_features: &features,
        ..Default::default()
    };
    // SAFETY: `physical` came from `instance`, the queue family index came from
    // the same physical device, and the pointers in `create` outlive the call.
    let device = match unsafe { instance.create_device(physical, &create, None) } {
        Ok(device) => device,
        Err(error) => {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!("vkCreateDevice failed: {error:?}"),
            ));
        }
    };
    partial.device = Some(device);

    let Some(raw) = partial.device.as_ref() else {
        return Err((
            abi::STATUS_INTERNAL,
            "the created device vanished while probing".into(),
        ));
    };
    // SAFETY: the queue family is one this device was created with.
    let queue = unsafe { raw.get_device_queue(family, 0) };

    let pool_info = vk::CommandPoolCreateInfo {
        flags: vk::CommandPoolCreateFlags::RESET_COMMAND_BUFFER,
        queue_family_index: family,
        ..Default::default()
    };
    // SAFETY: `raw` is a live device and the pool belongs to it.
    let command_pool = match unsafe { raw.create_command_pool(&pool_info, None) } {
        Ok(pool) => pool,
        Err(error) => {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!("vkCreateCommandPool failed: {error:?}"),
            ));
        }
    };
    partial.command_pool = Some(command_pool);

    let allocate = vk::CommandBufferAllocateInfo {
        command_pool,
        level: vk::CommandBufferLevel::PRIMARY,
        command_buffer_count: 1,
        ..Default::default()
    };
    // SAFETY: the pool has just been created and is not in use.
    let mut buffers = match unsafe { raw.allocate_command_buffers(&allocate) } {
        Ok(buffers) => buffers,
        Err(error) => {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!("vkAllocateCommandBuffers failed: {error:?}"),
            ));
        }
    };
    let Some(command_buffer) = buffers.pop() else {
        return Err((
            abi::STATUS_INIT_FAILED,
            "the driver allocated no command buffer".into(),
        ));
    };

    // SAFETY: a fresh fence, created unsignaled and later reset before every
    // submission.
    let fence = match unsafe { raw.create_fence(&vk::FenceCreateInfo::default(), None) } {
        Ok(fence) => fence,
        Err(error) => {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!("vkCreateFence failed: {error:?}"),
            ));
        }
    };
    partial.fence = Some(fence);

    let sizes = [
        vk::DescriptorPoolSize {
            ty: vk::DescriptorType::UNIFORM_BUFFER,
            descriptor_count: MAX_UNIFORMS,
        },
        vk::DescriptorPoolSize {
            ty: vk::DescriptorType::STORAGE_BUFFER,
            descriptor_count: MAX_STORAGE,
        },
    ];
    let descriptor_pool_info = vk::DescriptorPoolCreateInfo {
        max_sets: MAX_SETS,
        pool_size_count: sizes.len() as u32,
        p_pool_sizes: sizes.as_ptr(),
        ..Default::default()
    };
    // SAFETY: `raw` is a live device; the pool is freed by the context.
    let descriptor_pool = match unsafe { raw.create_descriptor_pool(&descriptor_pool_info, None) } {
        Ok(pool) => pool,
        Err(error) => {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!("vkCreateDescriptorPool failed: {error:?}"),
            ));
        }
    };
    partial.descriptor_pool = Some(descriptor_pool);

    // SAFETY: the physical device came from this instance.
    let memory = unsafe { instance.get_physical_device_memory_properties(physical) };

    // Hand the handles over: every field is `Option`ally taken, so `Partial`'s
    // destructor finds nothing to destroy.
    let Some(instance) = partial.instance.take() else {
        return Err((
            abi::STATUS_INTERNAL,
            "the instance vanished while probing".into(),
        ));
    };
    let Some(device) = partial.device.take() else {
        return Err((
            abi::STATUS_INTERNAL,
            "the device vanished while probing".into(),
        ));
    };
    let Some(command_pool) = partial.command_pool.take() else {
        return Err((
            abi::STATUS_INTERNAL,
            "the command pool vanished while probing".into(),
        ));
    };
    let Some(fence) = partial.fence.take() else {
        return Err((
            abi::STATUS_INTERNAL,
            "the fence vanished while probing".into(),
        ));
    };
    let Some(descriptor_pool) = partial.descriptor_pool.take() else {
        return Err((
            abi::STATUS_INTERNAL,
            "the descriptor pool vanished while probing".into(),
        ));
    };

    let context = Context {
        _entry: entry,
        instance,
        device,
        queue,
        memory,
        command_pool,
        command_buffer,
        fence,
        descriptor_pool,
    };
    Ok((context, info))
}

/// Create the one instance of the process: Vulkan 1.0, no extensions.
///
/// The backend asks for nothing beyond core 1.0 compute and `shaderFloat64`,
/// which `vkCreateDevice` enables later. No layer or extension is requested, so
/// the instance works on a bare loader with no SDK installed.
fn open_instance(entry: &ash::Entry) -> Result<ash::Instance, Status> {
    let application = vk::ApplicationInfo {
        p_application_name: c"mps-vulkan".as_ptr(),
        application_version: vk::make_api_version(0, 0, 1, 0),
        p_engine_name: c"mps".as_ptr(),
        engine_version: vk::make_api_version(0, 0, 1, 0),
        api_version: vk::API_VERSION_1_0,
        ..Default::default()
    };
    let create = vk::InstanceCreateInfo {
        p_application_info: &application,
        ..Default::default()
    };
    // SAFETY: the loader entry is alive, the create info is fully initialised,
    // and no extension name or layer name is named that could dangle.
    match unsafe { entry.create_instance(&create, None) } {
        Ok(instance) => Ok(instance),
        Err(error) => Err((
            abi::STATUS_BACKEND_UNAVAILABLE,
            format!("vkCreateInstance failed: {error:?}"),
        )),
    }
}

/// Choose the physical device, its compute queue family and its description.
///
/// The order of the refusals is part of the contract the host reports:
/// no device at all is `NO_ADAPTER`, a device that exists but does not match the
/// policy is `NO_ADAPTER` too, and a device that matches but cannot execute
/// `f64` is `PRECISION_MISMATCH` with an explanation instead of a silent
/// downgrade.
fn pick_adapter(
    instance: &ash::Instance,
    policy: &abi::MpsGpuPolicyV1,
) -> Result<(vk::PhysicalDevice, u32, abi::MpsGpuInfoV1), Status> {
    // SAFETY: `instance` is live.
    let devices = match unsafe { instance.enumerate_physical_devices() } {
        Ok(devices) => devices,
        Err(error) => {
            return Err((
                abi::STATUS_INIT_FAILED,
                format!("vkEnumeratePhysicalDevices failed: {error:?}"),
            ));
        }
    };
    if devices.is_empty() {
        return Err((
            abi::STATUS_NO_ADAPTER,
            "no Vulkan physical device is available".into(),
        ));
    }
    let device_count = devices.len();

    // The best allowed adapter that can run the kernels. The rank is the class
    // when the policy prefers discrete adapters and `0` otherwise, so a policy
    // that does not care keeps the enumeration order.
    let mut best: Option<(
        u8,
        vk::PhysicalDevice,
        vk::PhysicalDeviceProperties,
        u32,
        u32,
    )> = None;
    let mut allowed = 0usize;
    let mut float64 = 0usize;
    for physical in devices {
        // SAFETY: every handle here came from this instance.
        let properties = unsafe { instance.get_physical_device_properties(physical) };
        let class = device_class(properties.device_type);
        if !adapter_allowed(policy, class) {
            continue;
        }
        allowed += 1;

        // SAFETY: `physical` came from this instance.
        let features = unsafe { instance.get_physical_device_features(physical) };
        if features.shader_float64 != vk::TRUE {
            continue;
        }
        float64 += 1;

        let Some(family) = compute_family(instance, physical) else {
            continue;
        };
        let rank = if policy.prefer_discrete != 0 {
            class as u8
        } else {
            0
        };
        // Ties keep the earlier adapter, which makes the choice reproducible
        // instead of dependent on a sort's stability guarantee.
        let better = match best.as_ref() {
            Some(current) => rank < current.0,
            None => true,
        };
        if better {
            best = Some((rank, physical, properties, family, class));
        }
    }

    let Some((_, physical, properties, family, class)) = best else {
        if allowed == 0 {
            return Err((
                abi::STATUS_NO_ADAPTER,
                format!("none of the {device_count} Vulkan physical device(s) matched the policy"),
            ));
        }
        if float64 == 0 {
            return Err((
                abi::STATUS_PRECISION_MISMATCH,
                format!(
                    "none of the {allowed} allowed Vulkan physical device(s) supports \
                     shaderFloat64, so it cannot run the f64 kernels"
                ),
            ));
        }
        return Err((
            abi::STATUS_INIT_FAILED,
            "no allowed Vulkan physical device exposes a compute queue family".into(),
        ));
    };

    let mut info = abi::MpsGpuInfoV1::default();
    abi::write_text(&mut info.name, &device_name(&properties));
    abi::write_text(&mut info.driver, &driver_text(&properties));
    abi::write_text(&mut info.vendor_name, vendor_name(properties.vendor_id));
    info.backend = abi::API_VULKAN;
    info.class = class;
    info.vendor = properties.vendor_id;
    info.precision = abi::PRECISION_F64;
    info.workgroup_size = abi::WORKGROUP_SIZE;
    Ok((physical, family, info))
}

/// The first queue family that can run compute dispatches.
fn compute_family(instance: &ash::Instance, physical: vk::PhysicalDevice) -> Option<u32> {
    // SAFETY: `physical` came from this instance.
    let families = unsafe { instance.get_physical_device_queue_family_properties(physical) };
    families
        .iter()
        .position(|family| family.queue_flags.contains(vk::QueueFlags::COMPUTE))
        .map(|index| index as u32)
}

/// The ABI device class of a Vulkan physical device type.
fn device_class(kind: vk::PhysicalDeviceType) -> u32 {
    match kind {
        vk::PhysicalDeviceType::DISCRETE_GPU => abi::DEVICE_CLASS_DISCRETE,
        vk::PhysicalDeviceType::INTEGRATED_GPU => abi::DEVICE_CLASS_INTEGRATED,
        vk::PhysicalDeviceType::VIRTUAL_GPU => abi::DEVICE_CLASS_VIRTUAL,
        vk::PhysicalDeviceType::CPU => abi::DEVICE_CLASS_SOFTWARE,
        _ => abi::DEVICE_CLASS_UNKNOWN,
    }
}

/// Whether the policy allows an adapter of this class.
fn adapter_allowed(policy: &abi::MpsGpuPolicyV1, class: u32) -> bool {
    match class {
        abi::DEVICE_CLASS_DISCRETE | abi::DEVICE_CLASS_INTEGRATED | abi::DEVICE_CLASS_UNKNOWN => {
            true
        }
        abi::DEVICE_CLASS_SOFTWARE => policy.allow_software_adapters != 0,
        abi::DEVICE_CLASS_VIRTUAL => policy.reject_virtual_adapters == 0,
        _ => true,
    }
}

/// The `NUL`-terminated adapter name as text.
fn device_name(properties: &vk::PhysicalDeviceProperties) -> String {
    // SAFETY: `deviceName` is a NUL-terminated array by the Vulkan specification
    // and the properties value outlives the borrow.
    let name = unsafe { CStr::from_ptr(properties.device_name.as_ptr()) };
    name.to_string_lossy().into_owned()
}

/// `driverVersion` formatted for a report.
///
/// The version word uses the Vulkan 1.0 encoding (`major.minor.patch`); the
/// vendor name is prefixed because a bare number says nothing about whose driver
/// produced it, which is what a bug report needs first.
fn driver_text(properties: &vk::PhysicalDeviceProperties) -> String {
    let version = properties.driver_version;
    format!(
        "{} {}.{}.{}",
        vendor_name(properties.vendor_id),
        vk::api_version_major(version),
        vk::api_version_minor(version),
        vk::api_version_patch(version)
    )
}

/// The vendor name of a PCI id, so a report says `NVIDIA` instead of `4318`.
fn vendor_name(vendor: u32) -> &'static str {
    match vendor {
        0x10DE => "NVIDIA",
        0x1002 | 0x1022 => "AMD",
        0x8086 => "Intel",
        0x13B5 => "ARM",
        0x5143 => "Qualcomm",
        0x1010 => "Imagination",
        0x1414 => "Microsoft",
        _ => "unknown",
    }
}

/// The objects a probe created so far, destroyed in reverse order unless the
/// probe succeeds and moves them into a [`Context`].
///
/// Vulkan has no ownership handles: destroying a device does not destroy a fence
/// built on it, and destroying an instance before its device is invalid use. The
/// guard makes the cleanup of a half-built probe one place instead of one per
/// failure branch.
struct Partial {
    instance: Option<ash::Instance>,
    device: Option<ash::Device>,
    command_pool: Option<vk::CommandPool>,
    fence: Option<vk::Fence>,
    descriptor_pool: Option<vk::DescriptorPool>,
}

impl Partial {
    fn new(instance: ash::Instance) -> Self {
        Self {
            instance: Some(instance),
            device: None,
            command_pool: None,
            fence: None,
            descriptor_pool: None,
        }
    }
}

impl Drop for Partial {
    fn drop(&mut self) {
        let Some(device) = self.device.as_ref() else {
            // No device was created, so only the instance can be live.
            if let Some(instance) = self.instance.take() {
                // SAFETY: no child object of this instance was created.
                unsafe { instance.destroy_instance(None) };
            }
            return;
        };
        // SAFETY: every handle below was created on this device and is
        // destroyed exactly once; children go before the device.
        unsafe {
            if let Some(pool) = self.descriptor_pool.take() {
                device.destroy_descriptor_pool(pool, None);
            }
            if let Some(fence) = self.fence.take() {
                device.destroy_fence(fence, None);
            }
            if let Some(pool) = self.command_pool.take() {
                device.destroy_command_pool(pool, None);
            }
        }
        if let Some(device) = self.device.take() {
            // SAFETY: the handle is live and no child object of it is left.
            unsafe { device.destroy_device(None) };
        }
        if let Some(instance) = self.instance.take() {
            // SAFETY: the device created from it has been destroyed.
            unsafe { instance.destroy_instance(None) };
        }
    }
}

/// One buffer plus the memory behind it.
///
/// The memory is host visible, host coherent and permanently mapped (see the
/// module docs), so `write_*` and `read_*` are plain copies into and out of the
/// mapping. Buffers only ever grow: a grow reallocates the handle and the
/// contents are lost, which is safe because every buffer is either re-uploaded
/// by the step that reads it or fully written by the pass that produces it.
pub struct Buffer {
    /// A function table clone so the buffer can destroy itself in `Drop`.
    device: ash::Device,
    raw: vk::Buffer,
    memory: vk::DeviceMemory,
    /// The mapping of `memory`, valid while the buffer is alive.
    mapped: *mut u8,
    /// How many bytes the buffer was created with.
    bytes: u64,
    /// The usage it was created with, so a grow recreates the same kind.
    usage: vk::BufferUsageFlags,
}

impl Buffer {
    /// Allocate a host-visible buffer of `bytes` bytes (at least one word).
    pub fn new(context: &Context, usage: vk::BufferUsageFlags, bytes: u64) -> Result<Self, Status> {
        // A zero-sized buffer is invalid in Vulkan and a zero-sized upload is
        // legal at the ABI level, so every buffer is at least one word.
        let size = bytes.max(4);
        let create = vk::BufferCreateInfo {
            size,
            usage,
            sharing_mode: vk::SharingMode::EXCLUSIVE,
            ..Default::default()
        };
        // SAFETY: the device is live and the create info is fully initialised.
        let raw = match unsafe { context.device.create_buffer(&create, None) } {
            Ok(raw) => raw,
            Err(error) => {
                return Err((
                    abi::STATUS_INIT_FAILED,
                    format!("vkCreateBuffer failed: {error:?}"),
                ));
            }
        };
        // SAFETY: `raw` was created by this device.
        let requirements = unsafe { context.device.get_buffer_memory_requirements(raw) };
        let type_index = match host_memory_type(context, requirements.memory_type_bits) {
            Ok(index) => index,
            Err(error) => {
                // SAFETY: `raw` is live and owned by this function on this path.
                unsafe { context.device.destroy_buffer(raw, None) };
                return Err(error);
            }
        };
        let allocate = vk::MemoryAllocateInfo {
            allocation_size: requirements.size,
            memory_type_index: type_index,
            ..Default::default()
        };
        // SAFETY: the device is live and the requested type supports the
        // buffer's requirement bits.
        let memory = match unsafe { context.device.allocate_memory(&allocate, None) } {
            Ok(memory) => memory,
            Err(error) => {
                // SAFETY: `raw` is live and owned by this function on this path.
                unsafe { context.device.destroy_buffer(raw, None) };
                return Err((
                    abi::STATUS_INIT_FAILED,
                    format!("vkAllocateMemory failed: {error:?}"),
                ));
            }
        };
        // SAFETY: the memory was allocated for this buffer and offset 0.
        if let Err(error) = unsafe { context.device.bind_buffer_memory(raw, memory, 0) } {
            // SAFETY: both handles are live and owned by this function here.
            unsafe {
                context.device.free_memory(memory, None);
                context.device.destroy_buffer(raw, None);
            }
            return Err((
                abi::STATUS_INIT_FAILED,
                format!("vkBindBufferMemory failed: {error:?}"),
            ));
        }
        // SAFETY: the memory is host visible by construction, so it can be
        // mapped; `WHOLE_SIZE` maps the whole allocation at offset 0.
        let mapped = match unsafe {
            context
                .device
                .map_memory(memory, 0, vk::WHOLE_SIZE, vk::MemoryMapFlags::empty())
        } {
            Ok(pointer) => pointer.cast::<u8>(),
            Err(error) => {
                // SAFETY: both handles are live and owned by this function here.
                unsafe {
                    context.device.free_memory(memory, None);
                    context.device.destroy_buffer(raw, None);
                }
                return Err((
                    abi::STATUS_INIT_FAILED,
                    format!("vkMapMemory failed: {error:?}"),
                ));
            }
        };
        Ok(Self {
            device: context.device.clone(),
            raw,
            memory,
            mapped,
            bytes: size,
            usage,
        })
    }

    /// Grow the buffer to at least `bytes`.
    ///
    /// Returns whether it was reallocated, so the caller can tell that the
    /// descriptor handles changed (they are rewritten every step anyway). The
    /// old handle is destroyed only after the previous step waited for its
    /// fence, which is what makes the replacement safe.
    pub fn ensure(&mut self, context: &Context, bytes: u64) -> Result<bool, Status> {
        if bytes <= self.bytes {
            return Ok(false);
        }
        let fresh = Self::new(context, self.usage, bytes)?;
        // Assigning drops the old buffer and frees its memory.
        *self = fresh;
        Ok(true)
    }

    /// Copy `bytes` bytes into the mapping.
    ///
    /// The caller must have called [`Self::ensure`] with at least
    /// `bytes.len()` first; a larger upload is refused instead of truncated.
    pub fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), Status> {
        if bytes.len() as u64 > self.bytes {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                format!(
                    "a {} byte upload does not fit the {} byte buffer",
                    bytes.len(),
                    self.bytes
                ),
            ));
        }
        // SAFETY: the mapping holds `self.bytes` writable bytes, the source is a
        // valid slice and the regions do not overlap. Host-coherent memory needs
        // no explicit flush.
        unsafe {
            core::ptr::copy_nonoverlapping(bytes.as_ptr(), self.mapped, bytes.len());
        }
        Ok(())
    }

    /// Copy reals into the mapping.
    pub fn write_reals(&mut self, reals: &[f64]) -> Result<(), Status> {
        self.write_bytes(bytemuck::cast_slice(reals))
    }

    /// Copy words into the mapping.
    pub fn write_words(&mut self, words: &[u32]) -> Result<(), Status> {
        self.write_bytes(bytemuck::cast_slice(words))
    }

    /// Copy `dst.len()` reals out of the mapping.
    ///
    /// The caller must have called [`Self::ensure`] for that many reals first.
    pub fn read_reals(&self, dst: &mut [f64]) -> Result<(), Status> {
        let bytes = core::mem::size_of_val(dst) as u64;
        if bytes > self.bytes {
            return Err((
                abi::STATUS_INVALID_ARGUMENT,
                format!(
                    "a {} byte read-back does not fit the {} byte buffer",
                    bytes, self.bytes
                ),
            ));
        }
        // SAFETY: the mapping holds `self.bytes` bytes at offset 0, so it is
        // eight-byte aligned and large enough; the destination is a valid
        // mutable slice and the regions do not overlap. The step waited on its
        // fence, which is what ordered the device writes before this copy.
        unsafe {
            core::ptr::copy_nonoverlapping(self.mapped.cast::<f64>(), dst.as_mut_ptr(), dst.len());
        }
        Ok(())
    }

    /// Zero the whole buffer.
    ///
    /// Used for the per-step bucket-length table: a stale length would make the
    /// read passes walk another step's bucket.
    pub fn fill_zero(&mut self) {
        // SAFETY: the whole mapping belongs to this buffer.
        unsafe { core::ptr::write_bytes(self.mapped, 0, self.bytes as usize) };
    }

    /// The Vulkan handle, for bindings and buffer barriers.
    pub fn raw(&self) -> vk::Buffer {
        self.raw
    }
}

impl Drop for Buffer {
    fn drop(&mut self) {
        // SAFETY: this buffer owns its handle and its memory. The stages are
        // dropped before the context (see `crate::Device`), so the device is
        // still alive, and every step waited for its fence, so no submission
        // still references the buffer.
        unsafe {
            self.device.unmap_memory(self.memory);
            self.device.destroy_buffer(self.raw, None);
            self.device.free_memory(self.memory, None);
        }
    }
}

/// The memory type a buffer with `bits` requirement bits is allocated from.
///
/// Vulkan 1.0 guarantees at least one `HOST_VISIBLE | HOST_COHERENT` type, which
/// is the only kind this backend uses (see the module docs).
fn host_memory_type(context: &Context, bits: u32) -> Result<u32, Status> {
    let wanted = vk::MemoryPropertyFlags::HOST_VISIBLE | vk::MemoryPropertyFlags::HOST_COHERENT;
    for index in 0..context.memory.memory_type_count {
        let memory_type = context.memory.memory_types[index as usize];
        if bits & (1 << index) != 0 && memory_type.property_flags.contains(wanted) {
            return Ok(index);
        }
    }
    Err((
        abi::STATUS_INIT_FAILED,
        "the device exposes no host-visible, host-coherent memory type".into(),
    ))
}

/// The descriptor set layout, pipeline layout and set of one pass.
///
/// Binding `0` is always the uniform parameter block and every later binding is
/// a storage buffer, matching the WGSL the kernels are written in. The set
/// itself is owned by the context's descriptor pool and is written afresh on
/// every step, so only the two layouts are destroyed here.
pub struct Binding {
    device: ash::Device,
    descriptors: vk::DescriptorSetLayout,
    layout: vk::PipelineLayout,
    set: vk::DescriptorSet,
}

impl Binding {
    /// Create the layouts and allocate the set from the context's pool.
    ///
    /// `kinds` is one entry per binding, in binding order.
    pub fn new(context: &Context, kinds: &[vk::DescriptorType]) -> Result<Self, Status> {
        if kinds.is_empty() {
            return Err((
                abi::STATUS_INTERNAL,
                "a pass needs at least one binding".into(),
            ));
        }
        let entries: Vec<vk::DescriptorSetLayoutBinding> = kinds
            .iter()
            .enumerate()
            .map(|(binding, kind)| vk::DescriptorSetLayoutBinding {
                binding: binding as u32,
                descriptor_type: *kind,
                descriptor_count: 1,
                stage_flags: vk::ShaderStageFlags::COMPUTE,
                ..Default::default()
            })
            .collect();
        let descriptors_info = vk::DescriptorSetLayoutCreateInfo {
            binding_count: entries.len() as u32,
            p_bindings: entries.as_ptr(),
            ..Default::default()
        };
        // SAFETY: the device is live and `entries` outlives the call.
        let descriptors = match unsafe {
            context
                .device
                .create_descriptor_set_layout(&descriptors_info, None)
        } {
            Ok(layout) => layout,
            Err(error) => {
                return Err((
                    abi::STATUS_INIT_FAILED,
                    format!("vkCreateDescriptorSetLayout failed: {error:?}"),
                ));
            }
        };

        let layout_info = vk::PipelineLayoutCreateInfo {
            set_layout_count: 1,
            p_set_layouts: &descriptors,
            ..Default::default()
        };
        // SAFETY: `descriptors` is live and outlives the call.
        let layout = match unsafe { context.device.create_pipeline_layout(&layout_info, None) } {
            Ok(layout) => layout,
            Err(error) => {
                // SAFETY: the layout was just created and is owned here.
                unsafe {
                    context
                        .device
                        .destroy_descriptor_set_layout(descriptors, None)
                };
                return Err((
                    abi::STATUS_INIT_FAILED,
                    format!("vkCreatePipelineLayout failed: {error:?}"),
                ));
            }
        };

        let allocate = vk::DescriptorSetAllocateInfo {
            descriptor_pool: context.descriptor_pool,
            descriptor_set_count: 1,
            p_set_layouts: &descriptors,
            ..Default::default()
        };
        // SAFETY: the pool and layout are live and the pool has capacity for one
        // more set (see `MAX_SETS`).
        let sets = match unsafe { context.device.allocate_descriptor_sets(&allocate) } {
            Ok(sets) => sets,
            Err(error) => {
                // SAFETY: both layouts were created above and are owned here.
                unsafe {
                    context.device.destroy_pipeline_layout(layout, None);
                    context
                        .device
                        .destroy_descriptor_set_layout(descriptors, None);
                }
                return Err((
                    abi::STATUS_INIT_FAILED,
                    format!("vkAllocateDescriptorSets failed: {error:?}"),
                ));
            }
        };
        let Some(set) = sets.first().copied() else {
            // SAFETY: both layouts were created above and are owned here.
            unsafe {
                context.device.destroy_pipeline_layout(layout, None);
                context
                    .device
                    .destroy_descriptor_set_layout(descriptors, None);
            }
            return Err((
                abi::STATUS_INIT_FAILED,
                "the driver allocated no descriptor set".into(),
            ));
        };
        Ok(Self {
            device: context.device.clone(),
            descriptors,
            layout,
            set,
        })
    }

    /// The pipeline layout a pipeline is created against.
    pub fn layout(&self) -> vk::PipelineLayout {
        self.layout
    }

    /// The set a step writes its descriptors into.
    pub fn set(&self) -> vk::DescriptorSet {
        self.set
    }
}

impl Drop for Binding {
    fn drop(&mut self) {
        // SAFETY: both layouts are live and owned by this binding; the set is
        // freed with the descriptor pool, so there is nothing to free here. The
        // pipelines created against `layout` are declared before this binding
        // and therefore destroyed first.
        unsafe {
            self.device.destroy_pipeline_layout(self.layout, None);
            self.device
                .destroy_descriptor_set_layout(self.descriptors, None);
        }
    }
}

/// One compiled shader module.
pub struct Shader {
    device: ash::Device,
    raw: vk::ShaderModule,
}

impl Shader {
    /// Compile one WGSL module to SPIR-V and hand it to the driver.
    ///
    /// The WGSL is compiled here, once per stage creation: the repository
    /// carries no `.spv` file (see `kernels`), and the driver receives the words
    /// the same way a build script would have produced them.
    pub fn new(context: &Context, source: &str) -> Result<Self, Status> {
        let words =
            kernels::compile(source).map_err(|message| (abi::STATUS_INIT_FAILED, message))?;
        let create = vk::ShaderModuleCreateInfo {
            code_size: words.len() * core::mem::size_of::<u32>(),
            p_code: words.as_ptr(),
            ..Default::default()
        };
        // SAFETY: the device is live and `words` outlives the call.
        let raw = match unsafe { context.device.create_shader_module(&create, None) } {
            Ok(module) => module,
            Err(error) => {
                return Err((
                    abi::STATUS_INIT_FAILED,
                    format!("vkCreateShaderModule failed: {error:?}"),
                ));
            }
        };
        Ok(Self {
            device: context.device.clone(),
            raw,
        })
    }

    /// The module handle one or more pipelines are built from.
    pub fn raw(&self) -> vk::ShaderModule {
        self.raw
    }
}

impl Drop for Shader {
    fn drop(&mut self) {
        // SAFETY: the module is live and owned by this value; a pipeline keeps
        // its own copy of the code, so destroying the module afterwards is
        // allowed.
        unsafe { self.device.destroy_shader_module(self.raw, None) };
    }
}

/// One compute pipeline, built for an entry point of a [`Shader`].
pub struct Pipeline {
    device: ash::Device,
    raw: vk::Pipeline,
}

impl Pipeline {
    /// Build a compute pipeline for one entry point.
    pub fn new(
        context: &Context,
        binding: &Binding,
        module: vk::ShaderModule,
        entry: &CStr,
    ) -> Result<Self, Status> {
        let stage = vk::PipelineShaderStageCreateInfo {
            stage: vk::ShaderStageFlags::COMPUTE,
            module,
            p_name: entry.as_ptr(),
            ..Default::default()
        };
        let create = vk::ComputePipelineCreateInfo {
            stage,
            layout: binding.layout(),
            ..Default::default()
        };
        // SAFETY: the module, layout and entry point name are live and valid;
        // the pipeline cache is deliberately null, because a process-lifetime
        // cache is not worth a file the repository does not allow.
        let pipelines = match unsafe {
            context
                .device
                .create_compute_pipelines(vk::PipelineCache::null(), &[create], None)
        } {
            Ok(pipelines) => pipelines,
            Err((pipelines, error)) => {
                // The driver may still have produced some pipelines; destroy
                // whatever exists (a null handle is skipped).
                for pipeline in pipelines {
                    if pipeline != vk::Pipeline::null() {
                        // SAFETY: the handle came back from this device.
                        unsafe { context.device.destroy_pipeline(pipeline, None) };
                    }
                }
                return Err((
                    abi::STATUS_INIT_FAILED,
                    format!("vkCreateComputePipelines failed: {error:?}"),
                ));
            }
        };
        let Some(raw) = pipelines.first().copied() else {
            return Err((
                abi::STATUS_INIT_FAILED,
                "the driver returned no compute pipeline".into(),
            ));
        };
        Ok(Self {
            device: context.device.clone(),
            raw,
        })
    }

    /// The pipeline handle a step binds.
    pub fn raw(&self) -> vk::Pipeline {
        self.raw
    }
}

impl Drop for Pipeline {
    fn drop(&mut self) {
        // SAFETY: the pipeline is live and owned by this value; the layout it
        // was created from is declared after it and destroyed later.
        unsafe { self.device.destroy_pipeline(self.raw, None) };
    }
}

/// Record a `SHADER_WRITE -> SHADER_READ` memory barrier for one buffer.
///
/// Every pass that reads what the previous pass wrote needs this: a dispatch
/// boundary alone orders execution, not memory. The queue family indices are
/// `QUEUE_FAMILY_IGNORED` because the backend owns a single queue family.
pub fn read_after_write(
    functions: &ash::Device,
    command_buffer: vk::CommandBuffer,
    buffer: vk::Buffer,
) {
    let barrier = vk::BufferMemoryBarrier {
        src_access_mask: vk::AccessFlags::SHADER_WRITE,
        dst_access_mask: vk::AccessFlags::SHADER_READ,
        src_queue_family_index: vk::QUEUE_FAMILY_IGNORED,
        dst_queue_family_index: vk::QUEUE_FAMILY_IGNORED,
        buffer,
        offset: 0,
        size: vk::WHOLE_SIZE,
        ..Default::default()
    };
    // SAFETY: `command_buffer` is recording on this device and `buffer` is alive
    // for the whole step that records the barrier.
    unsafe {
        functions.cmd_pipeline_barrier(
            command_buffer,
            vk::PipelineStageFlags::COMPUTE_SHADER,
            vk::PipelineStageFlags::COMPUTE_SHADER,
            vk::DependencyFlags::empty(),
            &[],
            &[barrier],
            &[],
        );
    }
}

/// Borrow `len` reals from a caller pointer.
///
/// # Safety
///
/// `ptr` must be non-null and point to `len` readable, eight-byte aligned
/// `f64`s when `len` is non-zero.
pub unsafe fn reals<'a>(ptr: *const f64, len: usize) -> &'a [f64] {
    if ptr.is_null() || len == 0 {
        return &[];
    }
    // SAFETY: the caller guarantees the region.
    unsafe { core::slice::from_raw_parts(ptr, len) }
}

/// Borrow `len` words from a caller pointer.
///
/// # Safety
///
/// `ptr` must be non-null and point to `len` readable, four-byte aligned `u32`s
/// when `len` is non-zero.
pub unsafe fn words<'a>(ptr: *const u32, len: usize) -> &'a [u32] {
    if ptr.is_null() || len == 0 {
        return &[];
    }
    // SAFETY: the caller guarantees the region.
    unsafe { core::slice::from_raw_parts(ptr, len) }
}

/// Borrow `len` reals of caller memory mutably, for a read-back.
///
/// # Safety
///
/// `ptr` must be non-null and point to `len` writable, eight-byte aligned `f64`s
/// when `len` is non-zero, and the caller must not alias them for the call.
pub unsafe fn reals_mut<'a>(ptr: *mut f64, len: usize) -> &'a mut [f64] {
    if ptr.is_null() || len == 0 {
        return &mut [];
    }
    // SAFETY: the caller guarantees the region and its exclusivity.
    unsafe { core::slice::from_raw_parts_mut(ptr, len) }
}
