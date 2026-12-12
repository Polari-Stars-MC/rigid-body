//! Adapter discovery, device creation and the buffer helpers every stage shares.
//!
//! This is the only place in the backend that talks to a driver. Everything above
//! it works on `wgpu` objects alone, so the selection policy - which adapter, in
//! which order, under which precision rule - exists exactly once for the fluid,
//! soft-body and contact stages.
//!
//! # Selection policy
//!
//! The host flattens its own configuration into [`MpsGpuPolicyV1`], and this
//! module turns it into an ordered choice:
//!
//! 1. drop the adapters the policy forbids (software unless allowed, virtual
//!    unless allowed);
//! 2. rank the rest by device class (discrete first when the policy prefers it,
//!    then integrated, virtual, unknown, software) and then by the graphics API
//!    the policy prefers;
//! 3. keep the first one, so the choice is reproducible given the enumeration
//!    order.
//!
//! The precision rule is separate and absolute: this backend computes in `f32`,
//! so a host whose `Real` is `f64` is refused unless it explicitly accepted that,
//! exactly as the in-process backend did.
//!
//! # One device per process
//!
//! A handle runs three stages - the fluid pair stage, the soft-body limiter and
//! the contact relaxation - and all three must run on the adapter the probe
//! described, not on one each of three. The probe therefore opens the device
//! once and caches it (see [`shared`]): the stage a handle builds later takes a
//! clone of that one, which is a reference-count bump rather than a second
//! adapter enumeration and device request.

use std::sync::Mutex;

use mps_gpu_abi as abi;

/// Workgroup size every kernel of this backend is built for.
pub const WORKGROUP_SIZE: u32 = abi::WORKGROUP_SIZE;

/// The stage name a failing call reports, so the host's error text says which
/// stage broke.
pub type Status = (i32, String);

/// A live device plus the identity of the adapter behind it.
///
/// Cloning one is a reference-count bump, not a second device: every stage of a
/// handle holds a clone of the one [`probe`] opened.
#[derive(Clone)]
pub struct Runtime {
    /// The device.
    pub device: wgpu::Device,
    /// The submission queue.
    pub queue: wgpu::Queue,
    /// The description handed back to the host.
    pub info: abi::MpsGpuInfoV1,
}

/// The device the last probe opened, kept for the stages built after it.
///
/// The slot holds the last device of the process, so a device outlives the
/// handle that opened it: a handle that probes again - and every stage built
/// after the first probe - reuses that one instead of opening a second, which
/// is what keeps the adapter the host was told about the adapter the stages run
/// on.
static SHARED: Mutex<Option<Runtime>> = Mutex::new(None);

/// Probe every backend the platform offers and open the best adapter the policy
/// allows.
///
/// The device is opened once per process: a second probe, and every stage built
/// after the first one, takes a clone of the device this answers with (see
/// [`shared`]).
pub fn probe(policy: &abi::MpsGpuPolicyV1) -> Result<Runtime, Status> {
    shared(policy)
}

/// The device the process runs on: the one the probe opened, or a fresh one
/// when no live device exists yet.
///
/// An adapter enumeration is a driver round trip and a device request is a
/// driver-side context, and a second probe could pick a different adapter than
/// the one the host was told about. The first stage to be built therefore takes
/// the device the probe cached; only a process whose device is gone opens
/// another.
///
/// A poisoned slot (a panic while the lock was held) opens a fresh device
/// rather than failing: the stages must not depend on the cache for the device
/// to work at all.
pub fn shared(policy: &abi::MpsGpuPolicyV1) -> Result<Runtime, Status> {
    if policy.mode == abi::MODE_OFF {
        return Err((abi::STATUS_DISABLED, "the policy forbids the device".into()));
    }
    if let Ok(live) = SHARED.lock()
        && let Some(runtime) = live.as_ref()
    {
        return Ok(runtime.clone());
    }
    let runtime = open(policy)?;
    if let Ok(mut live) = SHARED.lock() {
        *live = Some(runtime.clone());
    }
    Ok(runtime)
}

/// Open the adapter and request the device, without the process-wide cache.
///
/// The mode gate lives in [`shared`], which every caller goes through.
fn open(policy: &abi::MpsGpuPolicyV1) -> Result<Runtime, Status> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
        backends: wgpu::Backends::all(),
        flags: wgpu::InstanceFlags::default(),
        memory_budget_thresholds: Default::default(),
        backend_options: Default::default(),
        display: None,
    });

    // `enumerate_adapters` is async in wgpu 29 and the pipeline is synchronous,
    // so the trivial future is driven to completion with `pollster`.
    let candidates = pollster::block_on(instance.enumerate_adapters(wgpu::Backends::all()));
    let adapter = pick_adapter(candidates, policy)?;
    let info = describe(&adapter, policy)?;

    let limits = adapter.limits();
    let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
        label: Some("mps gpu backend"),
        required_features: wgpu::Features::empty(),
        required_limits: limits,
        experimental_features: wgpu::ExperimentalFeatures::disabled(),
        memory_hints: wgpu::MemoryHints::Performance,
        trace: wgpu::Trace::Off,
    }))
    .map_err(|error| (abi::STATUS_INIT_FAILED, format!("{error}")))?;

    Ok(Runtime {
        device,
        queue,
        info,
    })
}

/// Pick the best allowed adapter, or explain why there is none.
fn pick_adapter(
    candidates: Vec<wgpu::Adapter>,
    policy: &abi::MpsGpuPolicyV1,
) -> Result<wgpu::Adapter, Status> {
    let mut best: Option<(Rank, wgpu::Adapter)> = None;
    for adapter in candidates {
        let description = adapter.get_info();
        let class = device_class(description.device_type);
        if !adapter_allowed(policy, class) {
            continue;
        }
        let rank = rank_of(&description, class, policy);
        // Ties keep the first adapter, which makes the choice reproducible
        // instead of dependent on a sort's stability guarantee.
        match &best {
            Some((current, _)) if *current <= rank => {}
            _ => best = Some((rank, adapter)),
        }
    }
    best.map(|(_, adapter)| adapter).ok_or((
        abi::STATUS_NO_ADAPTER,
        "no adapter matched the policy".into(),
    ))
}

/// Whether the policy allows a device of this class.
fn adapter_allowed(policy: &abi::MpsGpuPolicyV1, class: u32) -> bool {
    match class {
        0 | 1 | 4 => true,
        3 => policy.allow_software_adapters != 0,
        2 => policy.reject_virtual_adapters == 0,
        _ => true,
    }
}

/// A selection rank: device class first, then the preferred API order.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Rank {
    /// The class rank, or `0` for every adapter when the policy is neutral.
    class: u8,
    /// The API's position in the policy's preference list.
    backend: u8,
}

/// The preference order of a `BackendPreference` discriminant, as `GpuBackend`
/// discriminants.
fn preference_order(preference: u32) -> [u32; 4] {
    match preference {
        // Direct3d12
        1 => [1, 0, 2, 3],
        // Metal
        2 => [2, 0, 1, 3],
        // OpenGl
        3 => [3, 0, 1, 2],
        // Portable and anything unknown
        _ => [0, 2, 1, 3],
    }
}

/// Rank one adapter under the policy.
fn rank_of(info: &wgpu::AdapterInfo, class: u32, policy: &abi::MpsGpuPolicyV1) -> Rank {
    let class_rank = if policy.prefer_discrete != 0 {
        class as u8
    } else {
        0
    };
    let backend = gpu_backend(info.backend);
    let order = preference_order(policy.backend);
    let position = order
        .iter()
        .position(|candidate| *candidate == backend)
        .unwrap_or(u8::MAX as usize);
    Rank {
        class: class_rank,
        backend: position.min(u8::MAX as usize) as u8,
    }
}

/// The ABI's `GpuBackend` discriminant for a wgpu backend.
fn gpu_backend(backend: wgpu::Backend) -> u32 {
    match backend {
        wgpu::Backend::Vulkan => 0,
        wgpu::Backend::Dx12 => 1,
        wgpu::Backend::Metal => 2,
        _ => 3,
    }
}

/// The ABI's `DeviceClass` discriminant for a wgpu device type.
fn device_class(device_type: wgpu::DeviceType) -> u32 {
    match device_type {
        wgpu::DeviceType::DiscreteGpu => 0,
        wgpu::DeviceType::IntegratedGpu => 1,
        wgpu::DeviceType::VirtualGpu => 2,
        wgpu::DeviceType::Cpu => 3,
        wgpu::DeviceType::Other => 4,
    }
}

/// Describe an adapter, applying the precision gate.
fn describe(
    adapter: &wgpu::Adapter,
    policy: &abi::MpsGpuPolicyV1,
) -> Result<abi::MpsGpuInfoV1, Status> {
    // The kernels compute in `f32`. A host whose `Real` is `f64` loses precision
    // on every upload and download, so it has to say that it accepts it.
    if policy.host_real_bytes == 8 && policy.allow_f32_on_f64 == 0 {
        return Err((
            abi::STATUS_PRECISION_MISMATCH,
            "the device computes in f32 while the host uses f64; set allow_f32_on_f64".into(),
        ));
    }
    let description = adapter.get_info();
    let mut info = abi::MpsGpuInfoV1::default();
    abi::write_text(&mut info.name, &description.name);
    abi::write_text(&mut info.driver, &description.driver);
    abi::write_text(&mut info.vendor_name, vendor_name(description.vendor));
    info.backend = gpu_backend(description.backend);
    info.class = device_class(description.device_type);
    info.vendor = description.vendor;
    info.precision = abi::PRECISION_F32;
    info.workgroup_size = WORKGROUP_SIZE;
    Ok(info)
}

/// The vendor name of a PCI id, so a report says `NVIDIA` instead of `4318`.
pub fn vendor_name(vendor: u32) -> &'static str {
    match vendor {
        0x10DE => "NVIDIA",
        0x1002 | 0x1022 => "AMD",
        0x8086 => "Intel",
        0x106B => "Apple",
        0x5143 => "Qualcomm",
        0x13B5 => "ARM",
        0x1010 => "Imagination",
        0x1414 => "Microsoft",
        0x1AF4 => "Red Hat (virtio)",
        _ => "unknown vendor",
    }
}

/// One device buffer plus the capacity it was allocated with.
pub struct Buffer {
    /// The `wgpu` buffer.
    pub buffer: wgpu::Buffer,
    /// How many bytes it holds; growth only, never shrink.
    capacity: u64,
}

impl Buffer {
    /// A fresh buffer of at least `bytes`, with the given usage.
    pub fn new(device: &wgpu::Device, label: &str, usage: wgpu::BufferUsages, bytes: u64) -> Self {
        let size = bytes.max(4);
        Self {
            buffer: device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size,
                usage,
                mapped_at_creation: false,
            }),
            capacity: size,
        }
    }

    /// Grow to `bytes` when needed and report whether the buffer was replaced.
    ///
    /// Contents are lost on growth, which is safe here: every buffer is either
    /// re-uploaded or fully rewritten by the pass that reads it.
    pub fn ensure(
        &mut self,
        device: &wgpu::Device,
        label: &str,
        usage: wgpu::BufferUsages,
        bytes: u64,
    ) -> bool {
        let wanted = bytes.max(4);
        if wanted <= self.capacity {
            return false;
        }
        let grown = wanted.next_power_of_two().max(64);
        self.buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: grown,
            usage,
            mapped_at_creation: false,
        });
        self.capacity = grown;
        true
    }

    /// The whole-buffer binding used by a bind-group entry.
    pub fn binding(&self) -> wgpu::BindingResource<'_> {
        self.buffer.as_entire_binding()
    }
}

/// The storage usage every compute buffer of this backend asks for.
pub const STORAGE: wgpu::BufferUsages = wgpu::BufferUsages::STORAGE
    .union(wgpu::BufferUsages::COPY_DST)
    .union(wgpu::BufferUsages::COPY_SRC);

/// The usage a host-readable staging buffer asks for.
pub const STAGING: wgpu::BufferUsages =
    wgpu::BufferUsages::MAP_READ.union(wgpu::BufferUsages::COPY_DST);

/// A bind-group layout entry for a storage buffer.
pub fn storage_entry(binding: u32, read_only: bool) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::COMPUTE,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Storage { read_only },
            has_dynamic_offset: false,
            min_binding_size: None,
        },
        count: None,
    }
}

/// A bind-group layout entry for the one uniform buffer a pass reads.
pub fn uniform_entry(binding: u32) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::COMPUTE,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Uniform,
            has_dynamic_offset: false,
            min_binding_size: None,
        },
        count: None,
    }
}

/// A bind-group entry for a whole buffer.
pub fn bind(binding: u32, buffer: &Buffer) -> wgpu::BindGroupEntry<'_> {
    wgpu::BindGroupEntry {
        binding,
        resource: buffer.binding(),
    }
}

/// Block until a staging buffer's copy is readable, then hand the bytes over.
pub fn read_back(runtime: &Runtime, staging: &Buffer, bytes: u64) -> Result<Vec<u8>, Status> {
    let slice = staging.buffer.slice(0..bytes);
    let (sender, receiver) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |result| {
        let _ = sender.send(result);
    });
    runtime
        .device
        .poll(wgpu::PollType::Wait {
            submission_index: None,
            timeout: None,
        })
        .map_err(|error| (abi::STATUS_DEVICE_LOST, format!("poll failed: {error}")))?;
    match receiver.recv() {
        Ok(Ok(())) => {}
        Ok(Err(error)) => {
            return Err((
                abi::STATUS_DEVICE_LOST,
                format!("buffer mapping failed: {error}"),
            ));
        }
        Err(_) => {
            return Err((
                abi::STATUS_DEVICE_LOST,
                "buffer mapping callback dropped".into(),
            ));
        }
    }
    let data = slice.get_mapped_range().to_vec();
    staging.buffer.unmap();
    Ok(data)
}

/// Borrow a caller slice as bytes, without copying.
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
