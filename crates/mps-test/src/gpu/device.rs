//! Contract tests for the four backend `device.rs` modules: the policy gates,
//! the work-group size every kernel is built for, and the API/class codes that
//! describe the selected adapter.
//!
//! The backends are loadable libraries and three of the four are `cdylib`-only,
//! so these are source contracts checked against the shared `mps-gpu-abi`
//! constants. The host-side behavior over the same codes is exercised in
//! `abi_contract.rs`.

use mps_gpu_abi as abi;

use super::code_only;

const WGPU_DEVICE: &str = include_str!("../../../mps-wgpu/src/device.rs");
const CUDA_DEVICE: &str = include_str!("../../../mps-cuda/src/device.rs");
const CANN_DEVICE: &str = include_str!("../../../mps-cann/src/device.rs");
const OPENCL_DEVICE: &str = include_str!("../../../mps-opencl/src/device.rs");

const BACKEND_DEVICES: [(&str, &str); 4] = [
    ("mps-wgpu", WGPU_DEVICE),
    ("mps-cuda", CUDA_DEVICE),
    ("mps-cann", CANN_DEVICE),
    ("mps-opencl", OPENCL_DEVICE),
];

/// Every backend refuses an off policy before touching its driver, refuses an
/// `f32` device on a host that did not accept the precision loss, and describes
/// the device as the ABI's `f32` device.
#[test]
fn every_backend_device_module_applies_the_shared_policy_gates() {
    for (backend, source) in BACKEND_DEVICES {
        let source = code_only(source);
        for marker in [
            "abi::MODE_OFF",
            "abi::STATUS_DISABLED",
            "allow_f32_on_f64",
            "abi::STATUS_PRECISION_MISMATCH",
            "abi::PRECISION_F32",
        ] {
            assert!(
                source.contains(marker),
                "{backend} device.rs no longer states `{marker}`"
            );
        }
    }
}

/// The work-group size and the API/class discriminants are not free choices:
/// they are the numbers the host reads back. Each backend must publish the ABI
/// value, and wgpu's `wgpu::Backend` / `DeviceType` tables must carry the ABI
/// numbers themselves rather than a parallel copy that can drift.
#[test]
fn every_backend_reports_the_abi_workgroup_size_and_api_codes() {
    let wgpu = code_only(WGPU_DEVICE);
    let cuda = code_only(CUDA_DEVICE);
    let cann = code_only(CANN_DEVICE);
    let opencl = code_only(OPENCL_DEVICE);
    assert!(
        wgpu.contains("pub const WORKGROUP_SIZE: u32 = abi::WORKGROUP_SIZE;"),
        "mps-wgpu no longer derives its work-group size from the ABI"
    );
    for (variant, code) in [
        ("Vulkan", abi::API_VULKAN),
        ("Dx12", abi::API_DX12),
        ("Metal", abi::API_METAL),
    ] {
        let marker = format!("wgpu::Backend::{variant} => {code},");
        assert!(
            wgpu.contains(&marker),
            "mps-wgpu's API mapping no longer states `{marker}`"
        );
    }
    for (variant, class) in [
        ("DiscreteGpu", abi::DEVICE_CLASS_DISCRETE),
        ("IntegratedGpu", abi::DEVICE_CLASS_INTEGRATED),
        ("VirtualGpu", abi::DEVICE_CLASS_VIRTUAL),
        ("Cpu", abi::DEVICE_CLASS_SOFTWARE),
        ("Other", abi::DEVICE_CLASS_UNKNOWN),
    ] {
        let marker = format!("wgpu::DeviceType::{variant} => {class},");
        assert!(
            wgpu.contains(&marker),
            "mps-wgpu's device-class mapping no longer states `{marker}`"
        );
    }

    let cuda_api = format!("pub const BACKEND_CUDA: u32 = {};", abi::API_CUDA);
    assert!(cuda.contains(&cuda_api), "mps-cuda API code drifted");
    assert!(
        cuda.contains("info.workgroup_size = abi::WORKGROUP_SIZE;"),
        "mps-cuda no longer publishes the ABI work-group size"
    );
    assert!(
        cann.contains("info.backend = abi::API_CANN;"),
        "mps-cann API code drifted"
    );
    assert!(
        cann.contains("info.workgroup_size = abi::WORKGROUP_SIZE;"),
        "mps-cann no longer publishes the ABI work-group size"
    );
    assert!(
        opencl.contains("pub const BACKEND_OPENCL: u32 = abi::API_OPENCL;"),
        "mps-opencl API code drifted"
    );
    assert!(
        opencl.contains(
            "abi::WORKGROUP_SIZE.min(u32::try_from(self.max_workgroup).unwrap_or(u32::MAX))"
        ),
        "mps-opencl no longer clamps the work-group size to the ABI minimum"
    );
}
