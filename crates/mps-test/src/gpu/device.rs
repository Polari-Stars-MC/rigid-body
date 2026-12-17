//! Mirror of the host's `mps-core/src/rapier/gpu/device.rs`: how the host reads
//! the ABI's API, class and precision codes.
//!
//! `backend_of` and `class_of` are `pub` and are called directly, so the mapping
//! is pinned by execution as well as by the source text. `precision_of` is
//! private, so its mapping is mirrored here and pinned against the host source:
//! version 2 has no `f32` path, and an unknown precision code now falls back to
//! `F64` instead of `F32`.

use mps_core::rapier::gpu::device::{backend_of, class_of};
use mps_gpu_abi as abi;
use rapier3d::prelude::particle_pipeline::GpuPrecision;

use super::code_only;

const HOST_DEVICE: &str = include_str!("../../../mps-core/src/rapier/gpu/device.rs");

/// Mirror of the host's private `precision_of`.
///
/// The host deliberately answers `F64` for `PRECISION_F32` as well: the code is
/// still published for the enum, but no version-2 backend produces it, and a
/// report that claimed `f32` would describe kernels this contract does not have.
fn precision_of(precision: u32) -> GpuPrecision {
    match precision {
        abi::PRECISION_F64 => GpuPrecision::F64,
        // Version 2 has no `f32` path, so an undefined code cannot mean one. The
        // honest default is the precision the contract requires.
        _ => GpuPrecision::F64,
    }
}

/// The API code names the API actually in use, and an unknown code falls back to
/// Vulkan.
///
/// The contract publishes seven codes; a version-2 library reports Vulkan, but the
/// host's enum and its report table still name the other six, so the mapping must
/// stay total rather than collapsing onto the portable default.
#[test]
fn every_published_api_code_maps_to_its_own_backend() {
    for (code, name) in [
        (abi::API_VULKAN, "Vulkan"),
        (abi::API_DX12, "DX12"),
        (abi::API_METAL, "Metal"),
        (abi::API_GL, "OpenGL"),
        (abi::API_CUDA, "CUDA"),
        (abi::API_CANN, "CANN"),
        (abi::API_OPENCL, "OpenCL"),
    ] {
        assert_eq!(backend_of(code).to_string(), name, "API code {code}");
    }

    // A code a newer library may invent keeps the report printable; naming a
    // specific API instead would be a wrong statement about the hardware.
    for code in [7u32, 8, 255, u32::MAX] {
        assert_eq!(
            backend_of(code).to_string(),
            "Vulkan",
            "unpublished API code {code}"
        );
    }
}

/// The class code names the kind of adapter the API reported, and an unknown code
/// is `Unknown` rather than a guess.
#[test]
fn every_published_device_class_maps_to_its_own_class() {
    for (code, name) in [
        (abi::DEVICE_CLASS_DISCRETE, "discrete gpu"),
        (abi::DEVICE_CLASS_INTEGRATED, "integrated gpu"),
        (abi::DEVICE_CLASS_VIRTUAL, "virtual gpu"),
        (abi::DEVICE_CLASS_SOFTWARE, "software (cpu) adapter"),
        (abi::DEVICE_CLASS_UNKNOWN, "unknown adapter"),
    ] {
        assert_eq!(class_of(code).name(), name, "device class code {code}");
    }

    // "This build cannot say what kind of adapter it is" is `Unknown`; the codes
    // outside the published set must not fall through to a specific class.
    for code in [5u32, 6, 255, u32::MAX] {
        assert_eq!(
            class_of(code).name(),
            "unknown adapter",
            "unpublished device class code {code}"
        );
    }
}

/// An unknown precision code falls back to `f64`, and `PRECISION_F32` does too.
///
/// The old fallback was `F32`, which turned "the device computes in f64" into an
/// unreachable answer and labelled an `f64` device as a lossy one. Version 2 has
/// no `f32` path, so the only honest answer is the contract's own precision.
#[test]
fn an_unknown_precision_code_falls_back_to_f64() {
    assert_eq!(precision_of(abi::PRECISION_F64), GpuPrecision::F64);
    assert_eq!(
        precision_of(abi::PRECISION_F32),
        GpuPrecision::F64,
        "the f32 code is published but never produced, and must not select F32"
    );
    for code in [2u32, 3, 7, 255, u32::MAX] {
        assert_eq!(
            precision_of(code),
            GpuPrecision::F64,
            "unpublished precision code {code}"
        );
    }
}

/// The host device module maps the version-2 structs and keeps the fallbacks
/// this mirror pins.
///
/// The struct names are part of the ABI the host calls; a leftover `V1` stage
/// struct or a rigid field would be a compile error in the host, but the
/// fallback arms are behaviour that a rename could silently change, so they are
/// pinned in the source text too.
#[test]
fn the_host_device_module_keeps_the_v2_stage_structs_and_fallbacks() {
    let source = code_only(HOST_DEVICE);

    for marker in [
        "abi::MpsKernelParamsV2",
        "abi::MpsFluidStepV2",
        "abi::MpsFluidOutV2",
        "abi::MpsSoftStepV2",
        "abi::MpsSoftOutV2",
    ] {
        assert!(
            source.contains(marker),
            "the host device module no longer builds `{marker}`"
        );
    }
    for stale in [
        "MpsKernelParamsV1",
        "MpsFluidStepV1",
        "MpsFluidOutV1",
        "MpsSoftStepV1",
        "MpsSoftOutV1",
        "MpsRigid",
    ] {
        assert!(
            !source.contains(stale),
            "the host device module still names the removed `{stale}`"
        );
    }

    // The three fallbacks, exactly as this mirror spells them.
    for arm in [
        "abi::PRECISION_F64 => GpuPrecision::F64,",
        "_ => GpuPrecision::F64,",
        "_ => GpuBackend::Vulkan,",
        "_ => DeviceClass::Unknown,",
    ] {
        assert!(
            source.contains(arm),
            "the host device module no longer states `{arm}`"
        );
    }
    assert!(
        !source.contains("GpuPrecision::F32"),
        "the host device mapping still produces an f32 precision, which version 2 has no path for"
    );
    // A library that has nothing to say still describes the kernels it built.
    assert!(
        source.contains("abi::WORKGROUP_SIZE"),
        "the host no longer falls back to the ABI workgroup size"
    );
}
