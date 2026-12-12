//! The numbers the host and a backend agree on without sharing a type.
//!
//! Every one of these is load-bearing: a stride that differs by one word makes a
//! backend read the neighbour table as positions, and a status code that differs
//! by one turns "the device was lost" into "no adapter" in a user's report. They
//! are pinned here so a change is a test failure instead of a silent mismatch
//! that only shows up on a machine with a GPU.

use mps_core::rapier::particle_pipeline::{
    MPS_FLUID_GPU_OK, MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE,
    MPS_FLUID_GPU_UNAVAILABLE_BUDGET_EXCEEDED, MPS_FLUID_GPU_UNAVAILABLE_DEVICE_LOST,
    MPS_FLUID_GPU_UNAVAILABLE_DISABLED, MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED,
    MPS_FLUID_GPU_UNAVAILABLE_INIT_FAILED, MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING,
    MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER, MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH,
    MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES,
};
use mps_core::rapier::soft_pipeline::{
    MPS_SOFT_PIPELINE_GPU_OK, MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_NO_ADAPTER,
};
use mps_gpu_abi as abi;

/// The uniform block a backend uploads must stay 48 bytes: that is the size the
/// shaders are laid out for, in both the wgpu and the CUDA translation.
#[test]
fn the_kernel_parameter_block_keeps_its_device_layout() {
    assert_eq!(core::mem::size_of::<abi::MpsKernelParamsV1>(), 48);
}

/// The strides a backend indexes with, pinned to the values the kernels use.
#[test]
fn the_flat_layout_constants_are_the_kernel_strides() {
    assert_eq!(abi::NEIGHBOR_CELLS, 27);
    // The 27 neighbour slots plus one pad word per particle.
    assert_eq!(abi::CELLS_STRIDE, abi::NEIGHBOR_CELLS + 1);
    assert_eq!(abi::CELLS_STRIDE, 28);
    // Three `vec4` lanes per particle: pressure force with the neighbour count,
    // viscosity, centroid.
    assert_eq!(abi::FLUID_OUT_REALS, 12);
    assert_eq!(abi::FLUID_RHO_REALS, 4);
    assert_eq!(abi::SOFT_POSITION_REALS, 4);
    assert_eq!(abi::RIGID_BODY_ROWS, 6);
    assert_eq!(abi::RIGID_POINT_ROWS, 4);
    assert_eq!(abi::WORKGROUP_SIZE, 64);
}

/// The ABI's status codes are the published reason codes: the host maps one onto
/// the other by a cast, so a mismatch here would mislabel every failure.
#[test]
fn the_abi_status_codes_are_the_published_reason_codes() {
    assert_eq!(abi::STATUS_OK, MPS_FLUID_GPU_OK as i32);
    assert_eq!(
        abi::STATUS_DISABLED,
        MPS_FLUID_GPU_UNAVAILABLE_DISABLED as i32
    );
    assert_eq!(
        abi::STATUS_FEATURE_NOT_ENABLED,
        MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED as i32
    );
    assert_eq!(
        abi::STATUS_NO_ADAPTER,
        MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER as i32
    );
    assert_eq!(
        abi::STATUS_PRECISION_MISMATCH,
        MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH as i32
    );
    assert_eq!(
        abi::STATUS_INIT_FAILED,
        MPS_FLUID_GPU_UNAVAILABLE_INIT_FAILED as i32
    );
    assert_eq!(
        abi::STATUS_DEVICE_LOST,
        MPS_FLUID_GPU_UNAVAILABLE_DEVICE_LOST as i32
    );
    assert_eq!(
        abi::STATUS_TOO_FEW,
        MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES as i32
    );
    assert_eq!(
        abi::STATUS_BUDGET_EXCEEDED,
        MPS_FLUID_GPU_UNAVAILABLE_BUDGET_EXCEEDED as i32
    );
    // The two codes the loadable-library design added.
    assert_eq!(abi::STATUS_LIBRARY_MISSING, 10);
    assert_eq!(
        abi::STATUS_LIBRARY_MISSING,
        MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING as i32
    );
    assert_eq!(abi::STATUS_BACKEND_UNAVAILABLE, 11);
    assert_eq!(
        abi::STATUS_BACKEND_UNAVAILABLE,
        MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE as i32
    );
    // The soft pipeline publishes the same numbering, so one loader serves both.
    assert_eq!(abi::STATUS_OK, MPS_SOFT_PIPELINE_GPU_OK as i32);
    assert_eq!(
        abi::STATUS_NO_ADAPTER,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_NO_ADAPTER as i32
    );
    assert_eq!(
        abi::STATUS_LIBRARY_MISSING,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING as i32
    );
}

/// Text crosses as a fixed, `NUL`-terminated buffer; a backend that overran it
/// would corrupt the host's struct.
#[test]
fn the_text_fields_truncate_and_stay_terminated() {
    let mut field = [0xAA_u8; 8];
    abi::write_text(&mut field, "abcdefghij");
    assert_eq!(field[7], 0, "the last byte is always the terminator");
    assert_eq!(abi::read_text(&field), "abcdefg");

    let mut small = [0_u8; 4];
    abi::write_text(&mut small, "ab");
    assert_eq!(abi::read_text(&small), "ab");

    // A buffer of one byte can only hold the terminator, and that is valid.
    let mut single = [0xAA_u8; 1];
    abi::write_text(&mut single, "x");
    assert_eq!(single[0], 0);
}

/// The two-call message protocol: a zero capacity asks for the length, a real
/// one copies, and a null buffer with a real capacity is refused rather than
/// dereferenced.
#[test]
fn the_message_copy_follows_the_two_call_protocol() {
    let message = "the gpu library is not there";
    let needed = abi::copy_message(message, core::ptr::null_mut(), 0);
    assert_eq!(needed as usize, message.len() + 1);

    let mut buf = vec![0_u8; needed as usize];
    assert_eq!(
        abi::copy_message(message, buf.as_mut_ptr(), buf.len()),
        needed
    );
    assert_eq!(abi::read_text(&buf), message);

    assert_eq!(
        abi::copy_message(message, core::ptr::null_mut(), 16),
        -1,
        "a null buffer with room is a caller bug, not a silent success"
    );
}

/// The API codes a backend reports in `MpsGpuInfoV1::backend` are the published
/// `MPS_FLUID_GPU_API_*` values: a report that disagreed with the host's own
/// `GpuBackend` would name the wrong API to a user.
#[test]
fn the_api_codes_are_the_published_api_constants() {
    use mps_core::rapier::particle_pipeline as pp;
    assert_eq!(abi::API_VULKAN, pp::MPS_FLUID_GPU_API_VULKAN);
    assert_eq!(abi::API_DX12, pp::MPS_FLUID_GPU_API_DX12);
    assert_eq!(abi::API_METAL, pp::MPS_FLUID_GPU_API_METAL);
    assert_eq!(abi::API_GL, pp::MPS_FLUID_GPU_API_OPENGL);
    assert_eq!(abi::API_CUDA, pp::MPS_FLUID_GPU_API_CUDA);
    assert_eq!(abi::API_CANN, pp::MPS_FLUID_GPU_API_CANN);
    assert_eq!(abi::API_OPENCL, pp::MPS_FLUID_GPU_API_OPENCL);
    // The two accelerator stacks are distinct codes, and neither is the
    // portability layer's.
    assert_ne!(abi::API_CANN, abi::API_VULKAN);
    assert_ne!(abi::API_OPENCL, abi::API_CUDA);
}

/// The library name stems are the contract with the dispatcher: it builds the
/// platform file name from them, so a rename has to be a decision, not a typo.
#[test]
fn the_backend_library_stems_are_stable() {
    assert_eq!(abi::NAME_DISPATCHER, "mps-gpu");
    assert_eq!(abi::NAME_WGPU, "mps-wgpu");
    assert_eq!(abi::NAME_CUDA, "mps-cuda");
    assert_eq!(abi::NAME_CANN, "mps-cann");
    assert_eq!(abi::NAME_OPENCL, "mps-opencl");
}

/// The CUDA driver's result classification (POA s208): one event, one status.
///
/// The host latches a device unhealthy on a *loss* (`STATUS_DEVICE_LOST`, and
/// `STATUS_INTERNAL` which it maps onto the same reason) and keeps it alive on a
/// budget, so the classification is behaviour: a grow that could not reserve the
/// bytes must answer a budget - the device is alive and a smaller step still
/// runs - while only a device that stopped existing answers a loss. A code the
/// table does not name therefore answers a budget too: it has no evidence behind
/// "the device is gone", and a loss closes the device for the rest of the
/// process. This pins the table row by row without a GPU.
#[test]
fn the_cuda_result_classification_separates_budget_from_loss() {
    use mps_cuda::{RESULT_STATUS, status_of};

    // Success is not a failure. An unnamed code is answered as a budget - the
    // only class the host keeps the device for - and never as a loss.
    assert_eq!(status_of(0), abi::STATUS_OK);
    assert_eq!(status_of(802), abi::STATUS_BUDGET_EXCEEDED);
    assert_ne!(status_of(802), abi::STATUS_DEVICE_LOST);
    assert_ne!(status_of(802), abi::STATUS_INTERNAL);

    // Every classified code answers exactly the status the table names.
    for (code, status) in RESULT_STATUS {
        assert_eq!(status_of(*code), *status, "result code {code}");
    }

    // All three answers are represented, so a later edit that maps the whole
    // table onto one class fails here instead of latching a live device.
    let answers: std::collections::BTreeSet<i32> =
        RESULT_STATUS.iter().map(|(_, status)| *status).collect();
    assert!(answers.contains(&abi::STATUS_BUDGET_EXCEEDED));
    assert!(answers.contains(&abi::STATUS_INIT_FAILED));
    assert!(answers.contains(&abi::STATUS_DEVICE_LOST));
}

/// The host's API-code mapping covers every code the contract publishes.
///
/// A report that answered "Vulkan" for a CANN or OpenCL device names the wrong
/// accelerator stack to a user, and the two Huawei backends are exactly the codes
/// the mapping used to miss (`API_CANN = 5`, `API_OPENCL = 6`). The fork has a
/// variant per code, so nothing here may fall through to the portable default.
#[test]
fn the_host_maps_every_published_api_code_to_its_own_backend() {
    use mps_core::rapier::gpu::device::backend_of;

    // The fork names every variant itself, so the Display impl is a second,
    // independent statement of the mapping - and the strings below are exactly
    // what a report prints.
    assert_eq!(backend_of(abi::API_VULKAN).to_string(), "Vulkan");
    assert_eq!(backend_of(abi::API_DX12).to_string(), "DX12");
    assert_eq!(backend_of(abi::API_METAL).to_string(), "Metal");
    assert_eq!(backend_of(abi::API_GL).to_string(), "OpenGL");
    assert_eq!(backend_of(abi::API_CUDA).to_string(), "CUDA");
    assert_eq!(backend_of(abi::API_CANN).to_string(), "CANN");
    assert_eq!(backend_of(abi::API_OPENCL).to_string(), "OpenCL");

    // The two accelerator stacks are not the portability layer, and they are not
    // each other: a missing arm would silently answer Vulkan for both, which is
    // the defect this pins.
    assert_ne!(backend_of(abi::API_CANN), backend_of(abi::API_VULKAN));
    assert_ne!(backend_of(abi::API_OPENCL), backend_of(abi::API_VULKAN));
    assert_ne!(backend_of(abi::API_CANN), backend_of(abi::API_CUDA));
    assert_ne!(backend_of(abi::API_OPENCL), backend_of(abi::API_CUDA));
    assert_ne!(backend_of(abi::API_CANN), backend_of(abi::API_OPENCL));
}

/// The precision codes are the published ones, and the default is `f32`.
///
/// `MpsGpuInfoV1::precision` used to be written as a bare `0` by every backend and
/// the host compared it against a bare `1`, so "the device computes in f64" was
/// unreachable and the word `f64` in the ABI had no constant behind it.
#[test]
fn the_precision_codes_are_the_published_precision_constants() {
    use mps_core::rapier::particle_pipeline as pp;

    assert_eq!(abi::PRECISION_F32, pp::MPS_FLUID_PRECISION_F32);
    assert_eq!(abi::PRECISION_F64, pp::MPS_FLUID_PRECISION_F64);
    assert_ne!(abi::PRECISION_F32, abi::PRECISION_F64);

    // A backend that describes nothing still describes a stock `f32` device.
    assert_eq!(abi::MpsGpuInfoV1::default().precision, abi::PRECISION_F32);
}
