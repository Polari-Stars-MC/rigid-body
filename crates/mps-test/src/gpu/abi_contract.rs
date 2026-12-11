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
/// The host latches a device unhealthy on `STATUS_DEVICE_LOST` and keeps it
/// healthy on anything else, so the classification is behaviour: a grow that
/// could not reserve the bytes must answer a budget - the device is alive and
/// a smaller step still runs - while only a device that stopped existing
/// answers a loss. This pins the table row by row without a GPU.
#[test]
fn the_cuda_result_classification_separates_budget_from_loss() {
    use mps_cuda::{RESULT_STATUS, status_of};

    // Success is not a failure, and an unnamed code keeps the conservative
    // answer rather than inventing one.
    assert_eq!(status_of(0), abi::STATUS_OK);
    assert_eq!(status_of(802), abi::STATUS_DEVICE_LOST);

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
