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

use super::code_only;

/// The uniform block a backend uploads must stay 48 bytes: that is the size the
/// shaders are laid out for, in both the wgpu and the CUDA translation.
///
/// The offsets are pinned as well as the size: a reordering that swapped two
/// same-width fields would keep the size at 48 and silently make every kernel
/// read `h2` where the host wrote `poly6_k`. The order is the one every kernel
/// source in the workspace declares, which the cross-check test below proves.
#[test]
fn the_kernel_parameter_block_keeps_its_device_layout() {
    use core::mem::offset_of;

    assert_eq!(core::mem::size_of::<abi::MpsKernelParamsV1>(), 48);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, h), 0);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, h2), 4);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, poly6_k), 8);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, spiky_k), 12);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, visc_k), 16);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, gas_constant), 20);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, rest_density), 24);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, count), 28);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, coincident_epsilon), 32);
    assert_eq!(offset_of!(abi::MpsKernelParamsV1, pad), 36);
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

// ── Device classes ───────────────────────────────────────────────────────────

/// The class codes are the published `MPS_FLUID_DEVICE_CLASS_*` numbers, and the
/// host maps every one of them onto the matching `DeviceClass`.
///
/// A code that mapped to a different variant would describe the wrong machine:
/// CANN used to report an Ascend NPU as a display GPU and OpenCL used to report
/// a CPU device as an integrated GPU, so the two halves are pinned together.
#[test]
fn the_device_classes_are_the_published_class_constants() {
    use mps_core::rapier::gpu::device::class_of;
    use mps_core::rapier::particle_pipeline as pp;

    assert_eq!(
        abi::DEVICE_CLASS_DISCRETE,
        pp::MPS_FLUID_DEVICE_CLASS_DISCRETE
    );
    assert_eq!(
        abi::DEVICE_CLASS_INTEGRATED,
        pp::MPS_FLUID_DEVICE_CLASS_INTEGRATED
    );
    assert_eq!(
        abi::DEVICE_CLASS_VIRTUAL,
        pp::MPS_FLUID_DEVICE_CLASS_VIRTUAL
    );
    assert_eq!(
        abi::DEVICE_CLASS_SOFTWARE,
        pp::MPS_FLUID_DEVICE_CLASS_SOFTWARE
    );
    assert_eq!(
        abi::DEVICE_CLASS_UNKNOWN,
        pp::MPS_FLUID_DEVICE_CLASS_UNKNOWN
    );

    // The host's table, spelled with the fork's own `Display`: a code that came
    // back as another class would say so in the string.
    for (code, name) in [
        (abi::DEVICE_CLASS_DISCRETE, "discrete gpu"),
        (abi::DEVICE_CLASS_INTEGRATED, "integrated gpu"),
        (abi::DEVICE_CLASS_VIRTUAL, "virtual gpu"),
        (abi::DEVICE_CLASS_SOFTWARE, "software (cpu) adapter"),
        (abi::DEVICE_CLASS_UNKNOWN, "unknown adapter"),
    ] {
        assert_eq!(class_of(code).name(), name, "device class code {code}");
    }

    // A code outside the set - one a newer library may invent - is "the API did
    // not say", never a guess at a specific class.
    for code in [5u32, 6, 255, u32::MAX] {
        assert_eq!(
            class_of(code).name(),
            "unknown adapter",
            "unpublished device class code {code}"
        );
    }
}

/// The four kernel sources a backend compiles, read as text.
///
/// `include_str!` rather than a dependency: the test binary links at most one
/// backend, and what has to agree here is a text fact - a field order, a stride
/// - that no type check can see across the C ABI.
const WGPU_FLUID_KERNEL: &str = include_str!("../../../mps-wgpu/src/fluid_kernel.rs");
const CUDA_KERNELS: &str = include_str!("../../../mps-cuda/src/kernels.rs");
const OPENCL_KERNELS: &str = include_str!("../../../mps-opencl/src/kernels.rs");
const CANN_FLUID_KERNEL: &str = include_str!("../../../mps-cann/kernels/fluid.c");

/// Assert one backend source states the expected contract text.
///
/// `expected` is the ABI value as a string so a failure reads "the file says X,
/// `mps-gpu-abi` says Y" instead of "an assertion failed".
fn assert_source_states(
    file: &str,
    backend: &str,
    source: &str,
    marker: &str,
    constant: &str,
    expected: impl core::fmt::Display,
) {
    let source = code_only(source);
    assert!(
        source.contains(marker),
        "{backend} ({file}) no longer states `{marker}`; mps-gpu-abi::{constant} is {expected}, \
         and a backend that disagrees describes the device wrongly in every report"
    );
}

/// Every backend reports the class its device actually is, per device kind.
///
/// The three native backends hand-copy the class code, which is how CANN came to
/// describe an Ascend NPU as a display GPU and OpenCL a CPU device as an
/// integrated GPU. The table pins each file and each adapter kind; the wgpu row
/// covers its whole `DeviceType` mapping, because the OpenCL CPU answer is
/// deliberately the same code the wgpu backend uses for `DeviceType::Cpu`.
#[test]
fn every_backend_reports_the_class_of_the_device_it_runs_on() {
    // CANN: an Ascend NPU is an accelerator with its own HBM. The ABI has no NPU
    // class, so the source names the discrete code explicitly; the doc there
    // explains why, and the API code (`API_CANN`) still says it is not a GPU.
    assert_source_states(
        "crates/mps-cann/src/device.rs",
        "cann",
        CANN_DEVICE_SOURCE,
        "const CLASS_NPU: u32 = abi::DEVICE_CLASS_DISCRETE;",
        "DEVICE_CLASS_DISCRETE",
        abi::DEVICE_CLASS_DISCRETE,
    );

    // OpenCL: a GPU-class device is an accelerator with its own memory, and a
    // `CL_DEVICE_TYPE_CPU` device is the CPU doing the work - not an integrated
    // GPU.
    assert_source_states(
        "crates/mps-opencl/src/device.rs",
        "opencl (gpu)",
        OPENCL_DEVICE_SOURCE,
        "const CLASS_GPU: u32 = abi::DEVICE_CLASS_DISCRETE;",
        "DEVICE_CLASS_DISCRETE",
        abi::DEVICE_CLASS_DISCRETE,
    );
    assert_source_states(
        "crates/mps-opencl/src/device.rs",
        "opencl (cpu)",
        OPENCL_DEVICE_SOURCE,
        "const CLASS_CPU: u32 = abi::DEVICE_CLASS_SOFTWARE;",
        "DEVICE_CLASS_SOFTWARE",
        abi::DEVICE_CLASS_SOFTWARE,
    );

    // CUDA: every device this backend runs on is a discrete NVIDIA one. The file
    // spells the code as the number (it predates the ABI constants), so the
    // marker is built from the constant and the two cannot drift.
    assert_source_states(
        "crates/mps-cuda/src/device.rs",
        "cuda",
        CUDA_DEVICE_SOURCE,
        &format!(
            "const CLASS_DISCRETE: u32 = {};",
            abi::DEVICE_CLASS_DISCRETE
        ),
        "DEVICE_CLASS_DISCRETE",
        abi::DEVICE_CLASS_DISCRETE,
    );

    // wgpu: one row per `wgpu::DeviceType`, all five mapping onto the ABI's own
    // numbering. The `Cpu` row is the one that makes "software" the correct
    // answer for a CPU device (and therefore for the OpenCL CPU case above).
    for (device_type, class) in [
        ("DiscreteGpu", abi::DEVICE_CLASS_DISCRETE),
        ("IntegratedGpu", abi::DEVICE_CLASS_INTEGRATED),
        ("VirtualGpu", abi::DEVICE_CLASS_VIRTUAL),
        ("Cpu", abi::DEVICE_CLASS_SOFTWARE),
        ("Other", abi::DEVICE_CLASS_UNKNOWN),
    ] {
        assert_source_states(
            "crates/mps-wgpu/src/device.rs",
            "wgpu",
            WGPU_DEVICE_SOURCE,
            &format!("wgpu::DeviceType::{device_type} => {class},"),
            "DEVICE_CLASS_*",
            class,
        );
    }
}

const CANN_DEVICE_SOURCE: &str = include_str!("../../../mps-cann/src/device.rs");
const OPENCL_DEVICE_SOURCE: &str = include_str!("../../../mps-opencl/src/device.rs");
const CUDA_DEVICE_SOURCE: &str = include_str!("../../../mps-cuda/src/device.rs");
const WGPU_DEVICE_SOURCE: &str = include_str!("../../../mps-wgpu/src/device.rs");

// ── Kernel parameter blocks and strides ──────────────────────────────────────

/// The ABI parameter block's named fields, in device order, without the padding.
const PARAM_FIELDS: [&str; 9] = [
    "h",
    "h2",
    "poly6_k",
    "spiky_k",
    "visc_k",
    "gas_constant",
    "rest_density",
    "count",
    "coincident_epsilon",
];

/// The three padding words follow the named fields in every kernel language.
const PARAM_PAD_FIELDS: [&str; 3] = ["pad0", "pad1", "pad2"];

/// Every `header ... }` block of a source, i.e. the body of each declared struct.
fn struct_blocks<'a>(source: &'a str, header: &str) -> Vec<&'a str> {
    source
        .split(header)
        .skip(1)
        .map(|rest| {
            let end = rest
                .find('}')
                .unwrap_or_else(|| panic!("`{header}` is never closed in the source"));
            &rest[..end]
        })
        .collect()
}

/// The field names a struct body declares.
///
/// WGSL writes `name: type`, C writes `type name`; both are reduced to the name.
/// The order is what is compared, because the host uploads fields by position.
fn field_names(block: &str) -> Vec<String> {
    block
        .lines()
        .filter_map(|line| {
            let line = line.trim();
            if line.is_empty() || line.starts_with("//") || line == "{" {
                return None;
            }
            let line = line.trim_end_matches([',', ';']).trim();
            let name = match line.split_once(':') {
                Some((name, _)) => name.trim(),
                None => line.split_whitespace().last()?,
            };
            if name.is_empty() {
                None
            } else {
                Some(name.to_string())
            }
        })
        .collect()
}

/// The parameter block each kernel language declares is the ABI's block.
///
/// This is the cross-check the file used to lack: the contract test only asserted
/// the ABI against itself, so a kernel that declared its fields in another order
/// (or padded to 64 bytes) read another field's bytes and nothing failed until a
/// machine with a device ran a step. Each failure names the file and the field
/// position, not just "assertion failed".
#[test]
fn every_kernel_parameter_block_is_the_abi_parameter_block() {
    let cann_fluid = code_only(CANN_FLUID_KERNEL);
    // The ABI side first: the offsets the kernels must match are pinned above.
    // A language that declares the block with the wrong number of fields would
    // silently read the next buffer's bytes.
    for (language, file, header, source) in [
        (
            "wgsl",
            "crates/mps-wgpu/src/fluid_kernel.rs",
            "struct Params {",
            WGPU_FLUID_KERNEL,
        ),
        (
            "cuda",
            "crates/mps-cuda/src/kernels.rs",
            "struct FluidParams {",
            CUDA_KERNELS,
        ),
        (
            "opencl",
            "crates/mps-opencl/src/kernels.rs",
            "typedef struct {",
            OPENCL_KERNELS,
        ),
    ] {
        let source = code_only(source);
        let blocks = struct_blocks(&source, header);
        assert!(
            !blocks.is_empty(),
            "{language} ({file}) no longer declares `{header}`; the ABI parameter block is \
             {} fields in the order {PARAM_FIELDS:?} followed by {PARAM_PAD_FIELDS:?}",
            PARAM_FIELDS.len() + PARAM_PAD_FIELDS.len(),
        );
        let expected: Vec<String> = PARAM_FIELDS
            .iter()
            .chain(PARAM_PAD_FIELDS.iter())
            .map(|field| (*field).to_string())
            .collect();
        for block in blocks {
            let names = field_names(block);
            assert_eq!(
                names, expected,
                "{language} ({file}) declares the parameter block as {names:?}; the ABI block is \
                 {expected:?}"
            );
        }
    }

    // CANN passes the block as scalar arguments (there is no uniform struct in
    // Ascend C here), so the order is the kernel signature's. Every pass takes
    // the subset of the block it reads, in the ABI's order.
    for (pass, expected) in [
        (
            "mps_fluid_gather",
            "extern \"C\" __global__ __aicore__ void mps_fluid_gather(\n    const uint32_t count,\n    const float h2,",
        ),
        (
            "mps_fluid_density",
            "extern \"C\" __global__ __aicore__ void mps_fluid_density(\n    const uint32_t count,\n    const float h2,\n    const float poly6_k,\n    const float gas_constant,\n    const float rest_density,",
        ),
        (
            "mps_fluid_force",
            "extern \"C\" __global__ __aicore__ void mps_fluid_force(\n    const uint32_t count,\n    const float h,\n    const float h2,\n    const float spiky_k,\n    const float visc_k,\n    const float coincident_epsilon,",
        ),
    ] {
        assert!(
            cann_fluid.contains(expected),
            "cann (crates/mps-cann/kernels/fluid.c): {pass} no longer takes the ABI parameter \
             fields in order:\n{expected}"
        );
    }
}

/// The strides every kernel indexes with are the ABI's layout constants.
///
/// Four hand-written kernel sources used to be the only statement of these
/// numbers; the fifth copy is `mps-gpu-abi`, and this is what makes a change on
/// one side a test failure instead of a device-only misread.
#[test]
fn every_kernel_stride_is_the_abi_layout_constant() {
    // The four fluid kernels index the cell table by `count * 28` words.
    assert_source_states(
        "crates/mps-wgpu/src/fluid_kernel.rs",
        "wgsl",
        WGPU_FLUID_KERNEL,
        &format!("const NEIGHBOR_CELLS: u32 = {}u;", abi::NEIGHBOR_CELLS),
        "NEIGHBOR_CELLS",
        abi::NEIGHBOR_CELLS,
    );
    assert_source_states(
        "crates/mps-wgpu/src/fluid_kernel.rs",
        "wgsl",
        WGPU_FLUID_KERNEL,
        "let base = i * (NEIGHBOR_CELLS + 1u);",
        "CELLS_STRIDE",
        abi::CELLS_STRIDE,
    );
    for (file, backend, source) in [
        ("crates/mps-cuda/src/kernels.rs", "cuda", CUDA_KERNELS),
        ("crates/mps-opencl/src/kernels.rs", "opencl", OPENCL_KERNELS),
    ] {
        assert_source_states(
            file,
            backend,
            source,
            &format!("#define NEIGHBOR_CELLS {}u", abi::NEIGHBOR_CELLS),
            "NEIGHBOR_CELLS",
            abi::NEIGHBOR_CELLS,
        );
        // The per-particle cell table is the 27 neighbours plus one pad word; a
        // kernel that multiplied by 27 alone would read the pad as a cell slot.
        assert_source_states(
            file,
            backend,
            source,
            "base = i * (NEIGHBOR_CELLS + 1u);",
            "CELLS_STRIDE",
            abi::CELLS_STRIDE,
        );
    }
    // CANN names both numbers itself, so both are pinned.
    assert_source_states(
        "crates/mps-cann/kernels/fluid.c",
        "cann",
        CANN_FLUID_KERNEL,
        &format!("#define MPS_NEIGHBOR_CELLS {}u", abi::NEIGHBOR_CELLS),
        "NEIGHBOR_CELLS",
        abi::NEIGHBOR_CELLS,
    );
    assert_source_states(
        "crates/mps-cann/kernels/fluid.c",
        "cann",
        CANN_FLUID_KERNEL,
        &format!("#define MPS_CELLS_STRIDE {}u", abi::CELLS_STRIDE),
        "CELLS_STRIDE",
        abi::CELLS_STRIDE,
    );
    assert_source_states(
        "crates/mps-cann/kernels/fluid.c",
        "cann",
        CANN_FLUID_KERNEL,
        "const uint32_t base = i * MPS_CELLS_STRIDE;",
        "CELLS_STRIDE",
        abi::CELLS_STRIDE,
    );

    // The fluid output is three `vec4` rows per particle; `FLUID_OUT_REALS` counts
    // reals, so the row count is that divided by four.
    assert_eq!(abi::FLUID_OUT_REALS % 4, 0);
    let out_rows = abi::FLUID_OUT_REALS / 4;
    assert_source_states(
        "crates/mps-wgpu/src/fluid_kernel.rs",
        "wgsl",
        WGPU_FLUID_KERNEL,
        &format!("const OUT_STRIDE: usize = {out_rows};"),
        "FLUID_OUT_REALS / 4",
        out_rows,
    );
    for (file, backend, source) in [
        ("crates/mps-cuda/src/kernels.rs", "cuda", CUDA_KERNELS),
        ("crates/mps-opencl/src/kernels.rs", "opencl", OPENCL_KERNELS),
    ] {
        assert_source_states(
            file,
            backend,
            source,
            &format!("base = i * {out_rows}u;"),
            "FLUID_OUT_REALS / 4",
            out_rows,
        );
    }
    assert_source_states(
        "crates/mps-cann/kernels/fluid.c",
        "cann",
        CANN_FLUID_KERNEL,
        &format!("#define MPS_OUT_ROWS {out_rows}u"),
        "FLUID_OUT_REALS / 4",
        out_rows,
    );
    assert_source_states(
        "crates/mps-cann/kernels/fluid.c",
        "cann",
        CANN_FLUID_KERNEL,
        "const uint32_t base = i * MPS_OUT_ROWS;",
        "FLUID_OUT_REALS / 4",
        out_rows,
    );

    // The density buffer is one `vec4` per particle, i.e. four reals.
    let rho_reals = abi::FLUID_RHO_REALS;
    assert_source_states(
        "crates/mps-wgpu/src/fluid_kernel.rs",
        "wgsl",
        WGPU_FLUID_KERNEL,
        "rho_pres: array<vec4<f32>>;",
        "FLUID_RHO_REALS",
        rho_reals,
    );
    for (file, backend, source, marker) in [
        (
            "crates/mps-cuda/src/kernels.rs",
            "cuda",
            CUDA_KERNELS,
            "Vec4 *__restrict__ rho_pres",
        ),
        (
            "crates/mps-opencl/src/kernels.rs",
            "opencl",
            OPENCL_KERNELS,
            "__global float4 *rho_pres",
        ),
    ] {
        assert_source_states(file, backend, source, marker, "FLUID_RHO_REALS", rho_reals);
    }
    assert_source_states(
        "crates/mps-cann/kernels/fluid.c",
        "cann",
        CANN_FLUID_KERNEL,
        &format!("density[i * {rho_reals}u]"),
        "FLUID_RHO_REALS",
        rho_reals,
    );

    // The soft stage stores one `vec4` row per particle.
    let soft_reals = abi::SOFT_POSITION_REALS;
    for (file, backend, source, marker) in [
        (
            "crates/mps-cuda/src/kernels.rs",
            "cuda",
            CUDA_KERNELS,
            "const Vec4 *__restrict__ positions,",
        ),
        (
            "crates/mps-opencl/src/kernels.rs",
            "opencl",
            OPENCL_KERNELS,
            "__global float4 *positions",
        ),
    ] {
        assert_source_states(
            file,
            backend,
            source,
            marker,
            "SOFT_POSITION_REALS",
            soft_reals,
        );
    }

    // The rigid stage stores six `vec4` rows per body and four per contact point.
    for (file, backend, source) in [
        ("crates/mps-cuda/src/kernels.rs", "cuda", CUDA_KERNELS),
        ("crates/mps-opencl/src/kernels.rs", "opencl", OPENCL_KERNELS),
    ] {
        assert_source_states(
            file,
            backend,
            source,
            &format!("#define BODY_STRIDE {}u", abi::RIGID_BODY_ROWS),
            "RIGID_BODY_ROWS",
            abi::RIGID_BODY_ROWS,
        );
        assert_source_states(
            file,
            backend,
            source,
            &format!("#define POINT_GEO_STRIDE {}u", abi::RIGID_POINT_ROWS),
            "RIGID_POINT_ROWS",
            abi::RIGID_POINT_ROWS,
        );
    }
}
