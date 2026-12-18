//! The numbers the host and a backend agree on without sharing a type.
//!
//! Every one of these is load-bearing: a stride that differs by one word makes a
//! backend read the neighbour table as positions, and a status code that differs
//! by one turns "the device was lost" into "no adapter" in a user's report. They
//! are pinned here so a change is a test failure instead of a silent mismatch
//! that only shows up on a machine with a GPU.
//!
//! This is version 2 of the contract: `f64` end to end, eleven device symbols,
//! and no rigid contact stage. The parameter block is 80 bytes because every
//! coefficient is now an `f64`, and the stage structs carry `f64` pointers, so
//! the three `f32` kernel languages the old tests cross-checked no longer exist.

use core::mem::{offset_of, size_of};

use mps_core::rapier::gpu::device::{backend_of, class_of};
use mps_core::rapier::particle_pipeline::{
    MPS_FLUID_GPU_OK, MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE,
    MPS_FLUID_GPU_UNAVAILABLE_BUDGET_EXCEEDED, MPS_FLUID_GPU_UNAVAILABLE_DEVICE_LOST,
    MPS_FLUID_GPU_UNAVAILABLE_DISABLED, MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED,
    MPS_FLUID_GPU_UNAVAILABLE_INIT_FAILED, MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING,
    MPS_FLUID_GPU_UNAVAILABLE_NO_ADAPTER, MPS_FLUID_GPU_UNAVAILABLE_PRECISION_MISMATCH,
    MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES, MPS_FLUID_GPU_UNAVAILABLE_UNSUPPORTED_PLATFORM,
};
use mps_core::rapier::soft_pipeline::{
    MPS_SOFT_PIPELINE_GPU_OK, MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BUDGET_EXCEEDED,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DEVICE_LOST, MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DISABLED,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_INIT_FAILED,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_NO_ADAPTER,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_PRECISION_MISMATCH,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_TOO_FEW_EDGES,
    MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_UNSUPPORTED_PLATFORM,
};
use mps_gpu_abi as abi;

// ── Version and symbols ──────────────────────────────────────────────────────

/// The contract is version 2, the `f64` contract, and it is named by the two
/// backend stems the dispatcher searches for.
#[test]
fn the_contract_is_version_two_and_names_both_backends() {
    assert_eq!(abi::ABI_VERSION, 2);
    assert_eq!(abi::NAME_DISPATCHER, "mps-gpu");
    assert_eq!(abi::NAME_VULKAN, "mps-vulkan");
    assert_eq!(abi::NAME_CANN, "mps-cann");

    // Version 2 removed the rigid contact symbol and suffixed the two remaining
    // stage entries. A stale v1 library is refused by the version check, so the
    // names below are the whole device surface.
    assert_eq!(abi::SYM_FLUID_STEP, "mps_gpu_fluid_step_v2");
    assert_eq!(abi::SYM_SOFT_STEP, "mps_gpu_soft_step_v2");
    assert!(
        !abi::DEVICE_SYMBOLS
            .iter()
            .any(|symbol| symbol.contains("rigid")),
        "the rigid contact stage is gone in version 2: no device symbol may name it"
    );
}

/// The eleven device symbols, in order, and the two dispatcher-only symbols.
#[test]
fn the_device_symbol_set_is_eleven_names() {
    assert_eq!(abi::DEVICE_SYMBOLS.len(), 11);
    assert_eq!(
        abi::DEVICE_SYMBOLS,
        [
            abi::SYM_ABI_VERSION,
            abi::SYM_PROBE,
            abi::SYM_RETAIN,
            abi::SYM_RELEASE,
            abi::SYM_INFO,
            abi::SYM_HEALTHY,
            abi::SYM_LAST_ERROR,
            abi::SYM_FLUID_STEP,
            abi::SYM_SOFT_STEP,
            abi::SYM_BACKEND_NAME,
            abi::SYM_BACKEND_COUNT,
        ],
        "the order is the documented contract, so an insertion or rename is a \
         failure even when the count stays at eleven"
    );
    // A duplicated name would leave the loader with a hole while the length still
    // reads eleven.
    for (index, symbol) in abi::DEVICE_SYMBOLS.iter().enumerate() {
        assert!(
            !abi::DEVICE_SYMBOLS[..index].contains(symbol),
            "`{symbol}` appears twice in DEVICE_SYMBOLS"
        );
    }

    assert_eq!(
        abi::DISPATCHER_SYMBOLS,
        [abi::SYM_BACKEND_AT, abi::SYM_SELECT_BACKEND]
    );
    for symbol in abi::DISPATCHER_SYMBOLS {
        assert!(
            !abi::DEVICE_SYMBOLS.contains(&symbol),
            "`{symbol}` is dispatcher-only and must not be required from a backend"
        );
    }
}

// ── The parameter block and the stage structs ────────────────────────────────

/// The uniform block a backend uploads stays 80 bytes: seven `f64`
/// coefficients, the particle count and its pad, the coincident epsilon and two
/// trailing pad words.
///
/// The offsets are pinned as well as the size: a reordering that swapped two
/// same-width fields would keep the size at 80 and silently make every kernel
/// read `h2` where the host wrote `poly6_k`. The explicit pads keep the `std140`
/// stride a multiple of 16 for `bytemuck`.
#[test]
fn the_kernel_parameter_block_keeps_its_device_layout() {
    assert_eq!(size_of::<abi::MpsKernelParamsV2>(), 80);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, h), 0);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, h2), 8);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, poly6_k), 16);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, spiky_k), 24);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, visc_k), 32);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, gas_constant), 40);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, rest_density), 48);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, count), 56);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, pad0), 60);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, coincident_epsilon), 64);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, pad1), 72);
    assert_eq!(offset_of!(abi::MpsKernelParamsV2, pad2), 76);

    // Version 2 computes in the host's own precision, so every coefficient is a
    // real `f64`; `count` and the three pads stay `u32`.
    let params: abi::MpsKernelParamsV2 = unsafe { core::mem::zeroed() };
    let _: f64 = params.h;
    let _: f64 = params.coincident_epsilon;
    let _: u32 = params.count;
    let _: u32 = params.pad0;
    let _: u32 = params.pad1;
    let _: u32 = params.pad2;
}

/// The four stage structs carry `f64` pointers and the ABI's `u32` header.
///
/// The field types are asserted at compile time (a `*const f32` would not
/// type-check against `*const f64`), and the offsets and sizes are derived from
/// the pointer width, so the test pins the layout on every target rather than
/// only on 64-bit ones.
#[test]
fn the_stage_structs_carry_f64_pointers() {
    let pointer = size_of::<*const f64>();
    assert_eq!(size_of::<*mut f64>(), pointer);

    // ── The fluid pair stage's input ────────────────────────────────────────
    let fluid: abi::MpsFluidStepV2 = unsafe { core::mem::zeroed() };
    let _: u32 = fluid.count;
    let _: u32 = fluid.cells_stride;
    let _: u32 = fluid.bucket_total;
    let _: u32 = fluid.cell_count;
    let _: *const f64 = fluid.pos_mass;
    let _: *const f64 = fluid.vel;
    let _: *const u32 = fluid.cells;
    let _: *const u32 = fluid.offsets;
    let _: *const u32 = fluid.cell_starts;
    let _: abi::MpsKernelParamsV2 = fluid.params;
    assert_eq!(offset_of!(abi::MpsFluidStepV2, pos_mass), 16);
    assert_eq!(offset_of!(abi::MpsFluidStepV2, vel), 16 + pointer);
    assert_eq!(offset_of!(abi::MpsFluidStepV2, cells), 16 + 2 * pointer);
    assert_eq!(offset_of!(abi::MpsFluidStepV2, offsets), 16 + 3 * pointer);
    assert_eq!(
        offset_of!(abi::MpsFluidStepV2, cell_starts),
        16 + 4 * pointer
    );
    assert_eq!(offset_of!(abi::MpsFluidStepV2, params), 16 + 5 * pointer);
    assert_eq!(
        size_of::<abi::MpsFluidStepV2>(),
        16 + 5 * pointer + size_of::<abi::MpsKernelParamsV2>()
    );

    // ── The fluid pair stage's output ───────────────────────────────────────
    let fluid_out: abi::MpsFluidOutV2 = unsafe { core::mem::zeroed() };
    let _: *mut f64 = fluid_out.rho_pres;
    let _: *mut f64 = fluid_out.acc;
    assert_eq!(offset_of!(abi::MpsFluidOutV2, rho_pres), 0);
    assert_eq!(offset_of!(abi::MpsFluidOutV2, acc), pointer);
    assert_eq!(size_of::<abi::MpsFluidOutV2>(), 2 * pointer);

    // ── The soft strain limiter's input ────────────────────────────────────
    let soft: abi::MpsSoftStepV2 = unsafe { core::mem::zeroed() };
    let _: u32 = soft.particle_count;
    let _: u32 = soft.edge_count;
    let _: u32 = soft.incidence_count;
    let _: u32 = soft.iterations;
    let _: f64 = soft.omega;
    let _: f64 = soft.limit;
    let _: *const f64 = soft.positions;
    let _: *const f64 = soft.inv_mass;
    let _: *const u32 = soft.edge_ends;
    let _: *const f64 = soft.edge_rest;
    let _: *const u32 = soft.incidence_starts;
    let _: *const u32 = soft.incidence_entries;
    assert_eq!(offset_of!(abi::MpsSoftStepV2, omega), 16);
    assert_eq!(offset_of!(abi::MpsSoftStepV2, limit), 24);
    assert_eq!(offset_of!(abi::MpsSoftStepV2, positions), 32);
    assert_eq!(offset_of!(abi::MpsSoftStepV2, inv_mass), 32 + pointer);
    assert_eq!(offset_of!(abi::MpsSoftStepV2, edge_ends), 32 + 2 * pointer);
    assert_eq!(offset_of!(abi::MpsSoftStepV2, edge_rest), 32 + 3 * pointer);
    assert_eq!(
        offset_of!(abi::MpsSoftStepV2, incidence_starts),
        32 + 4 * pointer
    );
    assert_eq!(
        offset_of!(abi::MpsSoftStepV2, incidence_entries),
        32 + 5 * pointer
    );
    assert_eq!(size_of::<abi::MpsSoftStepV2>(), 32 + 6 * pointer);

    // ── The soft strain limiter's output ───────────────────────────────────
    let soft_out: abi::MpsSoftOutV2 = unsafe { core::mem::zeroed() };
    let _: *mut f64 = soft_out.positions;
    assert_eq!(offset_of!(abi::MpsSoftOutV2, positions), 0);
    assert_eq!(size_of::<abi::MpsSoftOutV2>(), pointer);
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
    assert_eq!(abi::WORKGROUP_SIZE, 64);
}

// ── Status codes ─────────────────────────────────────────────────────────────

/// The ABI's status codes are the published reason codes, and the numbering is
/// total from `0` to `13`.
///
/// The host maps a status onto a pipeline reason by a single cast, so a mismatch
/// here would mislabel every failure. Version 2 adds no code and retires none:
/// `5` now means "no adapter can execute the 64-bit kernels" and is the honest
/// answer on a machine whose only adapters are `f32`-capable.
#[test]
fn the_abi_status_codes_are_the_published_reason_codes() {
    // The whole numbering, including the two host-side codes the pipelines do not
    // publish.
    assert_eq!(abi::STATUS_OK, 0);
    assert_eq!(abi::STATUS_DISABLED, 1);
    assert_eq!(abi::STATUS_FEATURE_NOT_ENABLED, 2);
    assert_eq!(abi::STATUS_NO_ADAPTER, 3);
    assert_eq!(abi::STATUS_UNSUPPORTED_PLATFORM, 4);
    assert_eq!(abi::STATUS_PRECISION_MISMATCH, 5);
    assert_eq!(abi::STATUS_INIT_FAILED, 6);
    assert_eq!(abi::STATUS_DEVICE_LOST, 7);
    assert_eq!(abi::STATUS_TOO_FEW, 8);
    assert_eq!(abi::STATUS_BUDGET_EXCEEDED, 9);
    assert_eq!(abi::STATUS_LIBRARY_MISSING, 10);
    assert_eq!(abi::STATUS_BACKEND_UNAVAILABLE, 11);
    assert_eq!(abi::STATUS_INVALID_ARGUMENT, 12);
    assert_eq!(abi::STATUS_INTERNAL, 13);

    // The fluid pipeline's published table.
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
        abi::STATUS_UNSUPPORTED_PLATFORM,
        MPS_FLUID_GPU_UNAVAILABLE_UNSUPPORTED_PLATFORM as i32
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
    assert_eq!(
        abi::STATUS_LIBRARY_MISSING,
        MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING as i32
    );
    assert_eq!(
        abi::STATUS_BACKEND_UNAVAILABLE,
        MPS_FLUID_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE as i32
    );

    // The soft pipeline publishes the same numbering (its `8` names edges rather
    // than particles), so one loader serves both.
    assert_eq!(abi::STATUS_OK, MPS_SOFT_PIPELINE_GPU_OK as i32);
    assert_eq!(
        abi::STATUS_DISABLED,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DISABLED as i32
    );
    assert_eq!(
        abi::STATUS_FEATURE_NOT_ENABLED,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED as i32
    );
    assert_eq!(
        abi::STATUS_NO_ADAPTER,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_NO_ADAPTER as i32
    );
    assert_eq!(
        abi::STATUS_UNSUPPORTED_PLATFORM,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_UNSUPPORTED_PLATFORM as i32
    );
    assert_eq!(
        abi::STATUS_PRECISION_MISMATCH,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_PRECISION_MISMATCH as i32
    );
    assert_eq!(
        abi::STATUS_INIT_FAILED,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_INIT_FAILED as i32
    );
    assert_eq!(
        abi::STATUS_DEVICE_LOST,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_DEVICE_LOST as i32
    );
    assert_eq!(
        abi::STATUS_TOO_FEW,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_TOO_FEW_EDGES as i32
    );
    assert_eq!(
        abi::STATUS_BUDGET_EXCEEDED,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BUDGET_EXCEEDED as i32
    );
    assert_eq!(
        abi::STATUS_LIBRARY_MISSING,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING as i32
    );
    assert_eq!(
        abi::STATUS_BACKEND_UNAVAILABLE,
        MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_BACKEND_UNAVAILABLE as i32
    );
}

// ── Text and message helpers ─────────────────────────────────────────────────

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

// ── API, precision and device-class codes ────────────────────────────────────

/// The API codes a backend reports in `MpsGpuInfoV1::backend` are the published
/// `MPS_FLUID_GPU_API_*` values and the fixed numbering `0..=6`.
///
/// Only Vulkan is reported by a version-2 backend; the other six codes stay
/// published because the host's `GpuBackend` enum and its report table still name
/// them.
#[test]
fn the_api_codes_are_the_published_api_constants() {
    use mps_core::rapier::particle_pipeline as pp;

    assert_eq!(abi::API_VULKAN, 0);
    assert_eq!(abi::API_DX12, 1);
    assert_eq!(abi::API_METAL, 2);
    assert_eq!(abi::API_GL, 3);
    assert_eq!(abi::API_CUDA, 4);
    assert_eq!(abi::API_CANN, 5);
    assert_eq!(abi::API_OPENCL, 6);

    assert_eq!(abi::API_VULKAN, pp::MPS_FLUID_GPU_API_VULKAN);
    assert_eq!(abi::API_DX12, pp::MPS_FLUID_GPU_API_DX12);
    assert_eq!(abi::API_METAL, pp::MPS_FLUID_GPU_API_METAL);
    assert_eq!(abi::API_GL, pp::MPS_FLUID_GPU_API_OPENGL);
    assert_eq!(abi::API_CUDA, pp::MPS_FLUID_GPU_API_CUDA);
    assert_eq!(abi::API_CANN, pp::MPS_FLUID_GPU_API_CANN);
    assert_eq!(abi::API_OPENCL, pp::MPS_FLUID_GPU_API_OPENCL);

    // The accelerator stacks are distinct codes, and none of them is the
    // portability layer's.
    assert_ne!(abi::API_CANN, abi::API_VULKAN);
    assert_ne!(abi::API_OPENCL, abi::API_CUDA);
}

/// The precision codes are the published ones, and the default is `f64`.
///
/// `PRECISION_F32` stays published because the host's enum still names it, but a
/// version-2 backend never produces it: the kernels compute in the host's `f64`,
/// and an adapter without `shaderFloat64` is refused with
/// `STATUS_PRECISION_MISMATCH`. The old default was `f32`, which made "the
/// device computes in f64" unreachable even for a backend that answered `1`.
#[test]
fn the_precision_codes_are_the_published_precision_constants() {
    use mps_core::rapier::particle_pipeline as pp;

    assert_eq!(abi::PRECISION_F32, 0);
    assert_eq!(abi::PRECISION_F64, 1);
    assert_eq!(abi::PRECISION_F32, pp::MPS_FLUID_PRECISION_F32);
    assert_eq!(abi::PRECISION_F64, pp::MPS_FLUID_PRECISION_F64);
    assert_ne!(abi::PRECISION_F32, abi::PRECISION_F64);

    // A backend that describes nothing still describes the precision version 2
    // requires; the `f32` code is documented as published-but-never-produced.
    assert_eq!(abi::MpsGpuInfoV1::default().precision, abi::PRECISION_F64);
}

/// The class codes are the published `MPS_FLUID_DEVICE_CLASS_*` numbers, and the
/// host maps every one of them onto the matching `DeviceClass`.
///
/// The five classes are the ones the engine models; there is no separate "NPU" or
/// "CPU" code. A code that mapped to a different variant would describe the wrong
/// machine, and an unpublished code is "the API did not say", never a guess.
#[test]
fn the_device_classes_are_the_published_class_constants() {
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

/// The host's API-code mapping covers every code the contract publishes, and an
/// unknown code still falls back to Vulkan.
///
/// A report that answered "Vulkan" for a CANN or OpenCL device names the wrong
/// accelerator stack to a user; the fallback is only for a code a newer library
/// may invent, which a version-2 library cannot produce.
#[test]
fn the_host_maps_every_published_api_code_to_its_own_backend() {
    assert_eq!(backend_of(abi::API_VULKAN).to_string(), "Vulkan");
    assert_eq!(backend_of(abi::API_DX12).to_string(), "DX12");
    assert_eq!(backend_of(abi::API_METAL).to_string(), "Metal");
    assert_eq!(backend_of(abi::API_GL).to_string(), "OpenGL");
    assert_eq!(backend_of(abi::API_CUDA).to_string(), "CUDA");
    assert_eq!(backend_of(abi::API_CANN).to_string(), "CANN");
    assert_eq!(backend_of(abi::API_OPENCL).to_string(), "OpenCL");

    // The two accelerator stacks are not the portability layer, and they are not
    // each other: a missing arm would silently answer Vulkan for both.
    assert_ne!(backend_of(abi::API_CANN), backend_of(abi::API_VULKAN));
    assert_ne!(backend_of(abi::API_OPENCL), backend_of(abi::API_VULKAN));
    assert_ne!(backend_of(abi::API_CANN), backend_of(abi::API_CUDA));
    assert_ne!(backend_of(abi::API_OPENCL), backend_of(abi::API_CUDA));
    assert_ne!(backend_of(abi::API_CANN), backend_of(abi::API_OPENCL));

    // An unknown code is the portable API, which keeps the report printable
    // without inventing a variant.
    for code in [7u32, 8, 255, u32::MAX] {
        assert_eq!(
            backend_of(code).to_string(),
            "Vulkan",
            "unpublished API code {code}"
        );
    }
}

// ── The policy struct ────────────────────────────────────────────────────────

/// `MpsGpuPolicyV1` keeps its eight `u32` words, including the two words version
/// 2 reserves.
///
/// The layout is what a v1 caller and a v2 backend both read, so it may not
/// change; `host_real_bytes` and `allow_f32_on_f64` are still in it - a field
/// removal would be an ABI break for the caller - but a version-2 backend must
/// ignore them, because the host's `Real` is `f64` and there is no `f32` path to
/// accept.
#[test]
fn the_policy_struct_keeps_its_layout_with_two_reserved_words() {
    assert_eq!(size_of::<abi::MpsGpuPolicyV1>(), 32);
    assert_eq!(offset_of!(abi::MpsGpuPolicyV1, mode), 0);
    assert_eq!(offset_of!(abi::MpsGpuPolicyV1, backend), 4);
    assert_eq!(offset_of!(abi::MpsGpuPolicyV1, prefer_discrete), 8);
    assert_eq!(offset_of!(abi::MpsGpuPolicyV1, allow_software_adapters), 12);
    assert_eq!(offset_of!(abi::MpsGpuPolicyV1, reject_virtual_adapters), 16);
    assert_eq!(offset_of!(abi::MpsGpuPolicyV1, allow_f32_on_f64), 20);
    assert_eq!(offset_of!(abi::MpsGpuPolicyV1, host_real_bytes), 24);
    assert_eq!(offset_of!(abi::MpsGpuPolicyV1, reserved), 28);

    let policy = abi::MpsGpuPolicyV1::default();
    let _: u32 = policy.allow_f32_on_f64;
    let _: u32 = policy.host_real_bytes;
    // The default is all-zero: `MODE_AUTO`, portable preference, and the
    // reserved words clear.
    assert_eq!(policy.mode, abi::MODE_AUTO);
    assert_eq!(policy.reserved, 0);
}
