//! Contract test for `mps-wgpu/src/fluid.rs`, the wgpu fluid pair stage.
//!
//! The stage is private to a `cdylib`, but the host and the device still share
//! one layout contract: the cell stride, the parameter block and the three
//! shader passes. A stage that changed any of them would only fail on a machine
//! with an adapter, so the source is pinned against the ABI instead.

use mps_gpu_abi as abi;

use super::code_only;

const WGPU_FLUID: &str = include_str!("../../../mps-wgpu/src/fluid.rs");

#[test]
fn the_wgpu_fluid_stage_rejects_a_layout_that_disagrees_with_the_abi() {
    let source = code_only(WGPU_FLUID);
    assert!(
        source.contains("if step.cells_stride != abi::CELLS_STRIDE {"),
        "the fluid stage no longer rejects a foreign cell stride"
    );
    assert!(
        source.contains("n * abi::CELLS_STRIDE as usize"),
        "the fluid stage no longer indexes cells with the ABI stride"
    );
    assert!(
        source.contains("abi::STATUS_INVALID_ARGUMENT"),
        "a mismatched or null buffer input must be an invalid-argument status"
    );
    assert!(
        source.contains("size_of::<abi::MpsKernelParamsV1>()"),
        "the uniform block is no longer sized by the ABI parameter struct"
    );
    for pass in ["GATHER_WGSL", "DENSITY_WGSL", "FORCE_WGSL"] {
        let marker = format!("kernel::{pass}");
        assert!(
            source.contains(&marker),
            "the fluid stage no longer compiles the `{pass}` pass"
        );
    }
    assert_eq!(
        abi::CELLS_STRIDE,
        abi::NEIGHBOR_CELLS + 1,
        "the cell stride must keep the pad word after the 27 neighbours"
    );
}
