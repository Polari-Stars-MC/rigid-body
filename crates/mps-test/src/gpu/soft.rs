//! Contract test for `mps-wgpu/src/soft.rs`, the wgpu strain-limiter stage.

use mps_gpu_abi as abi;

use super::code_only;

const WGPU_SOFT: &str = include_str!("../../../mps-wgpu/src/soft.rs");

#[test]
fn the_wgpu_soft_stage_uses_the_abi_position_stride_and_copy_through_rule() {
    let source = code_only(WGPU_SOFT);
    assert!(
        source.contains(&format!(
            "const POSITION_STRIDE: usize = {};",
            abi::SOFT_POSITION_REALS
        )),
        "the soft stage position stride drifted from the ABI"
    );
    assert!(
        source.contains("kernel::SOURCE"),
        "the soft stage no longer builds its kernel from the shared WGSL source"
    );
    assert!(
        source.contains("if particles == 0 || edges == 0 || step.iterations == 0 {"),
        "the empty-step copy-through path disappeared"
    );
    assert!(
        source.contains("abi::STATUS_PRECISION_MISMATCH"),
        "the soft stage no longer enforces the f32-on-f64 precision gate"
    );
    assert!(
        source.contains("let edge_groups = (edges as u32).div_ceil(device::WORKGROUP_SIZE);"),
        "the edge dispatch no longer uses the shared work-group size"
    );
    assert!(
        source
            .contains("let particle_groups = (particles as u32).div_ceil(device::WORKGROUP_SIZE);"),
        "the particle dispatch no longer uses the shared work-group size"
    );
}
