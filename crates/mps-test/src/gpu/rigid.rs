//! Contract test for `mps-wgpu/src/rigid.rs`, the wgpu contact relaxation.
//!
//! The stage is private to the backend library. Its contract with the host is
//! the body-row stride, the two-pass kernel pair and the rule that an empty or
//! zero-iteration step copies the input velocities through instead of returning
//! undefined output.

use super::code_only;

const WGPU_RIGID: &str = include_str!("../../../mps-wgpu/src/rigid.rs");

#[test]
fn the_wgpu_rigid_stage_uses_the_shared_workgroup_and_copy_through_rule() {
    let source = code_only(WGPU_RIGID);
    assert!(
        source.contains("kernel::SOURCE"),
        "the rigid stage no longer builds its kernel from the shared WGSL source"
    );
    assert!(
        source.contains("kernel::BODY_STRIDE * 4"),
        "the rigid stage no longer sizes body rows from the kernel stride"
    );
    assert!(
        source.contains("if points == 0 || bodies == 0 || step.iterations == 0 {"),
        "the empty-step copy-through path disappeared"
    );
    assert!(
        source.contains("abi::STATUS_INVALID_ARGUMENT"),
        "a null buffer must be an invalid-argument status"
    );
    assert!(
        source.contains("let point_groups = (points as u32).div_ceil(device::WORKGROUP_SIZE);"),
        "the point dispatch no longer uses the shared work-group size"
    );
    assert!(
        source.contains("let body_groups = (bodies as u32).div_ceil(device::WORKGROUP_SIZE);"),
        "the body dispatch no longer uses the shared work-group size"
    );
}
