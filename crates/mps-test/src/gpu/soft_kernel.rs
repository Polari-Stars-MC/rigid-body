//! Contract test for `mps-wgpu/src/soft_kernel.rs`: the two soft passes use the
//! ABI work-group size and write positions as one `vec4` row per particle.

use mps_gpu_abi as abi;

use super::code_only;

const WGPU_SOFT_KERNEL: &str = include_str!("../../../mps-wgpu/src/soft_kernel.rs");

#[test]
fn the_wgsl_soft_kernels_use_the_abi_workgroup_and_two_pass_protocol() {
    let source = code_only(WGPU_SOFT_KERNEL);
    let compute = format!("@compute @workgroup_size({})", abi::WORKGROUP_SIZE);
    assert_eq!(
        source.matches(&compute).count(),
        2,
        "both soft passes must use the ABI work-group size {compute}"
    );
    for entry in ["measure_edges", "project_particles"] {
        let marker = format!("fn {entry}(");
        assert!(
            source.contains(&marker),
            "the soft kernel entry `{entry}` is missing"
        );
    }
    assert!(
        source.contains("positions: array<vec4<f32>>"),
        "soft positions must stay one vec4 row per particle"
    );
    assert!(
        source.contains("edge_dir: array<vec4<f32>>"),
        "the per-edge direction scratch must stay one vec4 row per edge"
    );
}
