//! Contract test for `mps-wgpu/src/rigid_kernel.rs`: both passes use the ABI
//! body/point row counts and the ABI work-group size.

use mps_gpu_abi as abi;

use super::code_only;

const WGPU_RIGID_KERNEL: &str = include_str!("../../../mps-wgpu/src/rigid_kernel.rs");

#[test]
fn the_wgsl_rigid_kernels_match_the_abi_rows_and_workgroup() {
    let source = code_only(WGPU_RIGID_KERNEL);
    assert!(
        source.contains(&format!(
            "pub(crate) const BODY_STRIDE: usize = {};",
            abi::RIGID_BODY_ROWS
        )),
        "the Rust-side body stride drifted from the ABI"
    );
    assert!(
        source.contains(&format!(
            "const BODY_STRIDE: u32 = {}u;",
            abi::RIGID_BODY_ROWS
        )),
        "the WGSL body stride drifted from the ABI"
    );
    assert!(
        source.contains(&format!(
            "const POINT_GEO_STRIDE: u32 = {}u;",
            abi::RIGID_POINT_ROWS
        )),
        "the WGSL point-geometry stride drifted from the ABI"
    );
    let compute = format!("@compute @workgroup_size({})", abi::WORKGROUP_SIZE);
    assert_eq!(
        source.matches(&compute).count(),
        2,
        "both rigid passes must use the ABI work-group size {compute}"
    );
    for entry in ["solve_points", "scatter_bodies"] {
        let marker = format!("fn {entry}(");
        assert!(
            source.contains(&marker),
            "the rigid kernel entry `{entry}` is missing"
        );
    }
}
