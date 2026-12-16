//! Contract test for `mps-wgpu/src/fluid_kernel.rs`: the three WGSL passes use
//! the ABI work-group size, the ABI cell stride and the ABI output row count.

use mps_gpu_abi as abi;

use super::code_only;

const WGPU_FLUID_KERNEL: &str = include_str!("../../../mps-wgpu/src/fluid_kernel.rs");

#[test]
fn the_wgsl_fluid_kernels_use_the_abi_workgroup_and_layout() {
    let source = code_only(WGPU_FLUID_KERNEL);
    for pass in ["GATHER_WGSL", "DENSITY_WGSL", "FORCE_WGSL"] {
        let marker = format!("pub(crate) const {pass}: &str = r#\"");
        assert!(source.contains(&marker), "the {} pass is missing", pass);
    }
    let compute = format!("@compute @workgroup_size({})", abi::WORKGROUP_SIZE);
    assert_eq!(
        source.matches(&compute).count(),
        3,
        "the three fluid passes must all use the ABI work-group size {compute}"
    );
    assert!(
        source.contains(&format!(
            "const NEIGHBOR_CELLS: u32 = {}u;",
            abi::NEIGHBOR_CELLS
        )),
        "the WGSL neighbour count drifted from the ABI"
    );
    assert!(
        source.contains(&format!(
            "pub(crate) const OUT_STRIDE: usize = {};",
            abi::FLUID_OUT_REALS / 4
        )),
        "the WGSL output row count drifted from the ABI"
    );
    assert!(
        source.contains("rho_pres: array<vec4<f32>>;"),
        "the density buffer must stay one vec4 per particle"
    );
}
