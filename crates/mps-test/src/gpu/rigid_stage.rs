//! Contract tests for the CUDA, CANN and OpenCL rigid contact stages.
//!
//! Each stage owns the same two kernels and must size body rows from the ABI,
//! not from a private copy of the number.

use super::code_only;

const CUDA_RIGID_STAGE: &str = include_str!("../../../mps-cuda/src/rigid_stage.rs");
const CANN_RIGID_STAGE: &str = include_str!("../../../mps-cann/src/rigid_stage.rs");
const OPENCL_RIGID_STAGE: &str = include_str!("../../../mps-opencl/src/rigid_stage.rs");

#[test]
fn every_rigid_stage_uses_the_abi_body_rows_and_loads_both_passes() {
    for (backend, source, namespace) in [
        ("mps-cuda", CUDA_RIGID_STAGE, "kernels"),
        ("mps-cann", CANN_RIGID_STAGE, "binary"),
        ("mps-opencl", OPENCL_RIGID_STAGE, "kernels"),
    ] {
        let source = code_only(source);
        assert!(
            source.contains("const BODY_ROWS: usize = abi::RIGID_BODY_ROWS as usize;"),
            "{backend} rigid stage no longer sizes bodies from the ABI"
        );
        assert!(
            source.contains("const ROW_REALS: usize = 4;"),
            "{backend} rigid stage no longer uses the vec4 row width"
        );
        assert!(
            source.contains("const BODY_REALS: usize = BODY_ROWS * ROW_REALS;"),
            "{backend} rigid stage no longer derives body reals from its rows"
        );
        for pass in ["RIGID_SOLVE_POINTS", "RIGID_SCATTER_BODIES"] {
            let marker = format!("{namespace}::{pass}");
            assert!(
                source.contains(&marker),
                "{backend} rigid stage no longer loads `{marker}`"
            );
        }
        assert!(
            source.contains("if points == 0 || bodies == 0 || step.iterations == 0 {"),
            "{backend} rigid stage lost its empty-step path"
        );
        assert!(
            source.contains("abi::STATUS_INVALID_ARGUMENT"),
            "{backend} rigid stage must report a null buffer as an invalid argument"
        );
    }
}
