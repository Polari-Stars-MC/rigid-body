//! Contract tests for the CUDA, CANN and OpenCL soft strain-limiter stages.

use super::code_only;

const CUDA_SOFT_STAGE: &str = include_str!("../../../mps-cuda/src/soft_stage.rs");
const CANN_SOFT_STAGE: &str = include_str!("../../../mps-cann/src/soft_stage.rs");
const OPENCL_SOFT_STAGE: &str = include_str!("../../../mps-opencl/src/soft_stage.rs");

#[test]
fn every_soft_stage_uses_the_abi_position_reals_and_loads_both_passes() {
    for (backend, source, namespace) in [
        ("mps-cuda", CUDA_SOFT_STAGE, "kernels"),
        ("mps-cann", CANN_SOFT_STAGE, "binary"),
        ("mps-opencl", OPENCL_SOFT_STAGE, "kernels"),
    ] {
        let source = code_only(source);
        assert!(
            source.contains("const POSITION_REALS: usize = abi::SOFT_POSITION_REALS as usize;"),
            "{backend} soft stage no longer sizes positions from the ABI"
        );
        for pass in ["SOFT_MEASURE_EDGES", "SOFT_PROJECT_PARTICLES"] {
            let marker = format!("{namespace}::{pass}");
            assert!(
                source.contains(&marker),
                "{backend} soft stage no longer loads `{marker}`"
            );
        }
        assert!(
            source.contains("if particles == 0 || edges == 0 || step.iterations == 0 {"),
            "{backend} soft stage lost its empty-step path"
        );
        assert!(
            source.contains("for _ in 0..step.iterations {"),
            "{backend} soft stage no longer runs the configured iteration count"
        );
        assert!(
            source.contains("abi::STATUS_INVALID_ARGUMENT"),
            "{backend} soft stage must report a null buffer as an invalid argument"
        );
    }
}
