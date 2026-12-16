//! Contract tests for the CUDA, CANN and OpenCL fluid pair stages.
//!
//! The three stages are private backend modules. What must not drift is the
//! kernel pair they load and the one input check that protects the kernels from
//! a host layout change: a cells stride other than the ABI's is refused as an
//! invalid argument instead of being read out of bounds.

use super::code_only;

const CUDA_FLUID_STAGE: &str = include_str!("../../../mps-cuda/src/fluid_stage.rs");
const CANN_FLUID_STAGE: &str = include_str!("../../../mps-cann/src/fluid_stage.rs");
const OPENCL_FLUID_STAGE: &str = include_str!("../../../mps-opencl/src/fluid_stage.rs");

#[test]
fn every_fluid_stage_loads_the_three_passes_and_checks_the_cells_stride() {
    for (backend, source, namespace) in [
        ("mps-cuda", CUDA_FLUID_STAGE, "kernels"),
        ("mps-cann", CANN_FLUID_STAGE, "binary"),
        ("mps-opencl", OPENCL_FLUID_STAGE, "kernels"),
    ] {
        let source = code_only(source);
        for pass in ["FLUID_GATHER", "FLUID_DENSITY", "FLUID_FORCE"] {
            let marker = format!("{namespace}::{pass}");
            assert!(
                source.contains(&marker),
                "{backend} fluid stage no longer loads `{marker}`"
            );
        }
        assert!(
            source.contains("if step.cells_stride != abi::CELLS_STRIDE {"),
            "{backend} fluid stage no longer rejects a foreign cell stride"
        );
        assert!(
            source.contains("n * abi::CELLS_STRIDE as usize"),
            "{backend} fluid stage no longer indexes cells with the ABI stride"
        );
        assert!(
            source.contains("abi::STATUS_INVALID_ARGUMENT"),
            "{backend} fluid stage must report a bad layout as an invalid argument"
        );
    }
}
