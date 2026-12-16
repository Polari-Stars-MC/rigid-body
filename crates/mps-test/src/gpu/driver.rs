//! Contract test for `mps-cuda/src/driver.rs` and `mps-opencl/src/driver.rs`,
//! the two native backends' driver loaders and result-code classification.
//!
//! The CUDA mapping is a linked pure function, so it is pinned by behavior. The
//! OpenCL table is pinned by its source because this binary already links CUDA
//! (the backends export the same twelve symbols); its behavior lives in
//! `tests/opencl_contract.rs`, a separate binary.

use mps_cuda::{RESULT_STATUS, status_of};
use mps_gpu_abi as abi;

use super::code_only;

const OPENCL_DRIVER: &str = include_str!("../../../mps-opencl/src/driver.rs");
const CUDA_DRIVER: &str = include_str!("../../../mps-cuda/src/driver.rs");

/// Success is OK, every classified row answers exactly its status, and an
/// unknown code is a budget - never a loss that would latch a live device off.
#[test]
fn the_cuda_driver_only_classifies_verified_codes_as_losses() {
    assert_eq!(status_of(0), abi::STATUS_OK);
    let mut losses = 0;
    let mut budgets = 0;
    for &(code, expected) in RESULT_STATUS {
        assert_eq!(status_of(code), expected, "CUDA result code {code}");
        if expected == abi::STATUS_DEVICE_LOST {
            losses += 1;
        }
        if expected == abi::STATUS_BUDGET_EXCEEDED {
            budgets += 1;
        }
    }
    assert!(losses > 0, "the table must name at least one real loss");
    assert!(
        budgets > 0,
        "the table must name at least one budget so OOM does not latch"
    );
    for code in [-1, -100, 1, 802, i32::MAX] {
        assert_eq!(
            status_of(code),
            abi::STATUS_BUDGET_EXCEEDED,
            "unclassified CUDA result code {code}"
        );
        assert_ne!(status_of(code), abi::STATUS_DEVICE_LOST);
    }
}

/// The OpenCL table names the same two loss codes and classifies memory
/// exhaustion as a budget, with the caller-error range reported separately and
/// an unnamed code falling through to the budget catch-all.
#[test]
fn the_opencl_driver_applies_the_same_budget_catch_all() {
    let opencl = code_only(OPENCL_DRIVER);
    let cuda = code_only(CUDA_DRIVER);
    assert!(
        opencl.contains("(CL_DEVICE_NOT_FOUND, abi::STATUS_DEVICE_LOST),"),
        "CL_DEVICE_NOT_FOUND must stay a device loss"
    );
    assert!(
        opencl.contains("(CL_DEVICE_NOT_AVAILABLE, abi::STATUS_DEVICE_LOST),"),
        "CL_DEVICE_NOT_AVAILABLE must stay a device loss"
    );
    assert!(
        opencl.contains("(CL_OUT_OF_RESOURCES, abi::STATUS_BUDGET_EXCEEDED),"),
        "CL_OUT_OF_RESOURCES must stay a budget"
    );
    assert!(
        opencl.contains("return abi::STATUS_INVALID_ARGUMENT;"),
        "the CL_INVALID_* range must be reported as a caller error"
    );
    assert!(
        opencl.contains("    abi::STATUS_BUDGET_EXCEEDED\n}"),
        "an unnamed OpenCL code must fall through to the budget catch-all"
    );
    assert!(
        cuda.contains("pub fn status_of(code: CuResult) -> i32"),
        "the CUDA classification entry point disappeared"
    );
}
