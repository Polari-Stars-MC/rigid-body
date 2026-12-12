//! The OpenCL result classification, pinned without an OpenCL device.
//!
//! `mps-opencl::status_of` turns one driver result code into one status, and that
//! is behaviour rather than bookkeeping: the host latches a device unhealthy on a
//! *loss* and keeps it alive on a *budget*, so the mapping decides whether a single
//! refused driver call closes the device for the rest of the process. The function
//! is a pure function of the code - no loader, no platform, no device - so the
//! whole table is testable on a machine with no OpenCL installation at all.
//!
//! The numbers are the ones Khronos publishes for the OpenCL 1.0-1.2 core set
//! (`CL_DEVICE_NOT_FOUND = -1`, `CL_OUT_OF_RESOURCES = -5`, and so on), which is
//! what a vendor driver returns on the wire.
//!
//! # Why this is an integration test
//!
//! Every backend exports the same twelve `mps_gpu_*_v1` symbols, so one test
//! binary can link at most one of them - it is `LNK2005` on all twelve otherwise
//! (POA s208). `mps-test`'s lib target spends that slot on `mps-cuda` (feature
//! `gpu`); an integration test is a binary of its own, so this target can spend it
//! on `mps-opencl` instead. That is also why the manifest declares it with a
//! `required-features` of its own (`gpu-opencl`) and a path:
//!
//! ```text
//! cargo test -p mps-test --no-default-features --features gpu-opencl \
//!     --test opencl_contract
//! ```
//!
//! # What is pinned
//!
//! * `-1`/`-2` (the device is gone) are the only **losses**: they close the device.
//! * `-4`/`-5`/`-6` (memory exhaustion) are **budgets**: the device is alive and a
//!   smaller step still runs, so it must not be closed for good.
//! * the core `CL_INVALID_*` range `-30`..`-68` (of which `-30` and `-61` are the
//!   two endpoints exercised by name here) is the caller's mistake and is reported
//!   as an **invalid argument**, so it does not look like a device fault.
//! * everything else - `-11` `CL_BUILD_PROGRAM_FAILURE`, a vendor extension, a
//!   newer `CL_*`, any positive code - is a **budget**, never a loss: only a code
//!   this backend has verified to mean "the device is gone" may latch. The cost is
//!   stated in the backend: a genuinely lost device that answers an unnamed code is
//!   retried once per step instead of latching once.
//! * `RESULT_STATUS` agrees with `status_of` row for row, so the table cannot drift
//!   away from the function it documents.

use mps_gpu_abi as abi;
use mps_opencl::{RESULT_STATUS, status_of};

/// `CL_DEVICE_NOT_FOUND`: no platform has a visible device.
const CL_DEVICE_NOT_FOUND: i32 = -1;
/// `CL_DEVICE_NOT_AVAILABLE`: the device existed and stopped answering.
const CL_DEVICE_NOT_AVAILABLE: i32 = -2;
/// `CL_MEM_OBJECT_ALLOCATION_FAILURE`.
const CL_MEM_OBJECT_ALLOCATION_FAILURE: i32 = -4;
/// `CL_OUT_OF_RESOURCES`.
const CL_OUT_OF_RESOURCES: i32 = -5;
/// `CL_OUT_OF_HOST_MEMORY`.
const CL_OUT_OF_HOST_MEMORY: i32 = -6;
/// `CL_BUILD_PROGRAM_FAILURE`: the device compiled the kernel and refused it. The
/// device is healthy, so this is a budget, not a loss.
const CL_BUILD_PROGRAM_FAILURE: i32 = -11;
/// `CL_INVALID_VALUE`: the first `CL_INVALID_*` of the core set.
const CL_INVALID_VALUE: i32 = -30;
/// A mid-range `CL_INVALID_*` (`CL_INVALID_IMAGE_SIZE` in the 1.2 numbering).
const CL_INVALID_IMAGE_SIZE: i32 = -40;
/// `CL_INVALID_DEVICE_PARTITION_COUNT`: the last `CL_INVALID_*` of the 1.2 set.
const CL_INVALID_DEVICE_PARTITION_COUNT: i32 = -68;

/// Success is not a failure, and it is not a loss either.
#[test]
fn success_is_the_ok_status() {
    assert_eq!(status_of(0), abi::STATUS_OK);
    assert_ne!(status_of(0), abi::STATUS_DEVICE_LOST);
}

/// A device that is gone is the one class that closes the device, so both device
/// codes must answer it - and nothing else may.
#[test]
fn the_device_codes_are_losses() {
    for code in [CL_DEVICE_NOT_FOUND, CL_DEVICE_NOT_AVAILABLE] {
        assert_eq!(status_of(code), abi::STATUS_DEVICE_LOST, "code {code}");
    }
}

/// Memory exhaustion means "the device is alive, the step was too big", so it must
/// answer a budget: a loss here would close a healthy device over one large step.
#[test]
fn the_memory_codes_are_budgets() {
    for code in [
        CL_MEM_OBJECT_ALLOCATION_FAILURE,
        CL_OUT_OF_RESOURCES,
        CL_OUT_OF_HOST_MEMORY,
    ] {
        assert_eq!(status_of(code), abi::STATUS_BUDGET_EXCEEDED, "code {code}");
        assert_ne!(status_of(code), abi::STATUS_DEVICE_LOST, "code {code}");
    }
}

/// Every core `CL_INVALID_*` is the caller's mistake, not a device fault: the class
/// must cover the whole published range, not just the two codes named below.
#[test]
fn the_invalid_range_is_a_caller_error() {
    for code in [CL_INVALID_VALUE, CL_INVALID_IMAGE_SIZE] {
        assert_eq!(status_of(code), abi::STATUS_INVALID_ARGUMENT, "code {code}");
    }
    for code in CL_INVALID_DEVICE_PARTITION_COUNT..=CL_INVALID_VALUE {
        assert_eq!(
            status_of(code),
            abi::STATUS_INVALID_ARGUMENT,
            "invalid range code {code}"
        );
    }
}

/// A code the backend has not verified to mean "the device is gone" answers a
/// budget: the device stays open, and a later step can still use it. This is the
/// catch-all's whole point, so it is pinned from both sides - a build failure, a
/// code one past the core range, a vendor extension and a positive code.
#[test]
fn an_unclassified_code_is_a_budget_not_a_loss() {
    for code in [
        CL_BUILD_PROGRAM_FAILURE,
        CL_INVALID_DEVICE_PARTITION_COUNT - 1,
        1,
        802,
        i32::MAX,
    ] {
        assert_eq!(status_of(code), abi::STATUS_BUDGET_EXCEEDED, "code {code}");
        assert_ne!(status_of(code), abi::STATUS_DEVICE_LOST, "code {code}");
    }
}

/// `RESULT_STATUS` is the table `status_of` documents, so the two must answer the
/// same status for every row: a table entry that the function contradicts would be
/// a code classified one way in the source and another at run time.
#[test]
fn the_table_agrees_with_status_of() {
    assert_eq!(RESULT_STATUS.len(), 5);
    for (code, status) in RESULT_STATUS {
        assert_eq!(status_of(*code), *status, "table code {code}");
    }

    // The table covers both non-argument classes, so a later edit that flattens it
    // onto one class fails here instead of latching a live device.
    let answers: std::collections::BTreeSet<i32> =
        RESULT_STATUS.iter().map(|(_, status)| *status).collect();
    assert!(answers.contains(&abi::STATUS_DEVICE_LOST));
    assert!(answers.contains(&abi::STATUS_BUDGET_EXCEEDED));
    assert_eq!(answers.len(), 2);

    // And every row is reachable by name from `status_of`, which is what makes the
    // table a statement about the function and not a parallel copy of it.
    for (code, _) in RESULT_STATUS {
        assert_ne!(status_of(*code), abi::STATUS_OK, "table code {code}");
    }
}
