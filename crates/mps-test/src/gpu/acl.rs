//! Contract test for `mps-cann/src/acl.rs`, the AscendCL runtime loader.
//!
//! The crate links no CANN toolkit, and this test binary cannot link the
//! `cdylib`, so the loader's facts are pinned from its source: one runtime per
//! process, every required entry point resolved up front, the two platform
//! library spellings, and the failure classification that never latches a live
//! device as lost.

use super::code_only;

const ACL_SOURCE: &str = include_str!("../../../mps-cann/src/acl.rs");
const CANN_DEVICE_SOURCE: &str = include_str!("../../../mps-cann/src/device.rs");

#[test]
fn the_ascend_runtime_opens_once_and_resolves_every_required_symbol() {
    let source = code_only(ACL_SOURCE);
    assert!(
        source.contains(
            "static PROCESS_ACL: OnceLock<Result<Arc<AclLibrary>, Status>> = OnceLock::new();"
        ),
        "the process-wide AscendCL runtime must stay behind a OnceLock"
    );
    for symbol in [
        "aclInit",
        "aclFinalize",
        "aclrtGetDeviceCount",
        "aclrtSetDevice",
        "aclrtCreateContext",
        "aclrtMalloc",
        "aclrtMemcpy",
        "aclrtCreateStream",
        "aclrtSynchronizeStream",
        "aclrtGetSocName",
        "aclrtBinaryLoadFromData",
        "aclrtBinaryGetFunction",
        "aclrtLaunchKernel",
    ] {
        let marker = format!("b\"{symbol}\\0\"");
        assert!(
            source.contains(&marker),
            "the AscendCL loader no longer resolves `{symbol}`"
        );
    }
    let device = code_only(CANN_DEVICE_SOURCE);
    assert!(
        source.contains("use crate::device::{Status, unavailable};")
            && source.contains("let libraries = open_libraries()?;")
            && source.contains("let missing = |symbol: &str| {")
            && source.contains("unavailable(format!(")
            && device.contains("pub fn unavailable(message: String) -> Status {")
            && device.contains("(abi::STATUS_BACKEND_UNAVAILABLE, message)"),
        "a missing runtime or symbol must be reported as backend-unavailable"
    );
}

#[test]
fn the_runtime_loader_covers_the_platform_library_spellings() {
    let source = code_only(ACL_SOURCE);
    for name in [
        "runtime\\\\lib64\\\\runtime.dll",
        "lib64\\\\ascendcl.dll",
        "runtime/lib64/libruntime.so",
        "lib64/libascendcl.so",
        "ascendcl.dll",
        "runtime.dll",
        "libruntime.so",
        "libascendcl.so",
    ] {
        assert!(
            source.contains(name),
            "the AscendCL loader no longer searches `{name}`"
        );
    }
}

#[test]
fn an_unclassified_ascend_failure_is_a_budget_never_a_loss() {
    let source = code_only(ACL_SOURCE);
    let start = source
        .find("pub fn check(&self, code: AclError, what: &str) -> Result<(), Status> {")
        .expect("the AscendCL failure classifier is missing");
    let rest = &source[start..];
    let end = rest
        .find("\n    }")
        .expect("the classifier body is unclosed");
    let body = &rest[..end];
    assert!(
        body.contains("abi::STATUS_BUDGET_EXCEEDED"),
        "an AscendCL failure must be reported as a budget"
    );
    assert!(
        !body.contains("abi::STATUS_DEVICE_LOST"),
        "an unclassified AscendCL failure must not latch the device as lost"
    );
    assert!(
        source.contains("let wanted = bytes.max(4);"),
        "the Ascend buffer must keep the common minimum size"
    );
    assert!(
        source.contains("let grown = wanted.next_power_of_two().max(64);"),
        "the Ascend buffer growth must match the other backends"
    );
}
