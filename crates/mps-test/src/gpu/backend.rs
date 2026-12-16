//! Contract test for `mps-gpu/src/backend.rs`, the dispatcher's library search
//! and symbol resolution.
//!
//! `mps-gpu` is a `cdylib` with private modules, so its search order and symbol
//! table cannot be called from this test binary. What can stay pinned is the
//! contract the ABI publishes: candidate preference order, the two library
//! spellings, the environment variables and the rule that one missing symbol
//! rejects the whole backend as a unit.

use mps_gpu_abi as abi;

use super::code_only;

const BACKEND_SOURCE: &str = include_str!("../../../mps-gpu/src/backend.rs");

/// The candidate list, in preference order, paired with the ABI constant that
/// names its library stem.
const CANDIDATES: [(&str, &str, &str); 4] = [
    ("cann", "NAME_CANN", abi::NAME_CANN),
    ("cuda", "NAME_CUDA", abi::NAME_CUDA),
    ("wgpu", "NAME_WGPU", abi::NAME_WGPU),
    ("opencl", "NAME_OPENCL", abi::NAME_OPENCL),
];

/// The dispatcher tries the dedicated accelerators before the portability layer,
/// and OpenCL last: a machine that has a vendor stack gets the stronger
/// precision and determinism story, and Kirin/Maleoon or old drivers are still
/// reached through the last candidate.
#[test]
fn the_dispatcher_prefers_cann_then_cuda_then_wgpu_then_opencl() {
    let source = code_only(BACKEND_SOURCE);
    let array_start = source
        .find("pub const CANDIDATES: [(&str, &str); 4] = [")
        .expect("the dispatcher CANDIDATES table disappeared");
    let array_rest = &source[array_start..];
    let array_end = array_rest
        .find("];")
        .expect("the dispatcher CANDIDATES table is unclosed");
    let candidates = &array_rest[..array_end];
    let mut previous = 0;
    for (name, symbol, stem) in CANDIDATES {
        let marker = format!("(\"{name}\", abi::{symbol}),");
        let at = candidates
            .find(&marker)
            .unwrap_or_else(|| panic!("CANDIDATES no longer contains `{marker}`"));
        assert!(
            at >= previous,
            "candidate `{name}` moved ahead of the preceding candidate in the preference order"
        );
        previous = at;
        assert!(!stem.is_empty(), "the ABI stem for `{name}` is empty");
    }
}

/// Every function pointer is resolved up front, and the presence check runs over
/// the ABI's own symbol list, so a backend missing one name - including the
/// entries no stage consumes yet - is rejected as a unit.
#[test]
fn the_dispatcher_resolves_every_published_symbol_as_a_unit() {
    let source = code_only(BACKEND_SOURCE);
    let published = [
        abi::SYM_ABI_VERSION,
        abi::SYM_PROBE,
        abi::SYM_RETAIN,
        abi::SYM_RELEASE,
        abi::SYM_INFO,
        abi::SYM_HEALTHY,
        abi::SYM_LAST_ERROR,
        abi::SYM_FLUID_STEP,
        abi::SYM_SOFT_STEP,
        abi::SYM_RIGID_STEP,
        abi::SYM_BACKEND_NAME,
        abi::SYM_BACKEND_COUNT,
    ];
    assert_eq!(
        abi::DEVICE_SYMBOLS,
        published,
        "the test must enumerate every symbol in ABI's DEVICE_SYMBOLS"
    );
    // These are the symbols the dispatcher resolves into its typed table.
    // RETAIN and BACKEND_COUNT have no typed entry yet and are covered by the
    // DEVICE_SYMBOLS presence loop asserted below.
    for symbol in [
        "SYM_ABI_VERSION",
        "SYM_PROBE",
        "SYM_RELEASE",
        "SYM_INFO",
        "SYM_HEALTHY",
        "SYM_LAST_ERROR",
        "SYM_FLUID_STEP",
        "SYM_SOFT_STEP",
        "SYM_RIGID_STEP",
        "SYM_BACKEND_NAME",
    ] {
        let marker = format!("abi::{symbol}");
        assert!(
            source.contains(&marker),
            "the dispatcher no longer resolves `{marker}`"
        );
    }
    assert!(
        source.contains("for name in abi::DEVICE_SYMBOLS"),
        "the presence check must iterate the ABI's published symbol list"
    );
    assert!(
        source.contains("stem.replace('-', \"_\")"),
        "both the hyphenated deployment name and cargo's underscore spelling must be accepted"
    );
    assert!(
        source.contains("pub const ENV_BACKEND_LIB: &str = \"MPS_GPU_BACKEND_LIB\";"),
        "the pinned-library environment variable changed"
    );
    assert!(
        source.contains("pub const ENV_BACKEND_ORDER: &str = \"MPS_GPU_BACKEND\";"),
        "the candidate-order environment variable changed"
    );
}
