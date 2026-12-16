//! Contract test for `mps-cuda/src/nvrtc.rs`, the run-time CUDA compiler
//! wrapper. The crate links no CUDA toolkit, so the wrapper is pinned by the
//! symbols it resolves and the PTX protocol it follows.

use super::code_only;

const NVRTC_SOURCE: &str = include_str!("../../../mps-cuda/src/nvrtc.rs");

#[test]
fn the_run_time_compiler_binds_the_ptx_protocol_and_reports_a_missing_library() {
    let source = code_only(NVRTC_SOURCE);
    for symbol in [
        "nvrtcCreateProgram",
        "nvrtcCompileProgram",
        "nvrtcGetPTXSize",
        "nvrtcGetPTX",
        "nvrtcGetProgramLogSize",
        "nvrtcGetProgramLog",
        "nvrtcDestroyProgram",
        "nvrtcGetErrorString",
    ] {
        let marker = format!("b\"{symbol}\\0\"");
        assert!(
            source.contains(&marker),
            "the NVRTC wrapper no longer resolves `{symbol}`"
        );
    }
    assert!(
        source.contains("unavailable("),
        "a missing compiler must be reported as backend-unavailable"
    );
    assert!(
        source.contains("let mut ptx = vec![0u8; size];"),
        "the PTX buffer must be sized by nvrtcGetPTXSize"
    );
    for name in [
        "nvrtc64_130_0.dll",
        "nvrtc64_120_0.dll",
        "nvrtc.dll",
        "libnvrtc.so",
        "libnvrtc.so.13",
    ] {
        assert!(
            source.contains(name),
            "the NVRTC candidate list no longer names `{name}`"
        );
    }
}
