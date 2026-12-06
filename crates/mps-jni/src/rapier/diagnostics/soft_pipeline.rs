//! `rapier` / `diagnostics` / `soft_pipeline`: 2 JNI entries.
//!
//! Purpose: error, ABI, version and capability reporting.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int softPipelineLaneWidth() {
    sp::soft_pipeline_lane_width() as jint
});

jni!(boolean softPipelineSimdAvailable() {
    sp::soft_pipeline_simd_available().0 as jbyte
});
