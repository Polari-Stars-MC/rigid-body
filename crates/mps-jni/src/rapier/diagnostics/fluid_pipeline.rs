//! `rapier` / `diagnostics` / `fluid_pipeline`: 2 JNI entries.
//!
//! Purpose: error, ABI, version and capability reporting.
//! Domain: the MPS module the entries drive.
//!
//! Both entries describe this build, not a particular fluid: the lane width is
//! the SIMD kernel width the particle pipeline was compiled with, and a host
//! uses it to size its read-back batches.

use crate::prelude::*;

jni!(int particlePipelineLaneWidth() {
    pp::particle_pipeline_lane_width() as jint
});

jni!(boolean particlePipelineSimdAvailable() {
    pp::particle_pipeline_simd_available().0 as jbyte
});
