//! `rapier` / `readback` / `soft_pipeline`: 6 JNI entries.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int softPipelineCopyGpuName(long world, long buf, int capacity) {
    sp::soft_pipeline_copy_gpu_name(
        wcp(world),
        pm::<std::os::raw::c_char>(buf),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(int softPipelineCopyGpuDriver(long world, long buf, int capacity) {
    sp::soft_pipeline_copy_gpu_driver(
        wcp(world),
        pm::<std::os::raw::c_char>(buf),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(int softPipelineCopyCpuReason(long world, long buf, int capacity) {
    sp::soft_pipeline_copy_cpu_reason(
        wcp(world),
        pm::<std::os::raw::c_char>(buf),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(int softPipelineReadSoaVector(long world, int attribute, long out_xyz, int capacity) {
    sp::soft_pipeline_read_soa_vector(
        wcp(world),
        attribute as u32,
        pm::<f64>(out_xyz),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(int softPipelineReadSoaScalar(long world, int attribute, long out, int capacity) {
    sp::soft_pipeline_read_soa_scalar(
        wcp(world),
        attribute as u32,
        pm::<f64>(out),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(int softPipelineReadEdges(long world, long out_a, long out_b, long out_rest, int capacity) {
    sp::soft_pipeline_read_edges(
        wcp(world),
        pm::<u32>(out_a),
        pm::<u32>(out_b),
        pm::<f64>(out_rest),
        checked_u32_from_jint(capacity),
    ) as jint
});
