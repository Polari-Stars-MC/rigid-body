//! `rapier` / `lifecycle` / `soft_pipeline`: 7 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean softPipelineClearStrainLimit(long world) {
    sp::soft_pipeline_clear_strain_limit(wm(world)).0 as jbyte
});

jni!(boolean softPipelineClearCancel(long world) {
    sp::soft_pipeline_clear_cancel(wm(world)).0 as jbyte
});

jni!(long softPipelineForceAdd(long world, int id, int kind, int persistent, int first, int count, double fx, double fy, double fz) {
    sp::soft_pipeline_force_add(
        wm(world),
        id as u32,
        kind as u32,
        jb(persistent),
        first as u32,
        checked_u32_from_jint(count),
        v3(fx, fy, fz),
    ) as jlong
});

jni!(long softPipelineForceAddBody(long world, int id, int kind, int persistent, double fx, double fy, double fz) {
    sp::soft_pipeline_force_add_body(
        wm(world),
        id as u32,
        kind as u32,
        jb(persistent),
        v3(fx, fy, fz),
    ) as jlong
});

jni!(boolean softPipelineForceRemove(long world, int id, int kind, long entry) {
    sp::soft_pipeline_force_remove(wm(world), id as u32, kind as u32, entry as u64).0 as jbyte
});

jni!(boolean softPipelineForceClearKind(long world, int id, int kind) {
    sp::soft_pipeline_force_clear_kind(wm(world), id as u32, kind as u32).0 as jbyte
});

jni!(boolean softPipelineForceClear(long world, int id) {
    sp::soft_pipeline_force_clear(wm(world), id as u32).0 as jbyte
});
