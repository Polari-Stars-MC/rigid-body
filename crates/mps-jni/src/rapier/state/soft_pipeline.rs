//! `rapier` / `state` / `soft_pipeline`: 20 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// ── Soft-body pipeline (soft_pipeline.rs) ──────────────────────────────────────
// The pipeline runs inside `world_step`; these entries configure it, read back what the
// last step gathered and did, expose the SoA view and the packed edge stream, and manage
// the per-body persistent force registries. Struct outputs and buffers are native
// addresses passed as `long`, exactly like the soft-body read-back above; the two
// `long`-returning registry entries use the same `-1` failure contract as the handles.
jni!(boolean softPipelineSetPushPop(long world, int enabled) {
    sp::soft_pipeline_set_push_pop(wm(world), jb(enabled)).0 as jbyte
});

jni!(boolean softPipelineSetStrainLimit(long world, double limit, double omega, int iterations) {
    sp::soft_pipeline_set_strain_limit(wm(world), limit, omega, checked_u32_from_jint(iterations)).0 as jbyte
});

jni!(boolean softPipelineSetCancel(long world, int mode, double rate_per_s, int kinds, double min_resistance, double blocked_speed, double residual, double max_cancel_per_step) {
    sp::soft_pipeline_set_cancel(
        wm(world),
        mode as u32,
        rate_per_s,
        kinds as u32,
        min_resistance,
        blocked_speed,
        residual,
        max_cancel_per_step,
    )
    .0 as jbyte
});

jni!(boolean softPipelineGetConfig(long world, long out) {
    sp::soft_pipeline_get_config(wcp(world), pm::<sp::SoftPipelineConfigReport>(out)).0 as jbyte
});

jni!(boolean softPipelineSetGpuMode(long world, int mode) {
    sp::soft_pipeline_set_gpu_mode(wm(world), mode as u32).0 as jbyte
});

jni!(int softPipelineGetGpuMode(long world) {
    sp::soft_pipeline_get_gpu_mode(wcp(world)) as jint
});

jni!(boolean softPipelineSetGpuThreshold(long world, int min_edges) {
    sp::soft_pipeline_set_gpu_threshold(wm(world), checked_u32_from_jint(min_edges)).0 as jbyte
});

jni!(boolean softPipelineDisableGpu(long world) {
    sp::soft_pipeline_disable_gpu(wm(world)).0 as jbyte
});

jni!(void softPipelineDisableGpuGlobally() {
    sp::soft_pipeline_disable_gpu_globally();
});

jni!(boolean softPipelineGpuGloballyDisabled() {
    sp::soft_pipeline_gpu_globally_disabled().0 as jbyte
});

jni!(boolean softPipelineSetBudget(long world, int max_particles, int max_edges) {
    sp::soft_pipeline_set_budget(wm(world), checked_u32_from_jint(max_particles), checked_u32_from_jint(max_edges)).0 as jbyte
});

jni!(boolean softPipelineGetBudget(long world, long out) {
    sp::soft_pipeline_get_budget(wcp(world), pm::<sp::SoftPipelineBudgetReport>(out)).0 as jbyte
});

jni!(boolean softPipelineGetStats(long world, long out) {
    sp::soft_pipeline_get_stats(wcp(world), pm::<sp::SoftPipelineStats>(out)).0 as jbyte
});

jni!(boolean softPipelineGetBackend(long world, long out) {
    sp::soft_pipeline_get_backend(wcp(world), pm::<sp::SoftPipelineBackendReport>(out)).0 as jbyte
});

jni!(boolean softPipelineGetGpuDetails(long world, long out) {
    sp::soft_pipeline_get_gpu_details(wcp(world), pm::<sp::SoftPipelineGpuDetails>(out)).0 as jbyte
});

jni!(boolean softPipelineBodyRange(long world, int id, long out_first, long out_count) {
    sp::soft_pipeline_body_range(
        wcp(world),
        id as u32,
        pm::<u32>(out_first),
        pm::<u32>(out_count),
    )
    .0 as jbyte
});

jni!(int softPipelineForceCount(long world, int id) {
    sp::soft_pipeline_force_count(wcp(world), id as u32) as jint
});

jni!(boolean softPipelineForceTotal(long world, int id, long out) {
    sp::soft_pipeline_force_total(wcp(world), id as u32, pm::<Vec3>(out)).0 as jbyte
});

jni!(boolean softPipelineForceEntry(long world, int id, int kind, int index, long out) {
    sp::soft_pipeline_force_entry(
        wcp(world),
        id as u32,
        kind as u32,
        index as u32,
        pm::<sp::SoftPipelineForceEntry>(out),
    )
    .0 as jbyte
});

jni!(int softPipelineRegistryCount(long world) {
    sp::soft_pipeline_registry_count(wcp(world)) as jint
});
