//! `rapier` / `state` / `fluid_pipeline`: 19 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.
//!
//! The particle pipeline runs inside `fluid_step`; these entries configure it,
//! manage the GPU policy and the per-fluid force-field registries. Every GPU
//! switch is a *permission*: `AUTO` only allows a probe, and once a latch
//! (per-fluid, per-world or process-wide, or the `RAPIER_GPU` environment
//! variable) closes the GPU path, switching back to `AUTO` is refused with
//! `ERR_UNSUPPORTED`. What the last step actually did is reported by
//! `fluidGetBackend` in the readback family, never inferred from the switch.

use crate::prelude::*;

jni!(boolean fluidSetStackMode(long world, int id, int mode) {
    pp::fluid_set_stack_mode(wm(world), id_from_jint(id), u32_from_jint(mode)).0 as jbyte
});

jni!(int fluidGetStackMode(long world, int id) {
    pp::fluid_get_stack_mode(wcp(world), id_from_jint(id)) as jint
});

jni!(boolean fluidSetStepOptions(long world, int id, int stack_mode, int cpu_simd, int cpu_parallel, int skip_containment) {
    pp::fluid_set_step_options(
        wm(world),
        id_from_jint(id),
        u32_from_jint(stack_mode),
        jb(cpu_simd),
        jb(cpu_parallel),
        jb(skip_containment),
    )
    .0 as jbyte
});

jni!(boolean fluidSetPipelineLimits(long world, int id, int max_particles, int max_cells_per_axis, int max_cells, int max_pairs) {
    pp::fluid_set_pipeline_limits(
        wm(world),
        id_from_jint(id),
        checked_u32_from_jint(max_particles),
        checked_u32_from_jint(max_cells_per_axis),
        checked_u32_from_jint(max_cells),
        checked_u32_from_jint(max_pairs),
    )
    .0 as jbyte
});

// ── GPU policy ─────────────────────────────────────────────────────────────
jni!(boolean fluidSetGpuMode(long world, int id, int mode) {
    pp::fluid_set_gpu_mode(wm(world), id_from_jint(id), u32_from_jint(mode)).0 as jbyte
});

jni!(int fluidGetGpuMode(long world, int id) {
    pp::fluid_get_gpu_mode(wcp(world), id_from_jint(id)) as jint
});

jni!(boolean fluidSetGpuThreshold(long world, int id, int min_particles_for_gpu) {
    pp::fluid_set_gpu_threshold(wm(world), id_from_jint(id), checked_u32_from_jint(min_particles_for_gpu))
        .0 as jbyte
});

jni!(boolean fluidSetGpuAdapterPolicy(long world, int id, int allow_software, int reject_virtual, int allow_f32_on_f64) {
    pp::fluid_set_gpu_adapter_policy(
        wm(world),
        id_from_jint(id),
        jb(allow_software),
        jb(reject_virtual),
        jb(allow_f32_on_f64),
    )
    .0 as jbyte
});

jni!(boolean fluidDisableGpu(long world, int id) {
    pp::fluid_disable_gpu(wm(world), id_from_jint(id)).0 as jbyte
});

jni!(boolean worldDisableFluidGpu(long world) {
    pp::world_disable_fluid_gpu(wm(world)).0 as jbyte
});

jni!(void particlePipelineDisableGpuGlobally() {
    pp::particle_pipeline_disable_gpu_globally();
});

jni!(boolean particlePipelineGpuGloballyDisabled() {
    pp::particle_pipeline_gpu_globally_disabled().0 as jbyte
});

// ── Rigid-body collision coupling ──────────────────────────────────────────
jni!(boolean fluidEnableCollision(long world, int id, double particle_radius, int enabled) {
    fs::fluid_enable_collision(wm(world), id_from_jint(id), particle_radius, jb(enabled)).0 as jbyte
});

// ── Force-field registry ───────────────────────────────────────────────────
jni!(boolean fluidForceFieldRemove(long world, int id, long field) {
    pp::fluid_force_field_remove(wm(world), id_from_jint(id), field as u64).0 as jbyte
});

jni!(boolean fluidForceFieldClear(long world, int id) {
    pp::fluid_force_field_clear(wm(world), id_from_jint(id)).0 as jbyte
});

jni!(int fluidForceFieldCount(long world, int id) {
    pp::fluid_force_field_count(wcp(world), id_from_jint(id)) as jint
});

jni!(int fluidForceFieldTransientCount(long world, int id) {
    pp::fluid_force_field_transient_count(wcp(world), id_from_jint(id)) as jint
});

jni!(boolean fluidForceFieldSetMask(long world, int id, long field, int mask) {
    pp::fluid_force_field_set_mask(wm(world), id_from_jint(id), field as u64, mask as u32).0 as jbyte
});

jni!(boolean fluidForceFieldClearMask(long world, int id, long field) {
    pp::fluid_force_field_clear_mask(wm(world), id_from_jint(id), field as u64).0 as jbyte
});
