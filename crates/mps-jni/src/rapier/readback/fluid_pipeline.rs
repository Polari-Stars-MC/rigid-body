//! `rapier` / `readback` / `fluid_pipeline`: 11 JNI entries.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.
//!
//! Struct outputs and buffers are native addresses passed as `long`, exactly
//! like the soft-body read-back: the caller allocates with `Arena` and the core
//! FFI validates every `out` pointer (a null one reports `ERR_NULL_POINTER`).
//!
//! `fluidGetBackend` is the *only* honest answer to "did the last step run on a
//! GPU": the GPU switches in the state family only express permission.

use crate::prelude::*;

jni!(int fluidParticleCount(long world, int id) {
    fs::fluid_particle_count(wcp(world), id_from_jint(id)) as jint
});

jni!(boolean fluidGetParticle(long world, int id, int index, long out_pos, long out_vel, long out_density) {
    fs::fluid_get_particle(
        wcp(world),
        id_from_jint(id),
        index as u32,
        pm::<Vec3>(out_pos),
        pm::<Vec3>(out_vel),
        pm::<f64>(out_density),
    )
    .0 as jbyte
});

jni!(boolean fluidReadParticleState(long world, int id, int index, long out_pos, long out_vel, long out_density, long out_pressure) {
    pp::fluid_read_particle_state(
        wcp(world),
        id_from_jint(id),
        index as u32,
        pm::<Vec3>(out_pos),
        pm::<Vec3>(out_vel),
        pm::<f64>(out_density),
        pm::<f64>(out_pressure),
    )
    .0 as jbyte
});

jni!(int fluidReadSoaVector(long world, int id, int attribute, long out_xyz, int capacity) {
    pp::fluid_read_soa_vector(
        wcp(world),
        id_from_jint(id),
        attribute as u32,
        pm::<f64>(out_xyz),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(int fluidReadSoaScalar(long world, int id, int attribute, long out, int capacity) {
    pp::fluid_read_soa_scalar(
        wcp(world),
        id_from_jint(id),
        attribute as u32,
        pm::<f64>(out),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(boolean fluidGetPipelineStats(long world, int id, long out) {
    pp::fluid_get_pipeline_stats(wcp(world), id_from_jint(id), pm::<pp::FluidPipelineStats>(out)).0 as jbyte
});

jni!(boolean fluidGetBackend(long world, int id, long out) {
    pp::fluid_get_backend(wcp(world), id_from_jint(id), pm::<pp::FluidBackendReport>(out)).0 as jbyte
});

jni!(boolean fluidGetGpuDetails(long world, int id, long out) {
    pp::fluid_get_gpu_details(wcp(world), id_from_jint(id), pm::<pp::FluidGpuDetails>(out)).0 as jbyte
});

jni!(int fluidCopyGpuName(long world, int id, long buf, int capacity) {
    pp::fluid_copy_gpu_name(
        wcp(world),
        id_from_jint(id),
        pm::<std::os::raw::c_char>(buf),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(int fluidCopyGpuDriver(long world, int id, long buf, int capacity) {
    pp::fluid_copy_gpu_driver(
        wcp(world),
        id_from_jint(id),
        pm::<std::os::raw::c_char>(buf),
        checked_u32_from_jint(capacity),
    ) as jint
});

jni!(int fluidCopyCpuReason(long world, int id, long buf, int capacity) {
    pp::fluid_copy_cpu_reason(
        wcp(world),
        id_from_jint(id),
        pm::<std::os::raw::c_char>(buf),
        checked_u32_from_jint(capacity),
    ) as jint
});
