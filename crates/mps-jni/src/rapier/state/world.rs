//! `rapier` / `state` / `world`: 41 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.
//!
//! The last four entries are the write half of the lock-free plumbing: the
//! mirror snapshot and the command ingress are reserved here and read back in
//! `readback/world.rs` (`worldMirrorStats` / `worldBodyPoseMirror` /
//! `worldMirrorPoseBlend` / `worldMirrorTick` / `worldIngressStats` /
//! `worldIngressPending`). Before they existed Java could not switch either ring
//! on at all, which left the diagnostics answering `0` for every host.

use mps_core::rapier::ingress as ing;
use mps_core::rapier::mirror as mir;

use crate::prelude::*;

jni!(int worldGetPipelineTimings(long world, long out_values, int capacity) { wo::world_get_pipeline_timings(wcp(world), pm::<f64>(out_values), checked_u32_from_jint(capacity)) as jint });

jni!(int worldSetRegionActive(long world, double x, double y, double z, double radius, boolean active) { wo::world_set_region_active(wm(world), v3(x,y,z), radius, if active != 0 { mps_core::rapier::ffi::Bool::TRUE } else { mps_core::rapier::ffi::Bool::FALSE }) as jint });

// `interval` is a step count, not a tag: a negative one would have become 4.29e9
// steps between two region refreshes.
jni!(boolean worldSetRegionStepInterval(long world, double x, double y, double z, double radius, int interval) { wo::world_set_region_step_interval(wm(world), v3(x,y,z), radius, checked_u32_from_jint(interval)).0 as jbyte });

jni!(boolean worldSetRegionPriority(long world, double x, double y, double z, double radius, int priority) { wo::world_set_region_priority(wm(world), v3(x, y, z), radius, priority).0 as jbyte });

jni!(boolean worldInvalidateRegionIndex(long world) { wo::world_invalidate_region_index(wm(world)).0 as jbyte });

jni!(int worldGetRegionBodyCount(long world, double x, double y, double z, double radius) { wo::world_get_region_body_count(wcp(world), v3(x,y,z), radius) as jint });

jni!(boolean rigidBodySetSimulationDomain(long world, long body, int domain) { wo::rigid_body_set_simulation_domain(wm(world), body as u64, domain as u32).0 as jbyte });

jni!(int worldSetDomainActive(long world, int domain, boolean active) { wo::world_set_domain_active(wm(world), domain as u32, if active != 0 { mps_core::rapier::ffi::Bool::TRUE } else { mps_core::rapier::ffi::Bool::FALSE }) as jint });

jni!(int worldDomainBodyCount(long world, int domain) { wo::world_domain_body_count(wcp(world), domain as u32) as jint });

jni!(void worldSetGravity(long world, double x, double y, double z) { wo::world_set_gravity(wm(world), v3(x, y, z)); });

jni_e_c!(double_array worldGetGravity(env _env, class _class, long world) { vec3_to_j_double_array(_env, wo::world_get_gravity(wcp(world))) });

jni!(void worldGetGravityOut(long world, long out_gravity) { wo::world_get_gravity_out(wcp(world), pm::<Vec3>(out_gravity)); });

jni!(int worldGetRigidBodySetSize(long world) { wo::world_get_rigid_body_set_size(wcp(world)) });

jni!(int worldGetColliderSetSize(long world) { wo::world_get_collider_set_size(wcp(world)) });

jni!(boolean worldSetIntegrationParameters(long world, double dt, int solver_iterations, int ccd_substeps) { wo::world_set_integration_parameters(wm(world), dt, checked_u32_from_jint(solver_iterations), checked_u32_from_jint(ccd_substeps)).0 as jbyte });

jni!(int worldGetIntegrationParameters(long world, long out_values, int capacity) { wo::world_get_integration_parameters(wcp(world), pm::<f64>(out_values), checked_u32_from_jint(capacity)) as jint });

// Fixed-timestep stepping (s217): 0.0 disables it and keeps the variable-step
// behaviour; otherwise every host frame is banked and the world advances in
// exact `fixed_dt` substeps, clamped by `max_substeps` with the excess counted
// by `worldGetDroppedFixedSteps`.
jni!(boolean worldSetFixedStep(long world, double fixed_dt) { wo::world_set_fixed_step(wm(world), fixed_dt).0 as jbyte });

jni!(double worldGetFixedStep(long world) { wo::world_get_fixed_step(wcp(world)) });

jni!(boolean worldSetMaxSubsteps(long world, int max_substeps) { wo::world_set_max_substeps(wm(world), checked_u32_from_jint(max_substeps)).0 as jbyte });

jni!(int worldGetMaxSubsteps(long world) { wo::world_get_max_substeps(wcp(world)) as jint });

jni!(long worldGetDroppedFixedSteps(long world) { wo::world_get_dropped_fixed_steps(wcp(world)) as jlong });

#[cfg(feature = "relative-force")]
jni!(boolean worldSetRelativeForceEnabled(long world, long handle, int enabled, double lx, double ly, double lz) { wo::world_set_relative_force_enabled(wm(world), handle as RRaw, jb(enabled), v3(lx, ly, lz)).0 as jbyte });

#[cfg(feature = "relative-force")]
jni!(boolean worldGetRelativeForceEnabled(long world, long handle) { wo::world_get_relative_force_enabled(wcp(world), handle as RRaw).0 as jbyte });

#[cfg(feature = "relative-force")]
jni_e_c!(double_array worldGetRelativeForceLocalPoint(env _env, class _class, long world, long handle) { vec3_to_j_double_array(_env, wo::world_get_relative_force_local_point(wcp(world), handle as RRaw)) });

#[cfg(feature = "relative-force")]
jni!(boolean worldSetRelativeForceLocalPoint(long world, long handle, double lx, double ly, double lz) { wo::world_set_relative_force_local_point(wm(world), handle as RRaw, v3(lx, ly, lz)).0 as jbyte });

jni!(long worldGetSharedArenaAddress(long world) { wo::world_get_shared_arena_address(wcp(world)) as jlong });

jni!(long worldGetSharedArenaSize(long world) { wo::world_get_shared_arena_size(wcp(world)) as jlong });

jni!(int worldCommandCapacity() { wo::world_command_capacity() as jint });

jni!(int worldCommandRingBytes() { wo::world_command_ring_bytes() as jint });

jni!(int worldCommandSlotSize() { wo::world_command_slot_size() as jint });

jni!(int worldCommandWriteOutBytes() { wo::world_command_write_out_bytes() as jint });

jni!(int worldCommandWriteOutSlotSize() { wo::world_command_write_out_slot_size() as jint });

jni!(boolean worldDoubleBufferCreate(long world, long bytes) { wo::world_double_buffer_create(wm(world), bytes as u64).0 as jbyte });

jni!(long worldDoubleBufferWriteAddress(long world) { wo::world_double_buffer_write_address(wcp(world)) as jlong });

jni!(long worldDoubleBufferWriteOutAddress(long world) { wo::world_double_buffer_write_out_address(wcp(world)) as jlong });

jni!(int worldReadCommands(long world, int count) { wo::world_read_commands(wm(world), checked_u32_from_jint(count)) as jint });

jni!(long worldReadData(long world) { wo::world_double_buffer_refresh_read(wm(world)) as jlong });

// Reserve the pose mirror and switch lock-free pose reads on. `capacity` caps
// how many bodies one publish carries; a scene that outgrows it is counted - not
// dropped silently - in the overflow word of `worldMirrorStats`. Returns `false`
// for a null/stale world and for a capacity outside `1..=MAX_MIRROR_BODIES`
// (`0` included), and the negative `int` a Java caller can pass is reported as
// `ERR_INVALID_ARGUMENT` by `checked_u32_from_jint` instead of being wrapped into
// a huge `u32`. It takes the world gate, so enable it before the first step.
//
// Java name <-> C export: `worldMirrorEnable` <-> `world_mirror_enable`.
jni!(boolean worldMirrorEnable(long world, int capacity) {
    mir::world_mirror_enable(wm(world), checked_u32_from_jint(capacity)).0 as jbyte
});

// Turn the mirror off: later pose reads answer `0` with `ERR_UNSUPPORTED`. The
// reserved buffer stays allocated and is never freed, and enabling again
// allocates a fresh one on purpose (a reader may still be walking the old
// snapshot, so it is leaked rather than swapped out from under it). Takes the
// world gate.
//
// Java name <-> C export: `worldMirrorDisable` <-> `world_mirror_disable`.
jni!(boolean worldMirrorDisable(long world) {
    mir::world_mirror_disable(wm(world)).0 as jbyte
});

// Enable the lock-free command ingress with `capacity` slots (rounded up to a
// power of two). While it is on, `rigidBodyAddForce` / `rigidBodyAddTorque` stop
// taking the world gate: they queue a command that the next `worldStep` applies,
// which is what lets a producer thread write forces while a step runs. Returns
// `false` for a null/stale world and for a capacity outside
// `1..=MAX_INGRESS_SLOTS`; a full ring is reported per call as `ERR_CAPACITY`.
//
// Java name <-> C export: `worldIngressEnable` <-> `world_ingress_enable`.
jni!(boolean worldIngressEnable(long world, int capacity) {
    ing::world_ingress_enable(wm(world), checked_u32_from_jint(capacity)).0 as jbyte
});

// Disable the ingress. Commands already queued are still applied by the next
// step (the drain does not consult the enabled bit); further force and torque
// writes take the world gate again.
//
// Java name <-> C export: `worldIngressDisable` <-> `world_ingress_disable`.
jni!(boolean worldIngressDisable(long world) {
    ing::world_ingress_disable(wm(world)).0 as jbyte
});
