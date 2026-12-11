//! `rapier` / `state` / `world`: 27 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int worldGetPipelineTimings(long world, long out_values, int capacity) { wo::world_get_pipeline_timings(wcp(world), pm::<f64>(out_values), checked_u32_from_jint(capacity)) as jint });

jni!(int worldSetRegionActive(long world, double x, double y, double z, double radius, boolean active) { wo::world_set_region_active(wm(world), v3(x,y,z), radius, if active != 0 { mps_core::rapier::ffi::Bool::TRUE } else { mps_core::rapier::ffi::Bool::FALSE }) as jint });

jni!(boolean worldSetRegionStepInterval(long world, double x, double y, double z, double radius, int interval) { wo::world_set_region_step_interval(wm(world), v3(x,y,z), radius, interval as u32).0 as jbyte });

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

jni!(boolean worldSetIntegrationParameters(long world, double dt, int solver_iterations, int ccd_substeps) { wo::world_set_integration_parameters(wm(world), dt, u32_from_jint(solver_iterations), u32_from_jint(ccd_substeps)).0 as jbyte });

jni!(int worldGetIntegrationParameters(long world, long out_values, int capacity) { wo::world_get_integration_parameters(wcp(world), pm::<f64>(out_values), u32_from_jint(capacity)) as jint });

// Fixed-timestep stepping (s217): 0.0 disables it and keeps the variable-step
// behaviour; otherwise every host frame is banked and the world advances in
// exact `fixed_dt` substeps, clamped by `max_substeps` with the excess counted
// by `worldGetDroppedFixedSteps`.
jni!(boolean worldSetFixedStep(long world, double fixed_dt) { wo::world_set_fixed_step(wm(world), fixed_dt).0 as jbyte });

jni!(double worldGetFixedStep(long world) { wo::world_get_fixed_step(wcp(world)) });

jni!(boolean worldSetMaxSubsteps(long world, int max_substeps) { wo::world_set_max_substeps(wm(world), max_substeps as u32).0 as jbyte });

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
