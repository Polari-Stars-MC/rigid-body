//! `rapier` / `simulate` / `world`: 9 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(void worldStep(long world, double delta_seconds) { wo::world_step(wm(world), delta_seconds); });

// `solver_iterations` / `ccd_substeps` are counts (checked: the core accepts `0..=255`
// and a negative `jint` must not arrive as 4.29e9); `collision_events` /
// `contact_force_events` / `enable_ccd` / `enable_sleeping` are 0/1 flags and stay as
// plain casts.
jni!(boolean worldApplyRuntimeSettings(long world, int solver_iterations, int ccd_substeps, int collision_events, int contact_force_events, int enable_ccd, int enable_sleeping) { wo::world_apply_runtime_settings(wm(world), checked_u32_from_jint(solver_iterations), checked_u32_from_jint(ccd_substeps), collision_events as u32, contact_force_events as u32, enable_ccd as u32, enable_sleeping as u32).0 as jbyte });

// Floating-origin auto recenter (see §2): once the pivot body is more than `threshold`
// metres from the world origin, translate every rigid body pose by `-pivot` (velocity/gravity unchanged).
// Returns 1 = performed, with `out_offset` (3×f64 native buffer, 24 bytes) receiving the actual translation;
// 0 = not performed. When it returns 0 the error details are in `abiLastErrorCode`: invalid threshold
// (ERR_INVALID_ARGUMENT), dead pivot handle (ERR_NOT_FOUND), or the world contains
// soft bodies/fluids/granular bodies/is recording (ERR_UNSUPPORTED; no half translation is done).
jni!(int worldAutoRecenter(long world, long pivot, double threshold, long out_offset) {
    unsafe {
        wo::world_auto_recenter(wm(world), pivot as u64, threshold, pm::<Vec3>(out_offset)) as jint
    }
});

jni!(int worldWakeRegion(long world, double x, double y, double z, double radius) { wo::world_wake_region(wm(world), v3(x,y,z), radius) as jint });

jni!(int worldUpdateBodyPoses(long world, long handles, long values, int count, int wake_up) { wo::world_update_body_poses(wm(world), p::<RRaw>(handles), p::<f64>(values), checked_u32_from_jint(count), jb(wake_up)) as jint });

jni!(int worldUpdateBodyPosesBehind(long world, long handles, long values, int count, int wake_up) { wo::world_update_body_poses_behind(wm(world), p::<RRaw>(handles), p::<f64>(values), checked_u32_from_jint(count), jb(wake_up)) as jint });

jni!(int worldUpdateBodyVelocities(long world, long handles, long values, int count, int wake_up) { wo::world_update_body_velocities(wm(world), p::<RRaw>(handles), p::<f64>(values), checked_u32_from_jint(count), jb(wake_up)) as jint });

// Whether `worldStep` clears the accumulated user force after stepping.
jni!(boolean worldGetClearUserForceAfterStep(long world) { wo::world_get_clear_user_force_after_step(wcp(world)).0 as jbyte });

// Set the clear-user-force-after-step flag (takes the world gate).
jni!(boolean worldSetClearUserForceAfterStep(long world, boolean enabled) { wo::world_set_clear_user_force_after_step(wm(world), jb(enabled as jint)).0 as jbyte });
