//! `rapier` / `simulate` / `rigid_body`: 7 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean rigidBodyResetForce(long world, long body, int wake_up) { rb::rigid_body_reset_force(wm(world), body as RRaw, jb(wake_up)).0 as jbyte });

jni!(boolean rigidBodyResetTorque(long world, long body, int wake_up) { rb::rigid_body_reset_torque(wm(world), body as RRaw, jb(wake_up)).0 as jbyte });

jni!(boolean rigidBodyApplyImpulse(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_apply_impulse(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });

jni!(boolean rigidBodyApplyTorqueImpulse(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_apply_torque_impulse(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });

jni!(boolean rigidBodySleep(long world, long body) { rb::rigid_body_sleep(wm(world), body as RRaw).0 as jbyte });

jni!(boolean rigidBodyWakeUp(long world, long body, int strong) { rb::rigid_body_wake_up(wm(world), body as RRaw, jb(strong)).0 as jbyte });

// ---- Force Queue (shared-memory zero-copy force application) ----
jni!(int rigidBodyConsumeForceQueue(long world, long queue) {
    rigid_body_consume_force_queue(wm(world), pm::<ForceQueueHeader>(queue)) as jint
});
