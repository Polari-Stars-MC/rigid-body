//! `rapier` / `lifecycle` / `rigid_body`: 12 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// World insertion
jni!(long worldInsertRigidBody(long world, long memory_handle) { handle_or_fail(rb::world_insert_rigid_body(wm(world), m::<RB>(memory_handle)) as u64) });

jni!(boolean worldRemoveRigidBody(long world, long handle, int remove_attached_colliders) { rb::world_remove_rigid_body(wm(world), handle as RRaw, jb(remove_attached_colliders)).0 as jbyte });

jni!(boolean rigidBodySetNextKinematicRotation(long world, long body, double qi, double qj, double qk, double qw) { rb::rigid_body_set_next_kinematic_rotation(wm(world), body as RRaw, qt(qi, qj, qk, qw)).0 as jbyte });

jni!(void rigidBodyDestroyRaw(long rigid_body) { rb::rigid_body_destroy_raw(m::<RB>(rigid_body)); });

jni!(long rigidBodyBuilderCreate(int status) { ptr_or_fail(rb::rigid_body_builder_create(body_status(status))) });

jni!(long rigidBodyBuilderBuild(long builder) { ptr_or_fail(rb::rigid_body_builder_build(m::<RBH>(builder))) });

jni!(void rigidBodyBuilderDestroy(long builder) { rb::rigid_body_builder_destroy(m::<RBH>(builder)); });

jni!(boolean rigidBodyAddForce(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_add_force(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });

jni!(boolean rigidBodyAddForceAtPoint(long world, long body, double x, double y, double z, double px, double py, double pz, int wake_up) { rb::rigid_body_add_force_at_point(wm(world), body as RRaw, v3(x, y, z), v3(px, py, pz), jb(wake_up)).0 as jbyte });

#[cfg(feature = "relative-force")]
jni!(boolean rigidBodyAddForceAtLocalPoint(long world, long body, double x, double y, double z, double lx, double ly, double lz, int wake_up) { rb::rigid_body_add_force_at_local_point(wm(world), body as RRaw, v3(x, y, z), v3(lx, ly, lz), jb(wake_up)).0 as jbyte });

#[cfg(feature = "relative-force")]
jni!(boolean rigidBodyAddTorqueAtLocalPoint(long world, long body, double x, double y, double z, double lx, double ly, double lz, int wake_up) { rb::rigid_body_add_torque_at_local_point(wm(world), body as RRaw, v3(x, y, z), v3(lx, ly, lz), jb(wake_up)).0 as jbyte });

jni!(boolean rigidBodyAddTorque(long world, long body, double x, double y, double z, int wake_up) { rb::rigid_body_add_torque(wm(world), body as RRaw, v3(x, y, z), jb(wake_up)).0 as jbyte });
