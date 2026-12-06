//! `rapier` / `lifecycle` / `joints`: 6 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long jointBuilderCreate(int joint_type, double ax, double ay, double az, double b, double c) {
    ptr_or_fail(jo::joint_builder_create(self::joint_type(joint_type), v3(ax, ay, az), b, c))
});

jni!(void jointBuilderDestroy(long builder) { jo::joint_builder_destroy(m::<JBH>(builder)); });

jni!(long worldInsertImpulseJoint(long world, long body1, long body2, long builder, int wake_up) { handle_or_fail(jo::world_insert_impulse_joint(wm(world), body1 as RRaw, body2 as RRaw, m::<JBH>(builder), jb(wake_up)) as u64) });

jni!(boolean worldRemoveImpulseJoint(long world, long handle, int wake_up) { jo::world_remove_impulse_joint(wm(world), handle as JRaw, jb(wake_up)).0 as jbyte });

// ---- multibody joint (the equation-of-motion variant) ----
jni!(long worldInsertMultibodyJoint(long world, long body1, long body2, long builder, int wake_up) {
    handle_or_fail(jo::world_insert_multibody_joint(wm(world), body1 as RRaw, body2 as RRaw, m::<JBH>(builder), jb(wake_up)))
});

jni!(boolean worldRemoveMultibodyJoint(long world, long handle, int wake_up) {
    jo::world_remove_multibody_joint(wm(world), handle as u64, jb(wake_up)).0 as jbyte
});
