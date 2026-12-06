//! `rapier` / `lifecycle` / `servo_body`: 2 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// ---- PD/PID servo body (sixth body type) ----
jni!(long servoBodyCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz, double kp, double kd, double ki, int axes) {
    handle_or_fail(sv::servo_body_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz), kp, kd, ki, axes as u8) as u64)
});

jni!(boolean servoBodyDestroy(long world, int id) {
    sv::servo_body_destroy(wm(world), u32_from_jint(id)).0 as jbyte
});
