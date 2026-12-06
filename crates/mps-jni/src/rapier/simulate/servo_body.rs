//! `rapier` / `simulate` / `servo_body`: 1 JNI entry.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean servoBodyUpdate(long world, int id, double dt) {
    sv::servo_body_update(wm(world), u32_from_jint(id), dt).0 as jbyte
});
