//! `rapier` / `simulate` / `tire_model`: 1 JNI entry.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean tireModelUpdate(long world, int id, double dt) {
    tm::tire_model_update(wm(world), u32_from_jint(id), dt).0 as jbyte
});
