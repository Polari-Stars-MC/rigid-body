//! `rapier` / `lifecycle` / `tire_model`: 2 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// ---- Tire model (Pacejka-style layer over the vehicle controller) ----
jni!(long tireModelCreate(long world, int vehicle_id, int wheel_count) {
    handle_or_fail(tm::tire_model_create(wm(world), u32_from_jint(vehicle_id), checked_u32_from_jint(wheel_count)) as u64)
});

jni!(boolean tireModelRemove(long world, int id) {
    tm::tire_model_remove(wm(world), u32_from_jint(id)).0 as jbyte
});
