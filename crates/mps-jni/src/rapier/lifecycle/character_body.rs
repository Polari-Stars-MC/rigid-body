//! `rapier` / `lifecycle` / `character_body`: 2 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// ---- Character body (third body type) ----
jni!(long characterBodyCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz) {
    handle_or_fail(cb_::character_body_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz)) as u64)
});

jni!(boolean characterBodyDestroy(long world, int id) {
    cb_::character_body_destroy(wm(world), u32_from_jint(id)).0 as jbyte
});
