//! `anvilkit` / `lifecycle` / `anvilkit`: 4 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

#[cfg(feature = "anvilkit-bridge")]
use crate::prelude::*;

#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppCreate() { ptr_or_fail(ak::anvilkit_app_create()) });

#[cfg(feature = "anvilkit-bridge")]
jni!(void anvilKitAppDestroy(long app) { ak::anvilkit_app_destroy(m::<AKH>(app)); });

#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppSpawnBody(long app, double tx, double ty, double tz, double qi, double qj, double qk, double qw, int status) {
    handle_or_fail(ak::anvilkit_app_spawn_body(m::<AKH>(app), v3(tx, ty, tz), qt(qi, qj, qk, qw), u32_from_jint(status)) as u64)
});

#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppSpawnBodyWithCollider(long app, double tx, double ty, double tz, double qi, double qj, double qk, double qw, int status, int shape_type, double a, double b, double c, double d) {
    handle_or_fail(ak::anvilkit_app_spawn_body_with_collider(m::<AKH>(app), v3(tx, ty, tz), qt(qi, qj, qk, qw), u32_from_jint(status), sd(shape_type, a, b, c, d)) as u64)
});
