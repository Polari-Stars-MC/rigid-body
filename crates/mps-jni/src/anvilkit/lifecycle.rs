//! `anvilkit` / `lifecycle` / `anvilkit`: 7 JNI entries.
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

#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppSpawnSoftBody(long app, long world, long entity_bits, double particle_mass, double stiffness, double damping, int pin) {
    id_or_fail(ak::anvilkit_app_spawn_soft_body(m::<AKH>(app), wm(world), entity_bits as u64, particle_mass, stiffness, damping, jb(pin)))
});

#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppCreateConstraint(long app, long world, long entity1_bits, long entity2_bits, int joint_type, double ax, double ay, double az, double b, double c, int wake_up) {
    handle_or_fail(ak::anvilkit_app_create_constraint(m::<AKH>(app), wm(world), entity1_bits as u64, entity2_bits as u64, u32_from_jint(joint_type), v3(ax, ay, az), b, c, jb(wake_up)))
});

#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppRemoveConstraint(long app, long world, long constraint_id, int wake_up) {
    ak::anvilkit_app_remove_constraint(m::<AKH>(app), wm(world), constraint_id as u64, jb(wake_up)).0 as jbyte
});
