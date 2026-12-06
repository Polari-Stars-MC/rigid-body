//! `anvilkit` / `state` / `anvilkit`: 3 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

#[cfg(feature = "anvilkit-bridge")]
use crate::prelude::*;

#[cfg(feature = "anvilkit-bridge")]
jni!(boolean anvilKitAppSetTransform(long app, long entity_bits, double tx, double ty, double tz, double qi, double qj, double qk, double qw) {
    ak::anvilkit_app_set_transform(m::<AKH>(app), entity_bits as u64, v3(tx, ty, tz), qt(qi, qj, qk, qw)).0 as jbyte
});

#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppEntityToBody(long app, long entity_bits) {
    handle_or_fail(ak::anvilkit_app_entity_to_body(cp::<AKH>(app), entity_bits as u64) as u64)
});

#[cfg(feature = "anvilkit-bridge")]
jni!(long anvilKitAppEntityToCollider(long app, long entity_bits) {
    handle_or_fail(ak::anvilkit_app_entity_to_collider(cp::<AKH>(app), entity_bits as u64) as u64)
});
