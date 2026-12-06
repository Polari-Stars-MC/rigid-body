//! `abi` / `state` / `bridge`: 2 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean bridgeVec3ToSlot(double x, double y, double z, long slot) {
    unsafe { br::write_vec3_to_slot(slot, v3(x, y, z)) }.into()
});

jni!(boolean bridgeQuatToSlot(double i, double j, double k, double w, long slot) {
    unsafe { br::write_quat_to_slot(slot, qt(i, j, k, w)) }.into()
});
