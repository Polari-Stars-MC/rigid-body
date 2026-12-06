//! `rapier` / `simulate` / `vehicle`: 1 JNI entry.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean vehicleControllerUpdate(long world, int id, double dt) {
    vc::vehicle_controller_update(wm(world), u32_from_jint(id), dt).0 as jbyte
});
