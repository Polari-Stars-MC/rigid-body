//! `rapier` / `state` / `volcano`: 2 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Query a rigid body's temperature (K). Bodies that were never tracked return ERR_NOT_FOUND (3).
jni!(int volcanoBodyTemperature(long world, long body, long out_temp) {
    vol::volcano_body_temperature(wm(world), body as RRaw, pm::<f64>(out_temp)) as jint
});

// Script-override a rigid body's temperature (K); creates the thermal state if absent.
jni!(int volcanoSetBodyTemperature(long world, long body, double temperature) {
    vol::volcano_set_body_temperature(wm(world), body as RRaw, temperature) as jint
});
