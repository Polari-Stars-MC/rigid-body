//! `rapier` / `state` / `tire_model`: 2 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean tireModelSetParams(long world, int id, int wheel_index, double peak_mu_long, double peak_mu_lat, double peak_slip_ratio, double peak_slip_angle, double load_sensitivity, double ellipse_factor) {
    tm::tire_model_set_params(wm(world), u32_from_jint(id), u32_from_jint(wheel_index),
        peak_mu_long, peak_mu_lat, peak_slip_ratio, peak_slip_angle, load_sensitivity, ellipse_factor).0 as jbyte
});

jni!(boolean tireModelGetForces(long world, int id, int wheel_index, long out_fx, long out_fy) {
    tm::tire_model_get_forces(wm(world), u32_from_jint(id), u32_from_jint(wheel_index),
        pm::<f64>(out_fx), pm::<f64>(out_fy)).0 as jbyte
});
