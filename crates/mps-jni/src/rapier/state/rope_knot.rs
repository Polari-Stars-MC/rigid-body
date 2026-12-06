//! `rapier` / `state` / `rope_knot`: 2 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean ropeKnotSetWind(long world, int id, double wx, double wy, double wz) {
    rk::rope_knot_set_wind(wm(world), u32_from_jint(id), v3(wx,wy,wz)).0 as jbyte
});

jni!(int ropeKnotStrandSoftBody(long world, int id, int strand_index) {
    rk::rope_knot_strand_soft_body(wm(world), u32_from_jint(id), u32_from_jint(strand_index)) as jint
});
