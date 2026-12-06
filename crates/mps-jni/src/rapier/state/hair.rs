//! `rapier` / `state` / `hair`: 3 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean hairSystemSetWind(long world, int id, double wx, double wy, double wz) {
    hr::hair_system_set_wind(wm(world), u32_from_jint(id), v3(wx,wy,wz)).0 as jbyte
});

jni!(boolean hairSystemSetGravityScale(long world, int id, double scale) {
    hr::hair_system_set_gravity_scale(wm(world), u32_from_jint(id), scale).0 as jbyte
});

jni!(int hairSystemStrandSoftBody(long world, int id, int strand_index) {
    hr::hair_system_strand_soft_body(wm(world), u32_from_jint(id), u32_from_jint(strand_index)) as jint
});
