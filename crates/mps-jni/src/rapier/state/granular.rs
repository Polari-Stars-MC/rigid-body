//! `rapier` / `state` / `granular`: 3 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long softGranularParticleCount(long world, int id) {
    gr::granular_particle_count(wcp(world), id as u32) as jlong
});

jni!(boolean softGranularGetVoxelDigLink(long world, long out_body, long out_mass, long out_radius) {
    gr::granular_get_voxel_dig_link(wcp(world), pm::<u32>(out_body), pm::<f64>(out_mass), pm::<f64>(out_radius)).0 as jbyte
});

// Phase 38: granular <-> rigid-body collision coupling (one gravity_scale=0 proxy sphere per particle).
jni!(boolean softGranularEnableCollision(long world, int id, double particle_radius, int enabled) {
    gr::granular_enable_collision(wm(world), id as u32, particle_radius, jb(enabled)).0 as jbyte
});
