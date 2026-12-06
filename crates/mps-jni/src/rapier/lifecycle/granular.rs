//! `rapier` / `lifecycle` / `granular`: 3 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Granular body (granular.rs): a DEM particle cloud (radial spring-damper repulsion + Coulomb friction).
// world_step advances every granular body automatically; softGranularStep is the optional manual substep hook.
jni!(long softGranularCreate(long world, double gx, double gy, double gz, double particle_radius, double normal_stiffness, double normal_damping, double friction, double tangential_damping) {
    id_or_fail(gr::granular_create(wm(world), v3(gx, gy, gz), particle_radius, normal_stiffness, normal_damping, friction, tangential_damping))
});

jni!(long softGranularAddParticle(long world, int id, double x, double y, double z, double vx, double vy, double vz, double mass, double radius) {
    id_or_fail(gr::granular_add_particle(wm(world), id as u32, x, y, z, vx, vy, vz, mass, radius))
});

// Phase 37: voxel digging -> grain generation interlock (dig_grain_body = u32::MAX unlinks).
jni!(boolean softGranularLinkVoxelDig(long world, int dig_grain_body, double grain_mass, double grain_radius) {
    gr::granular_link_voxel_dig(wm(world), dig_grain_body as u32, grain_mass, grain_radius).0 as jbyte
});
