//! `rapier` / `lifecycle` / `articulation`: 1 JNI entry.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Articulation body (articulation.rs): a chain of spherical rigid bodies + multibody revolute implicit spring-servo joints.
// Link handles interoperate with the existing rigid_body_*/force FFIs; changing the target at runtime relocates the spring rest.
jni!(long softArticulationCreate(long world, double bx, double by, double bz, double dx, double dy, double dz, double ax, double ay, double az, int link_count, double link_radius, double link_mass, long target_angles, int targets_len, double stiffness) {
    id_or_fail(ar::articulation_body_create(
        wm(world),
        v3(bx, by, bz),
        v3(dx, dy, dz),
        v3(ax, ay, az),
        checked_u32_from_jint(link_count),
        link_radius,
        link_mass,
        p::<f64>(target_angles),
        checked_u32_from_jint(targets_len),
        stiffness,
        0.0,
    ))
});
