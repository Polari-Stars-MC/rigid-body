//! `rapier` / `lifecycle` / `rope_knot`: 3 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// ---- Rope knot / weaving systems ----
// `control_points` is a `long` to an array of 24-byte Vec3 entries.
jni!(long ropeKnotCreate(long world, int pattern, int strand_count, long control_points, int control_point_count, double radius, double stiffness, double self_friction, double density) {
    handle_or_fail(rk::rope_knot_create(wm(world), pattern as u32, checked_u32_from_jint(strand_count),
        p::<Vec3>(control_points), checked_u32_from_jint(control_point_count),
        radius, stiffness, self_friction, density) as u64)
});

jni!(boolean ropeKnotBuild(long world, int id, double sx, double sy, double sz, double ex, double ey, double ez) {
    rk::rope_knot_build(wm(world), u32_from_jint(id), v3(sx,sy,sz), v3(ex,ey,ez)).0 as jbyte
});

jni!(boolean ropeKnotRemove(long world, int id) {
    rk::rope_knot_remove(wm(world), u32_from_jint(id)).0 as jbyte
});
