//! `rapier` / `lifecycle` / `rope`: 1 JNI entry.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Rope body (rope.rs): a point-mass chain laid out along the start->end line + XPBD distance constraints; when unilateral is non-zero
// the compression-side compliance is set to 1e9 (a cable: resists tension, not compression). Anchoring / winching / read-back reuse
// softBodyAttachParticle / softBodyScaleRestLength / softBodyReadParticles.
jni!(long softRopeCreate(long world, int segments, double sx, double sy, double sz, double ex, double ey, double ez, double particle_mass, double stretch_compliance, double slack, int iterations, int unilateral, int pin_mode) {
    handle_or_fail(rp::soft_rope_create(
        wm(world),
        rp::RopeDesc {
            segments: checked_u32_from_jint(segments),
            start: v3(sx, sy, sz),
            end: v3(ex, ey, ez),
            particle_mass,
            stretch_compliance,
            slack,
            iterations: checked_u32_from_jint(iterations),
            unilateral: jb(unilateral),
            pin_mode: pin_mode as u32,
        },
    ) as u64)
});
