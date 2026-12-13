//! `rapier` / `lifecycle` / `balloon`: 1 JNI entry.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Balloon body (balloon.rs): closed UV sphere shell + the Phase 11 pressure model (applied in the XPBD predict step).
// Inflation/deflation reuse softBodySetPressure; wind / anchoring / read-back reuse the softBody* series.
jni!(long softBalloonCreate(long world, int rings, int segments, double cx, double cy, double cz, double radius, double particle_mass, double edge_compliance, double pressure, int iterations) {
    id_or_fail(bl::soft_balloon_create(
        wm(world),
        bl::BalloonDesc {
            rings: checked_u32_from_jint(rings),
            segments: checked_u32_from_jint(segments),
            center: v3(cx, cy, cz),
            radius,
            particle_mass,
            edge_compliance,
            pressure,
            iterations: checked_u32_from_jint(iterations),
        },
    ))
});
