//! `rapier` / `simulate` / `fluid`: 2 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// =========================================================================
// Fluid dynamics — AABB drag & buoyancy
// =========================================================================
jni!(boolean fluidApplyAabbForces(long world, long body, double center_x, double center_y, double center_z, double half_x, double half_y, double half_z, double density, double linear_drag, double quadratic_drag, double angular_drag, double flow_x, double flow_y, double flow_z, double gravity_x, double gravity_y, double gravity_z, double body_half_x, double body_half_y, double body_half_z, double body_volume, int wake_up, long out_report) {
    fluid_jni::fluid_apply_aabb_forces(wm(world), body as RRaw,
        FluidVolume { center: v3(center_x, center_y, center_z), half_extents: v3(half_x, half_y, half_z), density, linear_drag, quadratic_drag, angular_drag, flow_velocity: v3(flow_x, flow_y, flow_z), gravity: v3(gravity_x, gravity_y, gravity_z) },
        v3(body_half_x, body_half_y, body_half_z), body_volume, jb(wake_up),
        pm::<FluidForceReport>(out_report)).0 as jbyte
});

// =========================================================================
// SPH particle pipeline — one step of the fluid world
// =========================================================================
// The force fields registered through `fluidForceFieldAdd*` are applied here,
// so a host that pushes forces every frame calls `worldStep` for the rigid
// bodies and `fluidStep` for the cloud, in that order.
jni!(boolean fluidStep(long world, int id, double dt) {
    fs::fluid_step(wm(world), id_from_jint(id), dt).0 as jbyte
});
