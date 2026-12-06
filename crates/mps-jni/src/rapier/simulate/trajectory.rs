//! `rapier` / `simulate` / `trajectory`: 1 JNI entry.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// =========================================================================
// Trajectory — projectile ballistics
// =========================================================================
jni!(boolean trajectoryApplyForcesToBody(long world, long body, double gravity_x, double gravity_y, double gravity_z, double flow_x, double flow_y, double flow_z, double mass, double ref_area, double density, double drag_coeff, double lift_coeff, double lift_x, double lift_y, double lift_z, int wake_up, long out_report) {
    traj_jni::trajectory_apply_forces_to_body(wm(world), body as RRaw,
        TrajectoryEnvironment { gravity: v3(gravity_x, gravity_y, gravity_z), flow_velocity: v3(flow_x, flow_y, flow_z), mass, reference_area: ref_area, density, drag_coefficient: drag_coeff, lift_coefficient: lift_coeff, lift_direction: v3(lift_x, lift_y, lift_z) },
        jb(wake_up), pm::<TrajectoryForceReport>(out_report)).0 as jbyte
});
