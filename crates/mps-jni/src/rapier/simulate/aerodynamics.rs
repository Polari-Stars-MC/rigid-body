//! `rapier` / `simulate` / `aerodynamics`: 1 JNI entry.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// =========================================================================
// Aerodynamics — surface & voxel force applications
// =========================================================================
jni!(boolean aeroApplySurfaces(long world, long body, double wind_x, double wind_y, double wind_z, double density, long surfaces, int surface_count, int wake_up, long out_report) {
    aero_jni::aero_apply_surfaces(wm(world), body as RRaw, v3(wind_x, wind_y, wind_z), density,
        p::<AeroSurface>(surfaces), checked_u32_from_jint(surface_count), jb(wake_up),
        pm::<AeroForceReport>(out_report)).0 as jbyte
});
