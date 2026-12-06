//! `rapier` / `simulate` / `disasters`: 2 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Advance all disaster sources (storm-centre translation, hail RNG grid walk); call it every frame before apply.
jni!(int disasterAdvance(long world, double dt) {
    dis::disaster_advance(wm(world), dt) as jint
});

// Apply wind drag + hail impacts. Passing 0 for air_density uses the ISA sea-level default of 1.225 kg/m³.
// The counters have "this call" semantics.
jni!(int disasterApplyForces(long world, double air_density, double drag_coefficient, double reference_area, double dt, int wake_up, long out_body_count, long out_impact_count) {
    dis::disaster_apply_forces(
        wm(world),
        air_density,
        drag_coefficient,
        reference_area,
        dt,
        jb(wake_up),
        pm::<u32>(out_body_count),
        pm::<u32>(out_impact_count),
    ) as jint
});
