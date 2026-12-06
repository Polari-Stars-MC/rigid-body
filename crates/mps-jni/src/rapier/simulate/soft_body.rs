//! `rapier` / `simulate` / `soft_body`: 7 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean softBodyApplyParticleImpulse(long world, int id, int index, double fx, double fy, double fz) { sb::soft_body_apply_particle_impulse(wm(world), id as u32, index as u32, fx, fy, fz).0 as jbyte });

jni!(int softBodyStepMassSpring(long world, int id, double dt) {
    sb::soft_body_step_mass_spring(wm(world), id as u32, dt) as jint
});

jni!(int softBodyStepImplicit(long world, int id, double dt) {
    sb::soft_body_step_implicit(wm(world), id as u32, dt) as jint
});

// ── Phase 7: wind field / air drag + sleep + diagnostics ────────────
jni!(boolean softBodyApplyWind(long world, int id, double ax, double ay, double az, double drag) { sb::soft_body_apply_wind(wm(world), id as u32, Vec3 { x: ax, y: ay, z: az }, drag).0 as jbyte });

jni!(boolean softBodySleep(long world, int id) { sb::soft_body_sleep(wm(world), id as u32).0 as jbyte });

jni!(boolean softBodyWake(long world, int id) { sb::soft_body_wake(wm(world), id as u32).0 as jbyte });

// Phase 28: manual-trigger behavior FFI + spring-force readback
jni!(boolean softBodyApplyPlasticity(long world, int id) { sb::soft_body_apply_plasticity(wm(world), id as u32).0 as jbyte });
