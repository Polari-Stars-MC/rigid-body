//! `rapier` / `simulate` / `granular`: 1 JNI entry.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean softGranularStep(long world, int id, double dt) {
    gr::granular_step(wm(world), id as u32, dt).0 as jbyte
});
