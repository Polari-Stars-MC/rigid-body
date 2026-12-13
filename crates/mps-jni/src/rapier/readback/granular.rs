//! `rapier` / `readback` / `granular`: 1 JNI entry.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int softGranularReadParticles(long world, int id, long out_pos, long out_vel, int capacity) {
    gr::granular_read_particles(wcp(world), id as u32, pm::<Vec3>(out_pos), pm::<Vec3>(out_vel), checked_u32_from_jint(capacity)) as jint
});
