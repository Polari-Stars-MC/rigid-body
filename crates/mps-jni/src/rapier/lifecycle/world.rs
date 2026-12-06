//! `rapier` / `lifecycle` / `world`: 5 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// World management
jni!(long worldCreate(double gravity_x, double gravity_y, double gravity_z) { to_jlong(wo::world_create(v3(gravity_x, gravity_y, gravity_z))) });

jni!(void worldDestroy(long world) { wo::world_destroy(wm(world)); });

#[cfg(feature = "relative-force")]
jni!(boolean worldRemoveRelativeForce(long world, long handle) { wo::world_remove_relative_force(wm(world), handle as RRaw).0 as jbyte });

// =========================================================================
// Shared Arena — zero-JNI physics state read/write
// =========================================================================
jni!(boolean worldCreateSharedArena(long world, int max_bodies, int max_colliders, int max_events, int max_commands, long out_address, long out_size) {
    wo::world_create_shared_arena(wm(world), u32_from_jint(max_bodies), u32_from_jint(max_colliders), u32_from_jint(max_events), u32_from_jint(max_commands), pm::<u64>(out_address), pm::<u64>(out_size)).0 as jbyte
});

jni!(void worldDestroySharedArena(long world) { wo::world_destroy_shared_arena(wm(world)); });
