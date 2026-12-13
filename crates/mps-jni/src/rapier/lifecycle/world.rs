//! `rapier` / `lifecycle` / `world`: 5 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// World management
jni!(long worldCreate(double gravity_x, double gravity_y, double gravity_z) { to_jlong(wo::world_create(v3(gravity_x, gravity_y, gravity_z))) });

// The Java listeners (`worldSetCollisionListener` / `worldSetContactForceListener`)
// outlive a step, so their global references must be released with the world
// that owns them. The C slots are cleared first; the boxed runtimes are freed
// only after `world_destroy` returns, because a slot that refused the
// unregistration (a step in flight) is only quiesced once the destroy has
// waited for that step.
jni!(void worldDestroy(long world) {
    let world_ptr = wm(world);
    if world_ptr.is_null() {
        // `wm` already reported a stale or forged handle as
        // `ERR_INVALID_ARGUMENT`. Only a literal zero is handed to the C entry,
        // which reports `ERR_NULL_POINTER`; calling it with a stale handle would
        // overwrite the precise code with the null one.
        if world == 0 {
            wo::world_destroy(world_ptr);
        }
        return;
    }
    let detached = crate::rapier::events::detach_world_listeners(world_ptr);
    wo::world_destroy(world_ptr);
    crate::rapier::events::release_detached(detached);
});

#[cfg(feature = "relative-force")]
jni!(boolean worldRemoveRelativeForce(long world, long handle) { wo::world_remove_relative_force(wm(world), handle as RRaw).0 as jbyte });

// =========================================================================
// Shared Arena — zero-JNI physics state read/write
// =========================================================================
jni!(boolean worldCreateSharedArena(long world, int max_bodies, int max_colliders, int max_events, int max_commands, long out_address, long out_size) {
    wo::world_create_shared_arena(wm(world), checked_u32_from_jint(max_bodies), checked_u32_from_jint(max_colliders), checked_u32_from_jint(max_events), checked_u32_from_jint(max_commands), pm::<u64>(out_address), pm::<u64>(out_size)).0 as jbyte
});

jni!(void worldDestroySharedArena(long world) { wo::world_destroy_shared_arena(wm(world)); });
