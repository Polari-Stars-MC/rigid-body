//! `cosmos` / `lifecycle` / `builder`: 3 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Explicitly release an **uninserted** builder. After inserting via `cosmosInsertBody` ownership has
// already transferred; do **not** call this function again (it would double-free).
jni_space!(void cosmosBuilderDestroy(long builder) {
    // The C entry unregisters before freeing. A second destroy, or a destroy of
    // a builder that was already inserted, is refused and does not free again.
    mps_cosmos::ffi::cosmos_builder_destroy(
        builder as isize as *mut mps_cosmos::bodies::CosmosRigidBodyBuilder,
    );
});

// One shot: insert the builder and register its mass as an n-body source. Builder ownership transfers
// (do not call `cosmosBuilderDestroy` after insertion). Returns the packed body handle, or **-1 on failure**
// (a null world or a null builder). 0 is a legitimate handle - the first inserted body - so it is *not* the
// failure value (`handle_or_fail` maps the internal 0 handle onto the packed non-zero form).
jni_space!(long cosmosWorldInsertBodyAsGravitySource(long world, long builder, double mass) {
    // The C entry checks the world and takes the builder out of the registry
    // before freeing it, so this path cannot double-free a stale builder.
    handle_or_fail(mps_cosmos::ffi::cosmos_world_insert_body_as_gravity_source(
        world as isize as *mut CosmosWorld,
        builder as isize as *mut mps_cosmos::bodies::CosmosRigidBodyBuilder,
        mass,
    ))
});

// Insert the builder and return the packed body handle, or **-1 on failure** (0 is a legitimate handle).
// Builder ownership transfers.
jni_space!(long cosmosWorldInsertBody(long world, long builder) {
    handle_or_fail(mps_cosmos::ffi::cosmos_world_insert_body(
        world as isize as *mut CosmosWorld,
        builder as isize as *mut mps_cosmos::bodies::CosmosRigidBodyBuilder,
    ))
});
