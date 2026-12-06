//! `cosmos` / `lifecycle` / `builder`: 3 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::cosmos::support::*;
use crate::prelude::*;

// Explicitly release an **uninserted** builder. After inserting via `cosmosInsertBody` ownership has
// already transferred; do **not** call this function again (it would double-free).
jni_space!(void cosmosBuilderDestroy(long builder) {
    if builder != 0 { drop(unsafe { Box::from_raw(builder as *mut RigidBodyBuilder) }); }
});

// One shot: insert the builder and register its mass as an n-body source. Builder ownership transfers
// (do not call `cosmosBuilderDestroy` after insertion). Returns the packed body handle (0 = failure).
jni_space!(long cosmosWorldInsertBodyAsGravitySource(long world, long builder, double mass) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return -1; };
    if builder == 0 { return -1; }
    let b = *unsafe { Box::from_raw(builder as *mut RigidBodyBuilder) };
    handle_or_fail(pack_handle(w.insert_body_as_gravity_source(b, mass)) as u64)
});

// Insert the builder and return the packed body handle (0 = failure). Builder ownership transfers.
jni_space!(long cosmosWorldInsertBody(long world, long builder) {
    let w = unsafe { (world as *mut CosmosWorld).as_mut() };
    let Some(w) = w else { return -1; };
    if builder == 0 { return -1; }
    let b = *unsafe { Box::from_raw(builder as *mut RigidBodyBuilder) };
    handle_or_fail(pack_handle(w.insert_body(b)) as u64)
});
