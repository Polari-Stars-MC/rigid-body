//! `rapier` / `readback` / `rigid_body`: 1 JNI entry.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long worldCopyRigidBody(long world, long handle) { handle_or_fail(rb::world_copy_rigid_body(wm(world), handle as RRaw) as u64) });
