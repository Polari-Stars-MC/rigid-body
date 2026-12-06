//! `rapier` / `readback` / `collider`: 1 JNI entry.
//!
//! Purpose: reading the native side back into Java: buffers, arrays, snapshots, state blobs.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long worldCopyCollider(long world, long handle)  { handle_or_fail(col::world_copy_collider(wm(world), handle as CRaw) as u64) });
