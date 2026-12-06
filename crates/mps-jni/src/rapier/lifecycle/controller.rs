//! `rapier` / `lifecycle` / `controller`: 2 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long characterControllerCreate() { ptr_or_fail(cc::character_controller_create()) });

jni!(void characterControllerDestroy(long controller) { cc::character_controller_destroy(m::<CCH>(controller)); });
