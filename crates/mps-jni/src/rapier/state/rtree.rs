//! `rapier` / `state` / `rtree`: 2 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int rtreeLen(long tree) { rt::rtree_len(cp::<RTH>(tree)) as jint });

jni!(void rtreeRebuild(long tree) { rt::rtree_rebuild(m::<RTH>(tree)); });
