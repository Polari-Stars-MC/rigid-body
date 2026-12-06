//! `rapier` / `lifecycle` / `rtree`: 5 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long rtreeCreate() { ptr_or_fail(rt::rtree_create()) });

jni!(void rtreeDestroy(long tree) { rt::rtree_destroy(m::<RTH>(tree)); });

jni!(void rtreeClear(long tree) { rt::rtree_clear(m::<RTH>(tree)); });

jni!(boolean rtreeInsert(long tree, long id, double min_x, double min_y, double min_z, double max_x, double max_y, double max_z) { rt::rtree_insert(m::<RTH>(tree), id as u64, aa(min_x,min_y,min_z,max_x,max_y,max_z)).0 as jbyte });

jni!(boolean rtreeRemove(long tree, long id) { rt::rtree_remove(m::<RTH>(tree), id as u64).0 as jbyte });
