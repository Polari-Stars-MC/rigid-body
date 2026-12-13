//! `rapier` / `lifecycle` / `dop`: 2 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long colliderBuilderCreateKdop(long points_xyz, int point_count, int preset) { ptr_or_fail(dop::collider_builder_create_kdop(p::<f64>(points_xyz), checked_u32_from_jint(point_count), kdop_preset(preset))) });

jni!(long colliderBuilderCreateFdh(long points_xyz, int point_count, long directions_xyz, int direction_count) { ptr_or_fail(dop::collider_builder_create_fdh(p::<f64>(points_xyz), checked_u32_from_jint(point_count), p::<f64>(directions_xyz), checked_u32_from_jint(direction_count))) });
