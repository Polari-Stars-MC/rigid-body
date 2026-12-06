//! `rapier` / `lifecycle` / `collision_mode`: 2 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long worldCreateWithCollisionMode(double gravity_x, double gravity_y, double gravity_z, int mode) { to_jlong(mps_core::rapier::collision_mode::world_create_with_collision_mode(v3(gravity_x, gravity_y, gravity_z), mode as u32)) });

jni!(long worldInsertDefaultCollider(long world, long body, long simple_builder, long compound_builder) { mps_core::rapier::collision_mode::world_insert_default_collider(wm(world), body as u64, cp::<CBH>(simple_builder), cp::<CBH>(compound_builder)) as jlong });
