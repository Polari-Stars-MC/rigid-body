//! `rapier` / `state` / `collision_mode`: 2 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean worldSetDefaultCollisionMode(long world, int mode) { mps_core::rapier::collision_mode::world_set_default_collision_mode(wm(world), mode as u32).0 as jbyte });

jni!(int worldGetDefaultCollisionMode(long world) { mps_core::rapier::collision_mode::world_get_default_collision_mode(wcp(world)) as jint });
