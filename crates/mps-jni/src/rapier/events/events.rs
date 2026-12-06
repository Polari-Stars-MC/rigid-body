//! `rapier` / `events` / `events`: 6 JNI entries.
//!
//! Purpose: the event, sensor and recording streams.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int worldCollisionEventCount(long world) { ev::world_collision_event_count(wcp(world)) as jint });

jni!(int worldContactForceEventCount(long world) { ev::world_contact_force_event_count(wcp(world)) as jint });

// =========================================================================
// Event ring buffer — lock-free dispatch
// =========================================================================
jni!(boolean worldInitCollisionEventRing(long world, int capacity) { ev::world_init_collision_event_ring(wm(world), u32_from_jint(capacity)).0 as jbyte });

jni!(boolean worldInitContactForceEventRing(long world, int capacity) { ev::world_init_contact_force_event_ring(wm(world), u32_from_jint(capacity)).0 as jbyte });

jni!(int worldCollisionEventRingLen(long world) { ev::world_collision_event_ring_len(wcp(world)) as jint });

jni!(int worldContactForceEventRingLen(long world) { ev::world_contact_force_event_ring_len(wcp(world)) as jint });
