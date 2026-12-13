//! `rapier` / `events` / `events`: 10 JNI entries.
//!
//! Purpose: the event, sensor and recording streams.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int worldCollisionEventCount(long world) { ev::world_collision_event_count(wcp(world)) as jint });

jni!(int worldContactForceEventCount(long world) { ev::world_contact_force_event_count(wcp(world)) as jint });

// =========================================================================
// Event ring buffer — lock-free dispatch
// =========================================================================
jni!(boolean worldInitCollisionEventRing(long world, int capacity) { ev::world_init_collision_event_ring(wm(world), checked_u32_from_jint(capacity)).0 as jbyte });

jni!(boolean worldInitContactForceEventRing(long world, int capacity) { ev::world_init_contact_force_event_ring(wm(world), checked_u32_from_jint(capacity)).0 as jbyte });

jni!(int worldCollisionEventRingLen(long world) { ev::world_collision_event_ring_len(wcp(world)) as jint });

jni!(int worldContactForceEventRingLen(long world) { ev::world_contact_force_event_ring_len(wcp(world)) as jint });

// =========================================================================
// s219: external pair-filter / contact-modification hooks. `callback` is the
// address of a native function with the exact POD signature documented on the
// C entry (`world_set_*_callback`), passed as a `long`; 0 unregisters.
// =========================================================================
jni!(void worldSetContactPairFilterCallback(long world, long callback, long userData) { ev::world_set_contact_pair_filter_callback(wm(world), callback as usize, userData as usize); });

jni!(void worldSetIntersectionPairFilterCallback(long world, long callback, long userData) { ev::world_set_intersection_pair_filter_callback(wm(world), callback as usize, userData as usize); });

jni!(void worldSetContactModificationCallback(long world, long callback, long userData) { ev::world_set_contact_modification_callback(wm(world), callback as usize, userData as usize); });

jni!(void worldClearContactModificationCallback(long world) { ev::world_clear_contact_modification_callback(wm(world)); });
