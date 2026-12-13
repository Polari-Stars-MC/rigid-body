//! `rapier` / `simulate` / `events`: 2 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int worldDrainCollisionEventRing(long world, long out_events, int capacity) { ev::world_drain_collision_event_ring(wcp(world), pm::<CER>(out_events), checked_u32_from_jint(capacity)) as jint });

jni!(int worldDrainContactForceEventRing(long world, long out_events, int capacity) { ev::world_drain_contact_force_event_ring(wcp(world), pm::<ContactForceEventRecord>(out_events), checked_u32_from_jint(capacity)) as jint });
