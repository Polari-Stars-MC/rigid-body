//! `rapier` / `state` / `articulation`: 3 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(long softArticulationLinkHandle(long world, int id, int link_index) {
    handle_or_fail(ar::articulation_body_link_handle(wcp(world), id as u32, link_index as u32) as u64)
});

jni!(long softArticulationLinkCount(long world, int id) {
    ar::articulation_body_link_count(wcp(world), id as u32) as jlong
});

jni!(boolean softArticulationSetJointTarget(long world, int id, int joint_index, double target_angle) {
    ar::articulation_body_set_joint_target(wm(world), id as u32, joint_index as u32, target_angle).0 as jbyte
});
