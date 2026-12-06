//! `rapier` / `simulate` / `soft_pipeline`: 2 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean softPipelineApplyEnv(long world) {
    sp::soft_pipeline_apply_env(wm(world)).0 as jbyte
});

jni!(int softPipelineDrainTransient(long world) {
    sp::soft_pipeline_drain_transient(wm(world)) as jint
});
