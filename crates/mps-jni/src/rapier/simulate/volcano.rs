//! `rapier` / `simulate` / `volcano`: 2 JNI entries.
//!
//! Purpose: advancing, syncing and applying forces to a live world.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(int volcanoAdvance(long world, double dt) {
    vol::volcano_advance(wm(world), dt) as jint
});

// Apply plume drag + volcanic bombs + heating/melting. melt_point (K), melt_rate (fraction lost per second
// at twice the superheat), heat_exchange_rate (1/s). Fully melted rigid bodies are disabled in place and written
// into `out_melted` (at most capacity packed handles). The counters have "this call" semantics.
jni!(int volcanoApply(long world, double dt, double melt_point, double melt_rate, double heat_exchange_rate, int wake_up, long out_bomb_count, long out_melted, int melted_capacity, long out_melted_count) {
    vol::volcano_apply(
        wm(world),
        dt,
        melt_point,
        melt_rate,
        heat_exchange_rate,
        jb(wake_up),
        pm::<u32>(out_bomb_count),
        pm::<u64>(out_melted),
        checked_u32_from_jint(melted_capacity),
        pm::<u32>(out_melted_count),
    ) as jint
});
