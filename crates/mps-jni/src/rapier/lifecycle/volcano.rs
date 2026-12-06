//! `rapier` / `lifecycle` / `volcano`: 3 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Register a volcano. Passing 0 for lava_temperature uses the basalt default of 1473.15 K; ejecta_rate is
// volcanic bombs per second (0 disables ejection); max_updraft may be 0 (lava lake: no wind, full heat exposure).
jni!(int volcanoAdd(long world, double vx, double vy, double vz, double plume_radius, double plume_height, double max_updraft, double lava_temperature, double ejecta_rate, long out_id) {
    vol::volcano_add(
        wm(world),
        v3(vx, vy, vz),
        plume_radius,
        plume_height,
        max_updraft,
        lava_temperature,
        ejecta_rate,
        pm::<u32>(out_id),
    ) as jint
});

// Remove all volcano sources and reset the per-body thermal/melt state (already melted bodies stay disabled).
jni!(int volcanoClear(long world) {
    vol::volcano_clear(wm(world)) as jint
});

jni!(int volcanoRemove(long world, int id) {
    vol::volcano_remove(wm(world), id_from_jint(id)) as jint
});
