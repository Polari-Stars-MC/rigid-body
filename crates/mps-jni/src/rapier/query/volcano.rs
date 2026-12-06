//! `rapier` / `query` / `volcano`: 2 JNI entries.
//!
//! Purpose: spatial and numeric questions: casts, intersections, projections, evaluations.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Sample the plume flow field (m/s) into `out_flow` (3 f64s).
jni!(int volcanoSampleFlow(long world, double px, double py, double pz, long out_flow) {
    vol::volcano_sample_flow(wm(world), v3(px, py, pz), pm::<Vec3>(out_flow)) as jint
});

// Sample the plume exposure temperature (K, never below ambient) into `out_temp`.
jni!(int volcanoSampleTemperature(long world, double px, double py, double pz, long out_temp) {
    vol::volcano_sample_temperature(wm(world), v3(px, py, pz), pm::<f64>(out_temp)) as jint
});
