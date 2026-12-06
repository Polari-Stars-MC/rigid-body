//! `rapier` / `query` / `disasters`: 2 JNI entries.
//!
//! Purpose: spatial and numeric questions: casts, intersections, projections, evaluations.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Sample the cyclonic pressure drop (Pa) into `out_drop`.
jni!(int disasterSamplePressureDrop(long world, double px, double py, double pz, double air_density, long out_drop) {
    dis::disaster_sample_pressure_drop(wm(world), v3(px, py, pz), air_density, pm::<f64>(out_drop)) as jint
});

// Sample the composite wind field (typhoon + tornado summed) into `out_wind` (3 f64s).
jni!(int disasterSampleWind(long world, double px, double py, double pz, long out_wind) {
    dis::disaster_sample_wind(wm(world), v3(px, py, pz), pm::<Vec3>(out_wind)) as jint
});
