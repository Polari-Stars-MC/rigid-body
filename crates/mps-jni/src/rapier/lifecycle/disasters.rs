//! `rapier` / `lifecycle` / `disasters`: 5 JNI entries.
//!
//! Purpose: creating, rebuilding and destroying the entities, builders and bodies.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// Register a hail cloud (horizontal disc footprint; intensity = expected impacts per second per square metre of reference area).
jni!(int disasterAddHail(long world, double cx, double cy, double cz, double radius, double intensity, double hail_radius, long out_id) {
    dis::disaster_add_hail(
        wm(world),
        v3(cx, cy, cz),
        radius,
        intensity,
        hail_radius,
        pm::<u32>(out_id),
    ) as jint
});

// Register a tornado (vertical axis through base).
jni!(int disasterAddTornado(long world, double bx, double by, double bz, double max_wind, double core_radius, double top_height, double tx, double ty, double tz, double spin, double updraft_fraction, long out_id) {
    dis::disaster_add_tornado(
        wm(world),
        v3(bx, by, bz),
        max_wind,
        core_radius,
        top_height,
        v3(tx, ty, tz),
        spin,
        updraft_fraction,
        pm::<u32>(out_id),
    ) as jint
});

// Register a typhoon (same model as a hurricane; `spin` = -1 means clockwise in the southern hemisphere).
// Passing 0 for inflow / exponent / ref_height uses the defaults (0.15 / 0.11 / 10 m).
// `out_id` receives the stable source id; returns 0 = ERR_OK.
jni!(int disasterAddTyphoon(long world, double cx, double cy, double cz, double max_wind, double radius_max_wind, double tx, double ty, double tz, double spin, double inflow, double exponent, double ref_height, long out_id) {
    dis::disaster_add_typhoon(
        wm(world),
        v3(cx, cy, cz),
        max_wind,
        radius_max_wind,
        v3(tx, ty, tz),
        spin,
        inflow,
        exponent,
        ref_height,
        pm::<u32>(out_id),
    ) as jint
});

jni!(int disasterClear(long world) {
    dis::disaster_clear(wm(world)) as jint
});

jni!(int disasterRemove(long world, int id) {
    dis::disaster_remove(wm(world), id_from_jint(id)) as jint
});
