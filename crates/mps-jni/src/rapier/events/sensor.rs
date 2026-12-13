//! `rapier` / `events` / `sensor`: 13 JNI entries.
//!
//! Purpose: the event, sensor and recording streams.
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

// ---- Sensor trigger zone (fourth body type) ----
jni!(long sensorZoneCreate(long world, int shape_type, double a, double b, double c, double d, double tx, double ty, double tz) {
    handle_or_fail(sz::sensor_zone_create(wm(world), sd(shape_type,a,b,c,d), v3(tx,ty,tz)) as u64)
});

jni!(boolean sensorZoneSetEnabled(long world, int id, int enabled) {
    sz::sensor_zone_set_enabled(wm(world), u32_from_jint(id), jb(enabled)).0 as jbyte
});

jni!(boolean sensorZoneSetShape(long world, int id, int shape_type, double a, double b, double c, double d) {
    sz::sensor_zone_set_shape(wm(world), u32_from_jint(id), sd(shape_type,a,b,c,d)).0 as jbyte
});

jni!(boolean sensorZonePoll(long world, int id) {
    sz::sensor_zone_poll(wm(world), u32_from_jint(id)).0 as jbyte
});

jni!(int sensorZoneContactCount(long world, int id) {
    sz::sensor_zone_contact_count(wcp(world), u32_from_jint(id)) as jint
});

jni!(int sensorZoneGetContacts(long world, int id, long out, int max_count) {
    sz::sensor_zone_get_contacts(wcp(world), u32_from_jint(id), pm::<CRaw>(out), checked_u32_from_jint(max_count)) as jint
});

jni!(boolean sensorZoneIsTriggered(long world, int id) {
    sz::sensor_zone_is_triggered(wcp(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean sensorZoneSetEdge(long world, int id, int edge) {
    sz::sensor_zone_set_edge(wm(world), u32_from_jint(id), jb(edge)).0 as jbyte
});

jni!(boolean sensorZoneGetTranslation(long world, int id, long out) {
    sz::sensor_zone_get_translation(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});

jni!(boolean sensorZoneConsume(long world, int id) {
    sz::sensor_zone_consume(wm(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean sensorZoneClear(long world, int id) {
    sz::sensor_zone_clear(wm(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean sensorZoneSetTranslation(long world, int id, double tx, double ty, double tz) {
    sz::sensor_zone_set_translation(wm(world), u32_from_jint(id), v3(tx,ty,tz)).0 as jbyte
});

jni!(boolean sensorZoneDestroy(long world, int id) {
    sz::sensor_zone_destroy(wm(world), u32_from_jint(id)).0 as jbyte
});
