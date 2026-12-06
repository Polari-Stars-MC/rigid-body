//! `rapier` / `state` / `servo_body`: 7 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean servoBodySetTargetPosition(long world, int id, double x, double y, double z) {
    sv::servo_body_set_target_position(wm(world), u32_from_jint(id), v3(x,y,z)).0 as jbyte
});

jni!(boolean servoBodySetTargetRotation(long world, int id, double i, double j, double k, double w) {
    sv::servo_body_set_target_rotation(wm(world), u32_from_jint(id), qt(i,j,k,w)).0 as jbyte
});

jni!(boolean servoBodySetTargetVelocity(long world, int id, double x, double y, double z) {
    sv::servo_body_set_target_velocity(wm(world), u32_from_jint(id), v3(x,y,z)).0 as jbyte
});

jni!(boolean servoBodySetTargetAngularVelocity(long world, int id, double x, double y, double z) {
    sv::servo_body_set_target_angular_velocity(wm(world), u32_from_jint(id), v3(x,y,z)).0 as jbyte
});

jni!(boolean servoBodyGetTranslation(long world, int id, long out) {
    sv::servo_body_get_translation(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});

jni!(boolean servoBodyGetVelocity(long world, int id, long out) {
    sv::servo_body_get_velocity(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});

jni!(long servoBodyGetRigidBodyHandle(long world, int id) {
    handle_or_fail(sv::servo_body_get_rigid_body_handle(wcp(world), u32_from_jint(id)) as u64)
});
