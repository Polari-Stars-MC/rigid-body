//! `rapier` / `state` / `vehicle`: 8 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean vehicleControllerSetShape(long world, int id, int shape_type, double a, double b, double c, double d) {
    vc::vehicle_controller_set_shape(wm(world), u32_from_jint(id), sd(shape_type,a,b,c,d)).0 as jbyte
});

jni!(boolean vehicleControllerSetEngineForce(long world, int id, int wheel, double force) {
    vc::vehicle_controller_set_engine_force(wm(world), u32_from_jint(id), u32_from_jint(wheel), force).0 as jbyte
});

jni!(boolean vehicleControllerSetBrake(long world, int id, int wheel, double brake) {
    vc::vehicle_controller_set_brake(wm(world), u32_from_jint(id), u32_from_jint(wheel), brake).0 as jbyte
});

jni!(boolean vehicleControllerSetSteering(long world, int id, int wheel, double steering) {
    vc::vehicle_controller_set_steering(wm(world), u32_from_jint(id), u32_from_jint(wheel), steering).0 as jbyte
});

jni!(boolean vehicleControllerGetTranslation(long world, int id, long out) {
    vc::vehicle_controller_get_translation(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});

jni!(boolean vehicleControllerGetVelocity(long world, int id, long out) {
    vc::vehicle_controller_get_velocity(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});

jni!(boolean vehicleControllerWheelOnGround(long world, int id, int wheel) {
    vc::vehicle_controller_wheel_on_ground(wcp(world), u32_from_jint(id), u32_from_jint(wheel)).0 as jbyte
});

jni!(boolean vehicleControllerWheelContactNormal(long world, int id, int wheel, long out) {
    vc::vehicle_controller_wheel_contact_normal(wcp(world), u32_from_jint(id), u32_from_jint(wheel), pm::<Vec3>(out)).0 as jbyte
});
