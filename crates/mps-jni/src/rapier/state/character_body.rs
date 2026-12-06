//! `rapier` / `state` / `character_body`: 15 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

jni!(boolean characterBodyGetTranslation(long world, int id, long out) {
    cb_::character_body_get_translation(wcp(world), u32_from_jint(id), pm::<Vec3>(out)).0 as jbyte
});

jni!(boolean characterBodySetUp(long world, int id, double ux, double uy, double uz) {
    cb_::character_body_set_up(wm(world), u32_from_jint(id), v3(ux,uy,uz)).0 as jbyte
});

jni!(boolean characterBodySetOffsetAbsolute(long world, int id, double offset) {
    cb_::character_body_set_offset_absolute(wm(world), u32_from_jint(id), offset).0 as jbyte
});

jni!(boolean characterBodySetOffsetRelative(long world, int id, double offset) {
    cb_::character_body_set_offset_relative(wm(world), u32_from_jint(id), offset).0 as jbyte
});

jni!(boolean characterBodySetAutostep(long world, int id, int enabled, double max_height, double min_width, int include_dynamic_bodies) {
    cb_::character_body_set_autostep(wm(world), u32_from_jint(id), jb(enabled), max_height, min_width, jb(include_dynamic_bodies)).0 as jbyte
});

jni!(boolean characterBodySetSnapToGround(long world, int id, int enabled, double distance) {
    cb_::character_body_set_snap_to_ground(wm(world), u32_from_jint(id), jb(enabled), distance).0 as jbyte
});

jni!(boolean characterBodySetSlopeAngles(long world, int id, double max_climb_angle, double min_slide_angle) {
    cb_::character_body_set_slope_angles(wm(world), u32_from_jint(id), max_climb_angle, min_slide_angle).0 as jbyte
});

jni!(boolean characterBodySetSlide(long world, int id, int enabled) {
    cb_::character_body_set_slide(wm(world), u32_from_jint(id), jb(enabled)).0 as jbyte
});

jni!(boolean characterBodyIsGrounded(long world, int id) {
    cb_::character_body_is_grounded(wcp(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean characterBodyIsSlidingDownSlope(long world, int id) {
    cb_::character_body_is_sliding_down_slope(wcp(world), u32_from_jint(id)).0 as jbyte
});

jni!(boolean characterBodySetShape(long world, int id, int shape_type, double a, double b, double c, double d) {
    cb_::character_body_set_shape(wm(world), u32_from_jint(id), sd(shape_type,a,b,c,d)).0 as jbyte
});

jni!(boolean characterBodyIsOnGround(long world, int id) {
    cb_::character_body_is_on_ground(wcp(world), u32_from_jint(id)).0 as jbyte
});

jni!(int characterBodyCollisionCount(long world, int id) {
    cb_::character_body_collision_count(wcp(world), u32_from_jint(id)) as jint
});

jni!(long characterBodyGetCollision(long world, int id, int index, long out_collision) {
    let collision = cb_::character_body_get_collision(wcp(world), u32_from_jint(id), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<CharacterCollision>(out_collision).as_mut() } { *out = collision; }
    handle_or_fail(collision.collider as u64)
});

jni!(boolean characterBodySetApplyImpulsesToDynamicBodies(long world, int id, boolean enabled) {
    cb_::character_body_set_apply_impulses_to_dynamic_bodies(wm(world), u32_from_jint(id), Bool::from(enabled != 0)).0 as jbyte
});
