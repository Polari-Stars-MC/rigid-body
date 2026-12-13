//! `rapier` / `state` / `controller`: 17 JNI entries.
//!
//! Purpose: the setters and getters of an entity or world property (mass, transform, mode, flags).
//! Domain: the MPS module the entries drive.

use crate::prelude::*;

/// Build a Java `double[]` from `values`, or null when the allocation fails.
///
/// The read-back entries below each answer a fixed-size array; the shared
/// `vec3_to_j_double_array` / `quat_to_j_double_array` helpers only cover the
/// 3- and 4-component shapes.
fn doubles_to_jarray(_env: JNIEnv, values: &[f64]) -> jdoubleArray {
    let Ok(array) = _env.new_double_array(values.len() as i32) else {
        return std::ptr::null_mut();
    };
    if _env.set_double_array_region(&array, 0, values).is_err() {
        return std::ptr::null_mut();
    }
    array.as_raw()
}

jni!(void characterControllerSetUp(long controller, double x, double y, double z) { cc::character_controller_set_up(m::<CCH>(controller), v3(x,y,z)); });

jni!(void characterControllerSetOffsetAbsolute(long controller, double offset) { cc::character_controller_set_offset_absolute(m::<CCH>(controller), offset); });

jni!(void characterControllerSetOffsetRelative(long controller, double offset) { cc::character_controller_set_offset_relative(m::<CCH>(controller), offset); });

jni!(void characterControllerSetSlide(long controller, int slide) { cc::character_controller_set_slide(m::<CCH>(controller), jb(slide)); });

jni!(void characterControllerSetAutostep(long controller, int enabled, double max_height, double min_width, int include_dynamic_bodies) { cc::character_controller_set_autostep(m::<CCH>(controller), jb(enabled), max_height, min_width, jb(include_dynamic_bodies)); });

jni!(void characterControllerSetSnapToGround(long controller, int enabled, double distance) { cc::character_controller_set_snap_to_ground(m::<CCH>(controller), jb(enabled), distance); });

jni!(void characterControllerSetSlopeAngles(long controller, double max_climb_angle, double min_slide_angle) { cc::character_controller_set_slope_angles(m::<CCH>(controller), max_climb_angle, min_slide_angle); });

// ---------------------------------------------------------------------------
// Read-back entries
// ---------------------------------------------------------------------------
//
// The C ABI gained the controller getters in the same change; these are their
// Java face. A rejected call answers the Java failure sentinel (null array /
// -1.0 / -1 / 0) and leaves the reason in `abiLastErrorCode()`, exactly like the
// other read-back entries.
//
// `world` is used for the same stale-handle validation every other
// world+controller entry performs; the settings themselves live in the
// controller handle.

jni!(int characterControllerCollisionCount(long controller) { cc::character_controller_collision_count(cp::<CCH>(controller)) as jint });

jni!(long characterControllerGetCollision(long controller, int index, long out_collision) {
    let collision = cc::character_controller_get_collision(cp::<CCH>(controller), u32_from_jint(index));
    if let Some(out) = unsafe { pm::<CharacterCollision>(out_collision).as_mut() } { *out = collision; }
    handle_or_fail(collision.collider as u64)
});

// Returns `double[3]` (x, y, z), or null when the call was rejected.
jni_e_c!(double_array characterControllerGetUp(env _env, class _class, long world, long controller) {
    let mut up = Vec3::default();
    let status = cc::character_controller_get_up(wm(world), cp::<CCH>(controller), &mut up);
    if status != er::ERR_OK { return std::ptr::null_mut(); }
    vec3_to_j_double_array(_env, up)
});

// Returns the stored offset number; whether it is absolute or relative is
// answered by `characterControllerGetOffsetKind`. -1.0 when rejected.
jni_e_c!(double characterControllerGetOffset(env _env, class _class, long world, long controller) {
    let mut offset = 0.0f64;
    let status = cc::character_controller_get_offset(wm(world), cp::<CCH>(controller), &mut offset);
    if status != er::ERR_OK { return -1.0; }
    offset
});

// 0 = absolute, 1 = relative; -1 when the call was rejected.
jni_e_c!(int characterControllerGetOffsetKind(env _env, class _class, long world, long controller) {
    let kind = cc::character_controller_get_offset_kind(wm(world), cp::<CCH>(controller));
    if er::last_error_code() != er::ERR_OK { return -1; }
    kind as jint
});

// Returns whether the character slides along walls; false when rejected (see
// `abiLastErrorCode()`).
jni_e_c!(boolean characterControllerGetSlide(env _env, class _class, long world, long controller) {
    let slide = cc::character_controller_get_slide(wm(world), cp::<CCH>(controller));
    (slide != 0) as jbyte
});

// Returns `double[2]` (max_height, min_width; both 0 when autostep is off), or
// null when the call was rejected. Enabled state: `characterControllerGetFlags`.
jni_e_c!(double_array characterControllerGetAutostep(env _env, class _class, long world, long controller) {
    let mut out = [0.0f64; 2];
    let status = cc::character_controller_get_autostep(wm(world), cp::<CCH>(controller), out.as_mut_ptr());
    if status != er::ERR_OK { return std::ptr::null_mut(); }
    doubles_to_jarray(_env, &out)
});

// Returns `double[2]` (distance, reserved 0.0; both 0 when snapping is off), or
// null when the call was rejected. Enabled state: `characterControllerGetFlags`.
jni_e_c!(double_array characterControllerGetSnapToGround(env _env, class _class, long world, long controller) {
    let mut out = [0.0f64; 2];
    let status = cc::character_controller_get_snap_to_ground(wm(world), cp::<CCH>(controller), out.as_mut_ptr());
    if status != er::ERR_OK { return std::ptr::null_mut(); }
    doubles_to_jarray(_env, &out)
});

// Returns `double[2]` (max_slope_climb_angle, min_slope_slide_angle) in
// radians, or null when the call was rejected.
jni_e_c!(double_array characterControllerGetSlopeAngles(env _env, class _class, long world, long controller) {
    let mut out = [0.0f64; 2];
    let status = cc::character_controller_get_slope_angles(wm(world), cp::<CCH>(controller), out.as_mut_ptr());
    if status != er::ERR_OK { return std::ptr::null_mut(); }
    doubles_to_jarray(_env, &out)
});

// Bit mask of the boolean settings: 0x01 slide, 0x02 autostep enabled,
// 0x04 autostep steps over dynamic bodies, 0x08 snap-to-ground enabled.
// -1 when the call was rejected (see `abiLastErrorCode()`).
jni_e_c!(int characterControllerGetFlags(env _env, class _class, long world, long controller) {
    let flags = cc::character_controller_get_flags(wm(world), cp::<CCH>(controller));
    if er::last_error_code() != er::ERR_OK { return -1; }
    flags as jint
});
